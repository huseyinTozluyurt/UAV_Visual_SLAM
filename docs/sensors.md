# Sensors, and how to build on them

## Stereo camera

| Property | Value |
|---|---|
| Resolution, format | 640x480, `rgb8` |
| Rate | 30 Hz in simulated time (frames 32 or 36 ms apart, because physics runs in 4 ms steps) |
| Field of view | 90 degrees horizontal, 73.7 degrees vertical |
| Baseline | 0.12 m |
| Focal length, centre | fx = fy = 320 px, cx = 320, cy = 240 |
| Right camera | `P[0][3]` = -fx * baseline = -38.4 |
| Depth from disparity | Z = 38.4 / disparity; 1 m is 38.4 px, 5 m is 7.7 px |
| Distortion | none, so **`image_raw` is already rectified** |
| Position | 0.16 m in front of and 0.05 m below the centre of the body, where the propellers stay out of view |

A left and a right image of the same moment have **identical timestamps**, so exact time synchronisation works and is better than approximate.

To change a value, edit `src/stereo_camera/config/stereo_camera.yaml`, run `colcon build` and restart. To try a value without editing the original, copy the file and start with `stereo_config:=/full/path/my_camera.yaml`. Calibration, frames and images all follow from this one file.

## IMU

`/uav/imu/data` at 250 Hz, in frame `imu_link`, whose axes are parallel to `base_link`. It sits inside the camera housing. At rest it measures +9.8 m/s² on z.

Visual-inertial SLAM systems ask for these values, which are set in `src/uav_description/config/imu.yaml`:

| Parameter | Value |
|---|---|
| Gyroscope noise density | 2.4e-4 rad/s/√Hz |
| Gyroscope random walk | 2.0e-5 rad/s²/√Hz |
| Accelerometer noise density | 1.7e-3 m/s²/√Hz |
| Accelerometer random walk | 3.0e-4 m/s³/√Hz |

**Do not give the orientation field to a SLAM system.** It is exact, which no real IMU offers. This IMU is separate from the one PX4 flies with.

The transform between camera and IMU, which these systems also need:

```bash
ros2 run tf2_ros tf2_echo imu_link left_camera_optical_frame
```

## Depth and point clouds

```bash
ros2 launch uav_bringup simulation.launch.py depth:=true rviz:=true
```

| Topic | Type | Content |
|---|---|---|
| `/uav/stereo/depth` | `sensor_msgs/Image`, `32FC1` | Metres along the viewing direction, for each pixel of the left image |
| `/uav/stereo/points` | `sensor_msgs/PointCloud2` | Coloured points |
| `/uav/stereo/disparity` | `stereo_msgs/DisparityImage` | The raw result of the matching |

All three are in frame `left_camera_optical_frame` and carry the timestamp of the images they were computed from. The calibration for the depth image is `/uav/stereo/left/camera_info`. A topic is computed only while something subscribes to it.

In the depth image, **NaN means no measurement** and infinity means farther than 10 m. Always filter with `isfinite`. A few areas never have depth: the left 10 % of the image, objects nearer than 0.61 m, plain surfaces without texture, and strips beside objects that only one camera sees.

Measured on the tour through all five areas, at 640x480:

| Distance | Typical error |
|---|---|
| up to 2 m | 1 cm |
| 2 to 4 m | 3 cm |
| 4 to 7 m | 10 cm |
| 7 to 10 m | 28 cm |

About 89 % of the image has a depth value, and in each area fewer than 2 % of the values are off by more than 10 %.

The error grows with the square of the distance, because the cameras are only 0.12 m apart. For mapping, consider cutting off beyond 5 m.

On the landing pad, most of the floor in view is nearer than 0.61 m, so expect gaps and false points there until the UAV takes off.

Settings are in `src/stereo_depth/config/stereo_depth.yaml`. To measure the effect of a change, this check flies the tour and compares every area with the true depth:

```bash
ros2 launch uav_bringup simulation.launch.py depth:=true true_depth:=true     # terminal 1
ros2 run uav_bringup check_stereo_depth.py                                    # terminal 2
```

`true_depth:=true` adds a third, perfect camera on `/uav/stereo/true_depth`. It exists only for testing: do not build on it, because no real UAV has it.

If you give the cameras lens distortion later, the images must be rectified first. Add the `RectifyNode` of `image_proc` for both cameras, and pass its output to the disparity node.

## Visual SLAM

The package `uav_slam` does this with ORB-SLAM3; see [slam.md](slam.md). This section is for connecting another SLAM system.

| The SLAM system needs | Use |
|---|---|
| Left and right images | `/uav/stereo/left/image_raw`, `/uav/stereo/right/image_raw` |
| Calibration | `/uav/stereo/left/camera_info`, `/uav/stereo/right/camera_info` |
| IMU | `/uav/imu/data` |
| Body frame | `base_link` |
| Time | `use_sim_time: true` in every node |

A SLAM system publishes `map` to `odom`, and usually also `odom` to `base_link`. The simulation publishes the second one from ground truth, and a frame can have only one publisher. So either:

- **turn the simulation's transform off** with `ground_truth_tf:=false`, or
- **keep it**, and tell the SLAM system not to publish `odom` to `base_link`. This is the simplest start.

PX4 flies on ground truth in both cases, so a SLAM failure cannot crash the UAV. Compare the estimate with `/uav/ground_truth/odom`. To let the UAV fly on the SLAM estimate, see "Flight control" in [architecture.md](architecture.md).

## Object detection

Subscribe to `/uav/stereo/left/image_raw` and copy `header` from the image into every result. The timestamp then links a detection to the matching right image, the depth and the pose from TF. Run the detector in a package of its own, so that PyTorch does not become a dependency of the simulation.

If a node cannot keep up with 30 images per second, subscribe with a queue depth of 1, so that it always works on the newest image.

To find how far away a detection is, take the median of the finite values in `/uav/stereo/depth` inside the middle of its bounding box. The depth image has the same pixels as the left image and the same timestamp.

## Recorded data

```bash
ros2 launch uav_bringup record_dataset.launch.py output:=~/bags/tour_1
ros2 launch uav_bringup play_dataset.launch.py input:=~/bags/tour_1      # with the simulation stopped
```

Use this launch file rather than plain `ros2 bag play`, which loses most images on the way to camera nodes. `rate:=0.5` plays at half speed, and `depth:=true` also computes stereo depth from the recording.

The recording holds both cameras, calibration, IMU, TF, ground truth and the robot description. If your SLAM system publishes `odom` to `base_link`, record with `ground_truth_tf:=false`, because the transforms are recorded too.
