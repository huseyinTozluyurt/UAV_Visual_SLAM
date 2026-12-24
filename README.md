# UAV Visual SLAM: indoor simulation

**[Read the paper](https://huseyintozluyurt.github.io/UAV_Visual_SLAM/)**: From Sparse Visual SLAM to Dense Indoor Maps

![The SLAM map before and after enhancement](website/public/figures/enhanced-3d.png)

An indoor laboratory in Gazebo Harmonic with a physically simulated quadcopter, connected to ROS 2 Jazzy. It is the base for later work on stereo and visual-inertial SLAM, object detection and semantic mapping.

**Status: all four milestones are implemented.** The UAV flies under PX4, commanded from ROS 2, and publishes synchronised stereo images, camera calibration, IMU data and all coordinate frames. It can also compute depth images and point clouds from the stereo camera, and locate itself and map the laboratory with visual SLAM (ORB-SLAM3). See [docs/roadmap.md](docs/roadmap.md).

## Quick start

Run these in a terminal with no Python environment active. The later commands in this file are run from the same folder.

```bash
git clone https://github.com/huseyinTozluyurt/UAV_Visual_SLAM.git
cd UAV_Visual_SLAM
bash tools/preflight.sh                       # reports what is missing; changes nothing
# if something is missing: docs/installation.md

bash tools/setup_px4.sh                       # once: downloads and builds PX4 (needs about 6 GB)

source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build
source install/setup.bash
ros2 launch uav_bringup simulation.launch.py
```

The Gazebo window opens above the building with the UAV on the landing pad in the main lab. The ceilings are visible only from below, so you can look in from above.

| Launch option | Default | Effect |
|---|---|---|
| `px4:=false` | `true` | Leave out PX4 and flight control |
| `cameras:=false` | `true` | Leave out the cameras, which take most of the computing time |
| `stereo_config:=` | [stereo_camera.yaml](src/stereo_camera/config/stereo_camera.yaml) | Another camera parameter file |
| `depth:=true` | `false` | Also compute a depth image and a point cloud from the stereo camera |
| `true_depth:=true` | `false` | Add an exact depth image, for testing stereo depth |
| `ground_truth_tf:=false` | `true` | Do not publish `odom` to `base_link`, for when visual odometry does |
| `headless:=true` | `false` | Run without the Gazebo window |
| `rviz:=true` | `false` | Also open RViz with the UAV model, its frames, both camera images and, with `depth:=true`, depth and point cloud |
| `x:= y:= z:= yaw:=` | `0 0 0.20 0` | Spawn pose. Storage room: `x:=-3 y:=8.2`. Office: `x:=11.5 y:=1.5` |
| `world:=` | `indoor_lab` | Another world file from `uav_gazebo/worlds` |

## Fly

Wait about 15 seconds after launch for PX4 to get ready. In a second terminal, in this folder:

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash

ros2 service call /uav/takeoff std_srvs/srv/Trigger     # climb to 1.2 m and hover
# Wait for "State: hovering" in the first terminal; until then, move commands are ignored.
ros2 topic pub --once /uav/cmd_pose geometry_msgs/msg/PoseStamped \
  '{header: {frame_id: odom}, pose: {position: {x: 1.0, y: 1.0, z: 1.5}, orientation: {w: 1.0}}}'
ros2 service call /uav/hold std_srvs/srv/Trigger        # stop and hover
ros2 service call /uav/land std_srvs/srv/Trigger        # land and disarm
```

`/uav/cmd_vel` takes velocities, so the keyboard works too (`sudo apt install ros-jazzy-teleop-twist-keyboard`). Take off first, then:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/uav/cmd_vel -p speed:=0.4 -p repeat_rate:=10.0
```

`i` and `,` fly forward and back, `J` and `L` (with Shift) left and right, `j` and `l` turn, `t` and `b` go up and down, `k` stops.

**There is no obstacle avoidance.** Positions are in the `odom` frame: x east, y north, with the landing pad at 0, 0. Speed, acceleration and height limits are in `src/uav_control/config/flight_commander.yaml`.

## Sensor data

| Topic | Type | Rate |
|---|---|---|
| `/uav/stereo/left/image_raw`, `/uav/stereo/right/image_raw` | `sensor_msgs/Image`, 640x480 `rgb8` | 30 Hz |
| `/uav/stereo/left/camera_info`, `/uav/stereo/right/camera_info` | `sensor_msgs/CameraInfo` | 30 Hz |
| `/uav/imu/data` | `sensor_msgs/Imu`, frame `imu_link` | 250 Hz |

With `depth:=true`, there are also `/uav/stereo/depth` (metres), `/uav/stereo/points` (coloured point cloud) and `/uav/stereo/disparity`.

Rates are in simulated time. To look at the data, start the simulation with `rviz:=true`, or run:

```bash
ros2 run rqt_image_view rqt_image_view /uav/stereo/left/image_raw
ros2 topic echo --once /uav/stereo/right/camera_info
ros2 topic hz /uav/imu/data --use-sim-time
ros2 run tf2_ros tf2_echo base_link left_camera_optical_frame
```

Fly a tour of every room, for example while a SLAM system is running:

```bash
ros2 run uav_bringup fly_route.py
```

The route is in `src/uav_bringup/config/lab_tour.yaml`; copy it to make your own. To record a data set, start this before the tour and stop it with Ctrl+C. **It writes about 55 MB per second**, so a full tour needs about 10 GB:

```bash
ros2 launch uav_bringup record_dataset.launch.py output:=~/bags/tour_1
```

To play it back, stop the simulation and run:

```bash
ros2 launch uav_bringup play_dataset.launch.py input:=~/bags/tour_1
```

## Visual SLAM

Install it once, as described in [docs/slam.md](docs/slam.md). Then, with the simulation running:

```bash
ros2 launch uav_slam orb_slam3.launch.py rviz:=true
ros2 run uav_slam map_route.py                 # in another terminal: fly through every room and save the map
```

Maps go to `maps/`, as an ORB-SLAM3 map that can be loaded again, a point cloud and the flight path. To save a map during your own flight, run `ros2 service call /uav/slam/save_map std_srvs/srv/Trigger`.

How to connect other SLAM, depth and detection nodes is described in [docs/sensors.md](docs/sensors.md).

## Test

| Milestone | Start the simulation with | Then run |
|---|---|---|
| 1. Laboratory and UAV | `ros2 launch uav_bringup simulation.launch.py px4:=false` | `ros2 run uav_bringup check_milestone_1.py` |
| 2. Flight control | `ros2 launch uav_bringup simulation.launch.py` | `ros2 run uav_bringup check_milestone_2.py` |
| 3. Sensors | `ros2 launch uav_bringup simulation.launch.py` | `ros2 run uav_bringup check_milestone_3.py` |
| 4. Whole laboratory | the same; the UAV must be on the landing pad | `ros2 run uav_bringup check_milestone_4.py` |
| 5. Stereo depth | `ros2 launch uav_bringup simulation.launch.py depth:=true true_depth:=true` | `ros2 run uav_bringup check_stereo_depth.py` |
| 6. Visual SLAM | `ros2 launch uav_bringup simulation.launch.py` and `ros2 launch uav_slam orb_slam3.launch.py` | `ros2 run uav_slam check_slam.py` |
| Wrong and extreme commands | `ros2 launch uav_bringup simulation.launch.py` | `ros2 run uav_bringup check_robustness.py` |

The milestone 3 test runs on the ground. The milestone 4 test flies through every room for about 3 minutes and checks the images of each area, lost data, synchronisation, the IMU and the frames on the way. Tests 2, 3 and 4 can run one after another in the same simulation.

The milestone 2 test flies for about 80 seconds: takeoff, hover, forward, back, left, right, up, down, yaw, a velocity command and landing. It compares each step with Gazebo's ground truth and should end with `Milestone 2 checks passed.`

The tests that need no simulation check the flight logic, the UAV model, the laboratory, the depth computation, and that configuration and documentation agree. Run them after any change; they take about half a minute:

```bash
colcon test --packages-skip px4_msgs && colcon test-result --verbose
```

What was tested, and what was corrected, is listed in [docs/test_report.md](docs/test_report.md).

## Notebooks

Jupyter notebooks for analysing saved data are in `notebooks/`. They run on this computer or on Google Colab; see [notebooks/README.md](notebooks/README.md).

The map analysed in the paper is in `maps/map_2026-12-23_23-12-57`, so the notebooks work without flying first. Its `map.osa`, which only ORB-SLAM3 reads, is left out because of its size. To load a map into SLAM, record your own.

## Paper website

The source of the website is in `website/`; see [website/README.md](website/README.md).

## Packages

| Package | Responsibility |
|---|---|
| `uav_description` | What the UAV is: Xacro model, physical parameters, `robot_state_publisher` |
| `uav_gazebo` | Where it flies: world, room and furniture models, spawning, Gazebo bridge |
| `uav_control` | Flying: PX4 settings, starting PX4 and its ROS 2 link, takeoff, movement and landing commands |
| `stereo_camera` | The stereo camera: parameters, model with coordinate frames, image bridge |
| `stereo_depth` | Disparity, depth image and point cloud from the two cameras |
| `uav_slam` | Visual SLAM with ORB-SLAM3: pose, trajectory and map |
| `uav_bringup` | Starting everything together, RViz layout, milestone checks |

`tools/setup_px4.sh` also downloads `src/px4_msgs` (PX4's message definitions) and the folder `external/` (PX4 itself). `tools/setup_orb_slam3.sh` adds ORB-SLAM3 there.

Every file is explained in [docs/architecture.md](docs/architecture.md).

## Extend the laboratory

- **Add an object:** add an `<include>` to `src/uav_gazebo/worlds/indoor_lab.sdf`. Each model in `src/uav_gazebo/models` states its origin and facing direction in its first lines.
- **Add a room:** describe it in `src/uav_gazebo/config/lab_rooms.yaml`, run `python3 src/uav_gazebo/scripts/generate_lab_assets.py --rooms`, include the new model in the world, and run the tests with `colcon test --packages-select uav_gazebo`.
- **Change the UAV:** edit `src/uav_description/config/airframe.yaml`. If the mass changes, update `EXPECTED_MASS` in `check_milestone_1.py`.

After any change, run `colcon build` again.

## More

[Installation](docs/installation.md) · [Architecture](docs/architecture.md) · [Troubleshooting](docs/troubleshooting.md) · [Roadmap, acceptance criteria and limitations](docs/roadmap.md)

## Licence

The project is licensed under [Apache-2.0](LICENSE), except the package `uav_slam` and the folder `tools/orb_slam3`. These are licensed under [GPL-3.0](src/uav_slam/LICENSE), because they build on ORB-SLAM3. PX4, `px4_msgs`, the Micro XRCE-DDS Agent and ORB-SLAM3 are not part of this repository; the setup scripts download them under their own licences.
