# Visual SLAM

The `uav_slam` package runs [ORB-SLAM3](https://github.com/UZ-SLAMLab/ORB_SLAM3) on the stereo camera. It estimates where the UAV is from the images alone, and builds a map of 3D points while it flies. It recognises places it has seen before, and then corrects the drift that has built up since (loop closure).

## Install, once

```bash
sudo apt install libopencv-dev libeigen3-dev libboost-serialization-dev libssl-dev
bash tools/setup_orb_slam3.sh                  # downloads and builds ORB-SLAM3 in external/, several minutes

source /opt/ros/jazzy/setup.bash
colcon build --packages-skip px4_msgs
```

Without the setup script, the rest of the workspace still builds; only the SLAM node is left out.

## Run

```bash
# Terminal 1
ros2 launch uav_bringup simulation.launch.py
# Terminal 2
ros2 launch uav_slam orb_slam3.launch.py rviz:=true
# Terminal 3: fly by hand (see the README), or the tour of all rooms
ros2 run uav_bringup fly_route.py
```

Source `/opt/ros/jazzy/setup.bash` and `install/setup.bash` in each terminal. SLAM is ready when terminal 2 shows `Status: tracking`. RViz shows the map points coloured by height, the trajectory in orange and the UAV.

| Launch option | Default | Effect |
|---|---|---|
| `rviz:=true` | `false` | Also open RViz with the map |
| `publish_odom:=true` | `false` | SLAM also provides `odom` to `base_link`; see below |
| `map_folder:=` | `maps/` in the workspace | Where saved maps go |
| `load_map:=` | (none) | Folder of a saved map to continue with |
| `config:=` | [orb_slam3.yaml](../src/uav_slam/config/orb_slam3.yaml) | Another parameter file |

## Record a map

With terminals 1 and 2 running, the UAV on the landing pad and SLAM freshly started:

```bash
ros2 run uav_slam map_route.py                 # take off, fly through every room, land, save the map
ros2 run uav_slam map_route.py my_route.yaml   # the same with your own route
```

Or fly in any way you like, and save the map at any moment, also in flight:

```bash
ros2 service call /uav/slam/save_map std_srvs/srv/Trigger
```

Each map gets its own folder in `maps/`, for example `maps/map_2026-12-24_10-30-00/`. To use another place, start SLAM with `map_folder:=~/my_maps`. A map is only kept if you save it.

| File | Format | Use |
|---|---|---|
| `map.osa` | ORB-SLAM3's own map file | Load it again, to find the position in it and to extend it. About 45 MB for the whole laboratory |
| `map_info.yaml` | YAML | Where the map lies in the `map` frame. It belongs to `map.osa` |
| `points.pcd` | Point cloud (ASCII PCD), metres, `map` frame | Open it in CloudCompare, Open3D or PCL |
| `trajectory.tum` | Time, position, quaternion | Corrected flight path (`base_link` at each keyframe), for evo and similar tools |

End a mapping flight where it began. Recognising the start is what corrects the whole map.

### Load a map

```bash
ros2 launch uav_slam orb_slam3.launch.py rviz:=true load_map:=maps/map_2026-12-24_10-30-00
```

SLAM first starts a small new map. When it recognises a place, it joins the two and prints `Known place recognised`; from then on the pose is in the coordinates of the loaded map. In the test, that took about 4 seconds of flight, starting 5 m from the landing pad with an unknown position. New places are added to the map in memory. The saved files do not change; save again to keep the additions.

`map.osa` can only be read with the same ORB-SLAM3 version and vocabulary. Open only map files you trust.

## Test

With terminals 1 and 2 running, the UAV on the landing pad and SLAM freshly started:

```bash
ros2 run uav_slam check_slam.py
```

This flies the tour and compares every SLAM pose with Gazebo's ground truth. Add `--output ~/slam_run_1` to save both trajectories in the TUM format, for tools such as [evo](https://github.com/MichaelGrupp/evo). With `--no-flight` it only listens until Ctrl+C, for your own flights and recordings.

If SLAM runs with `publish_odom:=true`, add `--align`, because its map then begins at the UAV instead of the landing pad.

Results in the test container, with the default settings at 640x480:

| | Position error (RMS) |
|---|---|
| New flight, live pose | 14 cm, at most 30 cm |
| Same flight, finished map | 3 cm |
| Recorded tour played several times, live pose | 3 to 6 cm |
| Recorded tour played several times, finished map | 3 to 10 cm |

Tracking was never lost, and back at the start the error was 1 to 2 cm. Results differ between runs, because ORB-SLAM3 works in parallel threads. The live pose drifts until the UAV returns to a known place; then the whole map is corrected. The script passes with a live error under 25 cm and a map error under 15 cm.

When the computer is so slow that half the images are skipped, the same recording gave 29 cm live and 17 cm in the map.

## What it publishes

| Name | Type | Content |
|---|---|---|
| `/uav/slam/pose` | `geometry_msgs/PoseStamped` | `base_link` in `map`, for every tracked image, with the image's timestamp |
| `/uav/slam/path` | `nav_msgs/Path` | All keyframes, once per second; corrected after each loop closure |
| `/uav/slam/map_points` | `sensor_msgs/PointCloud2` | All map points, once per second |
| `/uav/slam/status` | `std_msgs/String` | `waiting`, `initializing`, `tracking` or `lost` |
| TF `map` to `odom` | | The correction of the odometry |
| `/uav/slam/save_map` | `std_srvs/Trigger` service | Save the map in a new folder; the answer names it |
| `/uav/slam/reset` | `std_srvs/Trigger` service | Start again with an empty map |

The camera calibration comes from the `camera_info` topics, so a change in `stereo_camera.yaml` needs no change here.

## Who publishes which transform

| | `map` to `odom` | `odom` to `base_link` | Start the simulation with | Start SLAM with |
|---|---|---|---|---|
| Default | SLAM | ground truth | (nothing) | (nothing) |
| SLAM only | SLAM | SLAM | `ground_truth_tf:=false` | `publish_odom:=true` |

In the default mode, `odom` is exact, so `map` to `odom` **is** the SLAM error: with perfect SLAM it stays zero. In the SLAM-only mode, nothing depends on ground truth, as on a real UAV. The map then starts at the UAV's first position. `odom` to `base_link` is smooth, and the jumps from loop closures go into `map` to `odom`.

Always change both options together. Otherwise two nodes publish the same transform, or none does.

PX4 flies on ground truth in both modes, so a SLAM failure cannot crash the UAV.

## When tracking is lost

`/uav/slam/status` changes to `lost`. ORB-SLAM3 first looks for a known place for some seconds. If it finds none, it starts a new map, which the node places at the last known position. The pose is then off by the distance flown while lost. As soon as ORB-SLAM3 recognises a place from the earlier map, it joins the two, and the pose is correct again. In a test with 4 seconds of black images, the pose was 2.9 m off until the UAV came back to a known place; the finished map had an error of 3 cm.

Usual causes are a view filled by one plain wall, very fast turns, and a computer that is too slow. The node reports every 600 images how long each takes and how many were skipped; some skipped images do no harm.

## Limits

- The map consists of sparse points. It is good for localisation, but it does not show free space. For obstacle avoidance, combine the SLAM pose with the stereo depth.
- A map that is not saved is lost when the node stops.
- The IMU is not used. ORB-SLAM3 can use it, which helps in fast turns and at plain walls. This is the next step.

## Licence

ORB-SLAM3 is under the **GPLv3**, so `uav_slam`, which links it, is too. If you give the program to others, you must also offer them its source code under the GPLv3. The other packages do not link it and keep their Apache-2.0 licence.
