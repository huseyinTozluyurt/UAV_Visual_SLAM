# Troubleshooting

Start with `bash tools/preflight.sh`.

## Messages that are harmless

- `The root link base_link has an inertia specified in the URDF, but KDL does not support...` TF is not affected, and Gazebo uses the inertia correctly.
- `No robotNamespace set using entity name`, four times. The motor plugins use the model name `uav`, as intended.
- Qt `Binding loop detected` lines from the Gazebo window.
- `process[gazebo-1] was required: shutting down` after you close Gazebo or press Ctrl+C.

## Building

| Symptom | Cause and fix |
|---|---|
| `No module named 'catkin_pkg'` or `'em'` | A Python venv or conda environment is active. Run `deactivate` or `conda deactivate`, delete this workspace's `build`, `install` and `log`, and build again. |
| `Could not find a package configuration file provided by "ament_cmake"` | Run `source /opt/ros/jazzy/setup.bash` first. |
| `ros2 run` says `No executable found` | The workspace was built with `--symlink-install`, which needs the script itself to be executable. Run `chmod +x src/uav_bringup/scripts/*.py`, or delete `build` and `install` and run plain `colcon build`. |
| Changes have no effect | Run `colcon build` after every edit, then source `install/setup.bash` again. |

## Gazebo

| Symptom | Cause and fix |
|---|---|
| `Unable to find uri[model://...]` | This terminal has not sourced `install/setup.bash`. Check with `echo $GZ_SIM_RESOURCE_PATH`. |
| `gz sim` reports a version other than 8 | Another Gazebo is first on the path. In a new terminal, source only Jazzy and this workspace. |
| Window is black, flickers or crashes at start | Usually the graphics driver. On a laptop with two GPUs, try `__NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia ros2 launch ...`. To test without the GPU: `LIBGL_ALWAYS_SOFTWARE=1 ros2 launch ...` (slow). |
| Window problems on Wayland | `QT_QPA_PLATFORM=xcb ros2 launch ...` |
| The UAV is missing, or an old one is still there | An earlier Gazebo is still running. List it with `pgrep -af "gz sim"`, then stop it with `pkill -f "gz sim"`. |
| Real time factor well below 1 | Try `headless:=true`. If that is fast, the window is the bottleneck. |

## PX4 and flight

| Symptom | Cause and fix |
|---|---|
| `px4 not found. Run: bash tools/setup_px4.sh` | PX4 has not been built, or the workspace was moved. Run the script. |
| `setup_px4.sh` stops while downloading | Run it again. If a folder in `external/` is incomplete, delete that folder first. |
| Compiler is killed, or the computer freezes while building | Not enough memory. Build with fewer jobs: `JOBS=4 bash tools/setup_px4.sh`. For `colcon`: `MAKEFLAGS=-j4 colcon build`. |
| Takeoff answers `no data from PX4 yet` | Wait 15 seconds after launch. If it stays, check that `ros2 topic list` shows `/fmu/out/...`. If not, another agent may be using port 8888: `pgrep -af MicroXRCEAgent`. |
| `PX4 server already running` | An old PX4 is still running: `pkill -x px4`. |
| `Takeoff failed: PX4 did not arm` | The reason is in the PX4 lines just above, as `Preflight Fail: ...`. |
| `Ignored /uav/cmd_pose while taking_off` | Wait for `State: hovering`, then send the command again. |
| The UAV lands by itself | PX4 lost the commands from `flight_commander`, usually because the simulation ran much too slowly. Try `headless:=true`. |
| The UAV suddenly dips by some 30 cm, then recovers | The computer was so busy that PX4 missed IMU samples. Seen once in testing, with two simulations running at the same time. Close other heavy programs, and do not build while flying. |
| Flight looks shaky | Check the real time factor in Gazebo. If it is far below 1, start with `cameras:=false` to see whether the cameras are the cause. |

PX4 writes a flight log for each run to `~/.ros/uav_px4/log`. You can open it at [logs.px4.io](https://logs.px4.io) or in PlotJuggler. Uploading to that website publishes the log.

## Cameras and IMU

| Symptom | Cause and fix |
|---|---|
| Real time factor drops well below 1 with cameras | The graphics card is the bottleneck: each camera renders the laboratory 30 times per second. Close RViz, use `headless:=true`, check with `nvidia-smi` that `gz sim` runs on the NVIDIA card, or lower `frame_rate` in `stereo_camera.yaml`. Data stays correct at any speed, because everything uses simulated time. |
| `ros2 topic hz` shows less than 30 Hz | Without `--use-sim-time` it measures wall time, which is lower when the simulation runs slowly. |
| No image topics | Started with `cameras:=false`, or the `stereo_bridge` lines in the launch output show an error. |
| Images are black | The rendering part of Gazebo failed; see "Window is black" above. |
| RViz shows no image | The Reliability Policy of the display must be Best Effort or Reliable, and `use_sim_time` must be on. Starting with `rviz:=true` sets both. |
| `check_milestone_3.py` fails only on "Stereo depth" | The UAV is not standing on level ground with free floor ahead. Restart so that it stands on the landing pad. |
| `Failed to load node 'disparity_node'` | A value in `stereo_depth.yaml` is outside its allowed range; the message names it. If it says that the class was not found: `sudo apt install ros-jazzy-stereo-image-proc`. |
| Depth arrives less often than images | The processor cannot match 30 image pairs per second. That is harmless for most uses. For more speed, set `stereo_algorithm: 0` in `stereo_depth.yaml`. |
| No point cloud in RViz | Was the simulation started with `depth:=true`? The fixed frame must be `odom`, or `base_link` with `ground_truth_tf:=false`. |
| Images are missing when a recording is played | Play it with `play_dataset.launch.py` instead of `ros2 bag play`. |
| A recording misses images | The disk is too slow for 55 MB per second. Record to an internal SSD. |

## ROS 2

| Symptom | Cause and fix |
|---|---|
| `ROS_LOCALHOST_ONLY is deprecated but still honored if it is enabled` | Harmless. Your terminal sets this old variable, probably in `~/.bashrc`; you can remove that line. |
| `libEGL warning: ... failed to create dri2 screen`, `Binding loop detected` | Harmless messages from the graphics driver and Gazebo's window. |
| `/clock` is silent | The simulation is paused (press play), or the bridge failed; read the `gz_bridge` lines in the launch output. |
| `check_milestone_1.py` fails on TF or mass | Is another robot's `robot_state_publisher` running? `ros2 node list` shows it. |
| Topics from another computer or project appear | Pick a private domain in every terminal: `export ROS_DOMAIN_ID=42`. |
| RViz shows no robot | Check that the fixed frame is `odom`, or `base_link` if you use `ground_truth_tf:=false`. |
