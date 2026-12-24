# Roadmap

Milestones 1 and 2 each passed on the target computer before the next one started. Milestones 3 and 4 were delivered together, on request.

| Milestone | Content | State |
|---|---|---|
| 1. Simulation environment | Laboratory, physical quadcopter, spawning, ROS 2 bridge | Passed on the target computer, 22 December 2026 |
| 2. Flight control | PX4 v1.18 SITL attached to this UAV, PX4 sensors, ROS 2 link, odometry, and a node for takeoff, hover, movement, yaw and landing | Passed on the target computer, 23 December 2026 |
| 3. Sensors | Stereo camera, `/uav/imu/data`, camera calibration messages, optical frames, synchronisation check | Written; passed in a test container; to be confirmed on the target computer |
| 4. Validation | A scripted flight through every room, with checks of images, synchronisation, IMU, TF and timestamps | Written; tested in a container with small images; to be confirmed on the target computer |
| 5. Stereo depth | Disparity, depth image and coloured point cloud, compared with the true depth in every room | Written; passed in a test container at 640x480, with 5 images per second to save time; to be confirmed on the target computer |
| 6. Visual SLAM | ORB-SLAM3 on the stereo camera: pose, `map` to `odom`, trajectory and map, compared with ground truth on the tour | Written, with saving and loading of maps; tested in a container at 640x480 (map error 3 to 10 cm); to be confirmed on the target computer |

## Acceptance criteria

| Criterion | Milestone |
|---|---|
| Gazebo launches the indoor laboratory | 1 |
| The quadcopter spawns correctly | 1 |
| Physically meaningful mass and inertia | 1 |
| ROS 2 communicates with Gazebo | 1 |
| Simulation time is configured correctly | 1 |
| The workspace builds and launches reproducibly | 1 |
| Basic controlled flight | 2 |
| Both cameras publish RGB images | 3 |
| Calibration information is available | 3 |
| The IMU publishes data | 3 |
| Sensor frames are configured correctly | 3 |
| Images and sensor data can be inspected | 4 |

## Known limitations

- PX4 gets its position from Gazebo's ground truth, so flight is more precise than it will be on a visual SLAM estimate.
- The UAV does not avoid obstacles. It flies straight to the position it is given.
- With cameras, simulation speed depends on the graphics card. A slow simulation still gives correct data, because PX4, the sensors and all nodes follow simulated time.
- Physics runs in 4 ms steps, as PX4 expects. The cameras therefore produce frames 32 or 36 ms apart, which is 30.3 Hz on average. Left and right images still share the same instant.
- The cameras are ideal: no lens distortion, motion blur, rolling shutter or automatic exposure. Real images are harder for SLAM.
- Stereo depth is less precise far away, and has no values on plain surfaces; see [sensors.md](sensors.md).
- The orientation in `/uav/imu/data` is exact. A real IMU does not provide this.
- Ceiling lamps do not cast shadows, to save rendering time, so a little light passes through walls. The pendant lamp does cast shadows.
- There is no aerodynamic ground or wall effect.
- All objects are static. Moving people and objects are a later extension.

## After milestone 4

[sensors.md](sensors.md) lists the interfaces each of these can use. Stereo depth is done (step 5 above). Stereo SLAM is done (step 6). Next: commands to land and to return to the station. After that: visual-inertial SLAM.

Visual-inertial SLAM, object detection with PyTorch and YOLO, semantic mapping, and autonomous exploration.
