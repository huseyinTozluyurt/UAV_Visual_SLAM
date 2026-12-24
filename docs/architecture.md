# Architecture

## Data flow

Solid lines exist now. Dashed lines are future work.

```mermaid
flowchart LR
  subgraph Gazebo
    W[indoor_lab world] --- U[uav model]
  end
  D[uav_description<br/>Xacro] -->|/robot_description| RSP[robot_state_publisher]
  RSP -->|/robot_description| C[ros_gz_sim create] --> U
  U -->|joint states, clock| B[ros_gz_bridge]
  B -->|/clock| R[all ROS 2 nodes]
  B -->|/uav/joint_states| RSP
  RSP -->|/tf, /tf_static| R
  P[PX4 SITL] -->|motor speeds| U
  U -->|IMU, pressure, true odometry| P
  P <-->|px4_msgs| X[Micro XRCE-DDS Agent] <-->|/fmu/in, /fmu/out| A[flight_commander]
  T[you, or a planner] -->|takeoff, land, cmd_pose, cmd_vel| A
  B -->|/uav/ground_truth/odom, odom to base_link| R
  U -->|IMU| B
  U -->|images, camera_info| SB[stereo_bridge]
  SB -->|/uav/stereo/*| S[your SLAM and detection]
  SB -->|images| SD[stereo_depth] -->|disparity, depth, points| S
  B -->|/uav/imu/data| S
  S -.->|map to odom, odom to base_link| R
```

## Coordinate frames and who publishes them

All frames follow ROS conventions: x forward, y left, z up. Optical frames use z forward, x right, y down. The Gazebo world is x east, y north, z up, with its origin on the landing pad.

```
map
└─ odom
   └─ base_link
      ├─ arm_*, landing_gear, rotor_0..3
      ├─ imu_link
      └─ stereo_link
         ├─ left_camera_optical_frame
         └─ right_camera_optical_frame
```

Each transform has exactly one owner:

| Transform | Owner now | Later |
|---|---|---|
| `base_link` to everything below it | `robot_state_publisher` | unchanged |
| `odom` to `base_link` | Gazebo ground truth, through `gz_ground_truth_tf_bridge` | visual odometry; start with `ground_truth_tf:=false` |
| `map` to `odom` | `orb_slam3`, while [SLAM](slam.md) runs | unchanged |

For now `odom` coincides with the Gazebo world: its origin is the landing pad, wherever the UAV is spawned.

## ROS 2 interfaces

| Name | Type | Direction |
|---|---|---|
| `/uav/takeoff`, `/uav/land`, `/uav/hold` | `std_srvs/Trigger` service | to the UAV |
| `/uav/cmd_pose` | `geometry_msgs/PoseStamped`, frame `odom` | to the UAV |
| `/uav/cmd_vel` | `geometry_msgs/Twist`, x forward, y left, z up | to the UAV |
| `/uav/flight_state` | `std_msgs/String`: idle, taking_off, hovering, moving, landing | from the UAV |
| `/uav/ground_truth/odom` | `nav_msgs/Odometry` | from Gazebo, for evaluation |
| `/uav/stereo/{left,right}/image_raw`, `camera_info` | `sensor_msgs/Image`, `sensor_msgs/CameraInfo` | from Gazebo, see [sensors.md](sensors.md) |
| `/uav/stereo/depth`, `disparity`, `points` | `sensor_msgs/Image` in metres, `stereo_msgs/DisparityImage`, `sensor_msgs/PointCloud2` | from `stereo_depth`, with `depth:=true` |
| `/uav/stereo/true_depth` | `sensor_msgs/Image` in metres | from Gazebo, for evaluation, with `true_depth:=true` |
| `/uav/imu/data` | `sensor_msgs/Imu` | from Gazebo |
| `/uav/joint_states` | `sensor_msgs/JointState` | from Gazebo |
| `/clock` | `rosgraph_msgs/Clock` | from Gazebo |
| `/robot_description` | `std_msgs/String` | from `robot_state_publisher` |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | see the table above |
| `/fmu/in/*`, `/fmu/out/*` | `px4_msgs` | PX4; only `flight_commander` should write to `/fmu/in` |

Motor commands stay inside Gazebo Transport on `/uav/command/motor_speed` (`gz.msgs.Actuators`, rad/s). They are deliberately not bridged, so that no ROS 2 node can compete with PX4.

## Flight control

- **PX4 attaches to the UAV that is already in Gazebo.** It does not spawn its own model. It uses PX4's x500 airframe unchanged, because our motor layout and thrust constants match it, plus the settings in `px4_params.yaml`. PX4's source code is not modified.
- **PX4 knows its position from Gazebo's ground truth**, fed in as if from an external vision system. GPS and compass are off, because they do not work reliably indoors. The IMU and barometer are simulated with noise. To fly on visual SLAM later, set `SIM_GZ_EN_ODOM` to 0 and publish the SLAM pose on `/fmu/in/vehicle_visual_odometry`.
- **`flight_commander` is the only node that talks to PX4.** It converts between ROS axes (x east, y north, z up) and PX4 axes (x north, y east, z down), and turns targets into setpoints with limited speed and acceleration.
- **If things stop:** when `/uav/cmd_vel` goes silent, the UAV brakes and hovers. When `flight_commander` itself stops, PX4 lands.
- **Time:** PX4 stamps its messages with simulation time, like all other nodes.

All nodes in the launch files set `use_sim_time: true`.

## One description of the UAV

`uav.urdf.xacro` is the only description of the vehicle. `robot_state_publisher` uses it for TF, and Gazebo converts the same text to SDF when it spawns the UAV, so the two cannot drift apart. Gazebo merges the parts on fixed joints into `base_link` and combines their inertias:

| Property | Value |
|---|---|
| Mass | 2.0 kg, of which the stereo camera and IMU are 0.076 kg |
| Centre of mass | on the vertical axis, 1 mm below `base_link`; the battery sits slightly back to balance the camera |
| Inertia Ixx, Iyy, Izz | 0.0224, 0.0267, 0.0418 kg m² |
| Hover speed | 757 of 1000 rad/s per rotor |
| Thrust to weight | 1.74 |
| Width over the propellers | 0.60 m; doorways are 1.4 m, corridors 2.25 m clear |

Rotor positions, spin directions and thrust constants match PX4's x500 airframe.

## Files

### uav_description
| File | Purpose |
|---|---|
| `config/airframe.yaml` | Every physical parameter: masses, sizes, rotor constants |
| `config/imu.yaml` | Noise, rate and position of the SLAM IMU |
| `urdf/uav.urdf.xacro` | Top level: puts the parts together |
| `urdf/common.xacro` | Colours and inertia formulas |
| `urdf/airframe.xacro` | Body, arms with motors, landing gear |
| `urdf/px4_sensors.xacro` | IMU, barometer and true odometry that PX4 reads |
| `urdf/imu.xacro` | The IMU for SLAM, `imu_link` |
| `urdf/rotor.xacro` | One propeller, its joint and Gazebo's motor model plugin |
| `launch/description.launch.py` | Runs `robot_state_publisher` |

### uav_gazebo
| File | Purpose |
|---|---|
| `worlds/indoor_lab.sdf` | Floor plan, physics settings, world plugins, and the position of every object |
| `config/lab_rooms.yaml` | Size, wall finish and door openings of each room |
| `config/bridge.yaml` | Topics carried between Gazebo and ROS 2 |
| `config/bridge_ground_truth_tf.yaml` | The transform `odom` to `base_link`, separate so that it can be turned off |
| `config/gui.config` | Gazebo window layout and starting camera view |
| `models/room_*` | Generated room shells |
| `models/lab_materials` | Generated textures |
| `models/*` (others) | Furniture, doors, lights, posters: plain SDF, meant to be edited |
| `scripts/generate_lab_assets.py` | Creates the textures and room shells |
| `launch/lab_world.launch.py` | Starts Gazebo and the bridge |
| `launch/spawn_uav.launch.py` | Spawns the UAV |
| `hooks/resource_path.dsv.in` | Tells Gazebo where the models are when the workspace is sourced |
| `test/test_lab_layout.py` | Checks that rooms and doors line up |

### uav_control
| File | Purpose |
|---|---|
| `config/px4_params.yaml` | PX4 settings for indoor flight, applied at every start |
| `config/flight_commander.yaml` | Speed, acceleration and height limits |
| `scripts/flight_commander.py` | The takeoff, movement and landing interface |
| `launch/px4_sitl.launch.py` | Starts PX4, the agent and `flight_commander` |

### stereo_camera
| File | Purpose |
|---|---|
| `config/stereo_camera.yaml` | Resolution, rate, field of view, baseline, noise and position of the cameras |
| `config/bridge.yaml` | The four camera topics |
| `config/true_depth_bridge.yaml` | The exact depth image, for testing |
| `config/fastdds_images.xml` | Larger DDS buffer, so that no images are lost |
| `urdf/stereo_camera.xacro` | Housing, frames and the two simulated cameras |
| `launch/stereo_camera.launch.py` | Starts the image bridge, in its own process |

### stereo_depth
| File | Purpose |
|---|---|
| `config/stereo_depth.yaml` | Settings of the stereo matching, and the largest depth |
| `launch/stereo_depth.launch.py` | Starts the three nodes below in one process |
| `src/depth_image_node.cpp` | Converts disparity to a depth image in metres |

The matching (`DisparityNode`) and the point cloud (`PointCloudNode`) come from the ROS package `stereo_image_proc`.

### uav_slam
| File | Purpose |
|---|---|
| `config/orb_slam3.yaml` | Settings of ORB-SLAM3 and the frame names |
| `config/slam.rviz` | RViz layout with the map |
| `src/orb_slam3_node.cpp` | Runs ORB-SLAM3 on the stereo images; publishes pose, transforms and map; saves and loads maps |
| `launch/orb_slam3.launch.py` | Starts the SLAM node |
| `scripts/map_route.py` | Flies a route with SLAM running, lands and saves the map |
| `scripts/check_slam.py` | Flies the tour and compares SLAM with ground truth |

### uav_bringup
| File | Purpose |
|---|---|
| `launch/simulation.launch.py` | Starts everything |
| `launch/record_dataset.launch.py` | Records all sensor data to a file |
| `launch/play_dataset.launch.py` | Plays such a file without losing images |
| `config/simulation.rviz` | RViz layout |
| `config/lab_tour.yaml` | Waypoints of the tour through every room |
| `scripts/fly_route.py` | Flies a waypoint file |
| `scripts/check_milestone_1.py` | Milestone 1 test |
| `scripts/check_milestone_2.py` | Milestone 2 test flight |
| `scripts/check_milestone_3.py` | Milestone 3 sensor test |
| `scripts/check_milestone_4.py` | Milestone 4 tour with sensor checks |
| `scripts/check_robustness.py` | Sends wrong, extreme and interrupted commands in flight |
| `scripts/check_stereo_depth.py` | Tour that compares stereo depth with the true depth |
| `scripts/export_map_to_png.py` | Turns a saved point cloud into PNG images |
| `scripts/sensor_monitor.py` | Used by the sensor and depth tests |

Each package also has a `test` folder with tests that need no simulation. `colcon test` runs them.

### tools
| File | Purpose |
|---|---|
| `preflight.sh` | Reports what is installed; changes nothing |
| `setup_px4.sh` | Downloads and builds PX4, the agent and `px4_msgs` |
| `setup_orb_slam3.sh` | Downloads and builds ORB-SLAM3 |
| `orb_slam3/` | Build file and small corrections for ORB-SLAM3, used by that script |

### notebooks
| File | Purpose |
|---|---|
| `getting_started.ipynb` | Loads and plots a SLAM map, on this computer or on Colab; the start for new notebooks |
| `01_mathematical_point_cloud_analysis_requirements.ipynb` | Size, shape and spread of a map |
| `02_point_cloud_diagnostics.ipynb` | Floor, density and clusters of a map |
| `point_cloud_diagnostics-v3.ipynb` | The complete diagnosis, with local geometry and the flight |
| `03_map_enhancement_ml.ipynb` | Filters a map, fills its surfaces and scores the result |
| `requirements.txt` | Python packages for the notebooks, installed in their own environment |

## Gazebo plugins

All ship with Gazebo Harmonic. World plugins (in `indoor_lab.sdf`):

| Plugin | Needed for |
|---|---|
| Physics, UserCommands, SceneBroadcaster | Simulation, spawning, GUI |
| Contact | Contact sensors, if any are added |
| Imu | PX4's IMU and the SLAM IMU |
| AirPressure | PX4's barometer |
| Magnetometer | Unused; ready for tests with a compass |
| Sensors (ogre2) | Stereo camera |

UAV plugins: MulticopterMotorModel (one per rotor), JointStatePublisher and OdometryPublisher (ground truth).

## The laboratory as a SLAM test

- The main lab, north corridor and east corridor form a loop, for loop-closure tests.
- Light ranges from bright and cool (main lab), through daylight mixed with warm light (office), to dim (east corridor, storage room). The west end of the north corridor has no lamp.
- Walls use six different finishes. Posters, whiteboards and tool boards give distinctive features. The six poster designs appear twice each, in different rooms, which also tests a SLAM system against false loop closures.
- Obstacles stand at floor, table and flying height: boxes and crates, benches, a pendant lamp at 2.05 m, and ducts at 2.6 m.
