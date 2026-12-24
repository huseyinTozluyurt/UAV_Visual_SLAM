"""Start the whole simulation: laboratory, UAV, sensors, bridge, TF and PX4, optionally RViz.

  ros2 launch uav_bringup simulation.launch.py
  ros2 launch uav_bringup simulation.launch.py headless:=true
  ros2 launch uav_bringup simulation.launch.py px4:=false
  ros2 launch uav_bringup simulation.launch.py cameras:=false
  ros2 launch uav_bringup simulation.launch.py depth:=true rviz:=true
  ros2 launch uav_bringup simulation.launch.py x:=-3 y:=8.2 rviz:=true
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def include(package, launch_file, names=(), condition=None, **fixed):
    arguments = {name: LaunchConfiguration(name) for name in names}
    arguments.update(fixed)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare(package), 'launch', launch_file])),
        launch_arguments=arguments.items(), condition=condition)


def generate_launch_description():
    arguments = {
        'world': ('indoor_lab', 'World file in uav_gazebo/worlds, without .sdf'),
        'headless': ('false', 'true runs Gazebo without its window'),
        'px4': ('true', 'false leaves out PX4 and flight control'),
        'cameras': ('true', 'false leaves out the simulated cameras, which take most of the computing time'),
        'stereo_config': (
            PathJoinSubstitution([FindPackageShare('stereo_camera'), 'config', 'stereo_camera.yaml']),
            'Parameters of the stereo camera'),
        'depth': ('false', 'true also computes a depth image and a point cloud from the stereo camera'),
        'true_depth': ('false', 'true adds an exact depth image to compare with, for check_stereo_depth.py'),
        'ground_truth_tf': ('true', 'Publish odom -> base_link from Gazebo ground truth'),
        'rviz': ('false', 'true also opens RViz'),
        'x': ('0.0', 'Spawn position, metres east of the landing pad'),
        'y': ('0.0', 'Spawn position, metres north of the landing pad'),
        'z': ('0.20', 'Height of base_link at spawn'),
        'yaw': ('0.0', 'Spawn heading in radians, 0 = east'),
    }
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=default, description=text)
          for name, (default, text) in arguments.items()],
        include('uav_gazebo', 'lab_world.launch.py', ['world', 'headless', 'ground_truth_tf']),
        include('uav_description', 'description.launch.py', ['cameras', 'stereo_config', 'true_depth'],
                use_sim_time='true'),
        include('stereo_camera', 'stereo_camera.launch.py', ['true_depth'],
                condition=IfCondition(LaunchConfiguration('cameras'))),
        include('stereo_depth', 'stereo_depth.launch.py',
                condition=IfCondition(LaunchConfiguration('depth'))),
        include('uav_gazebo', 'spawn_uav.launch.py', ['world', 'x', 'y', 'z', 'yaw']),
        include('uav_control', 'px4_sitl.launch.py', ['world'],
                condition=IfCondition(LaunchConfiguration('px4'))),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', PathJoinSubstitution([
                FindPackageShare('uav_bringup'), 'config', 'simulation.rviz'])],
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
