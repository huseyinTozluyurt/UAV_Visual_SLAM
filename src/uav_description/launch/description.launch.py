"""Publish /robot_description and the UAV's own TF tree (base_link and below)."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('uav_description')
    urdf = Command([
        'xacro ', PathJoinSubstitution([share, 'urdf', 'uav.urdf.xacro']),
        ' airframe_config:=', LaunchConfiguration('airframe_config'),
        ' imu_config:=', LaunchConfiguration('imu_config'),
        ' stereo_config:=', LaunchConfiguration('stereo_config'),
        ' cameras:=', LaunchConfiguration('cameras'),
        ' true_depth:=', LaunchConfiguration('true_depth'),
    ])
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'cameras', default_value='true', description='false leaves out the simulated cameras'),
        DeclareLaunchArgument(
            'true_depth', default_value='false', description='true adds an exact depth image, for testing'),
        DeclareLaunchArgument(
            'airframe_config',
            default_value=PathJoinSubstitution([share, 'config', 'airframe.yaml']),
            description='Physical parameters of the quadcopter'),
        DeclareLaunchArgument(
            'imu_config',
            default_value=PathJoinSubstitution([share, 'config', 'imu.yaml']),
            description='Noise, rate and position of the IMU'),
        DeclareLaunchArgument(
            'stereo_config',
            default_value=PathJoinSubstitution([
                FindPackageShare('stereo_camera'), 'config', 'stereo_camera.yaml']),
            description='Parameters of the stereo camera'),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': ParameterValue(urdf, value_type=str),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }],
            remappings=[('joint_states', '/uav/joint_states')]),
    ])
