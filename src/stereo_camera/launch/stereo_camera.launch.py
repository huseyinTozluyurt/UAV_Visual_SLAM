"""Bring the stereo camera's images and calibration from Gazebo to ROS 2.

This bridge runs in its own process, so that the image traffic cannot delay
/clock, the IMU or odometry.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = PathJoinSubstitution([FindPackageShare('stereo_camera'), 'config'])

    def bridge(name, config_file, condition=None):
        return Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name=name,
            output='screen',
            parameters=[{
                'config_file': PathJoinSubstitution([config, config_file]),
                'use_sim_time': True,
            }],
            additional_env={
                'FASTRTPS_DEFAULT_PROFILES_FILE': PathJoinSubstitution([config, 'fastdds_images.xml']),
            },
            condition=condition)

    return LaunchDescription([
        DeclareLaunchArgument(
            'true_depth', default_value='false', description='true also bridges the exact depth image'),
        bridge('stereo_bridge', 'bridge.yaml'),
        bridge('true_depth_bridge', 'true_depth_bridge.yaml', IfCondition(LaunchConfiguration('true_depth'))),
    ])
