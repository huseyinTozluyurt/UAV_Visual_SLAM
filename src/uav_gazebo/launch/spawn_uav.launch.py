"""Spawn the UAV from /robot_description into a running world."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # The skids are 0.17 m below base_link and the landing pad is 0.02 m high,
    # so the default height drops the UAV by 1 cm.
    pose = {'x': '0.0', 'y': '0.0', 'z': '0.20', 'yaw': '0.0'}
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='indoor_lab'),
        *[DeclareLaunchArgument(name, default_value=default) for name, default in pose.items()],
        Node(
            package='ros_gz_sim',
            executable='create',
            output='screen',
            arguments=[
                '-world', LaunchConfiguration('world'),
                '-topic', '/robot_description',
                '-name', 'uav',
                '-x', LaunchConfiguration('x'),
                '-y', LaunchConfiguration('y'),
                '-z', LaunchConfiguration('z'),
                '-Y', LaunchConfiguration('yaw'),
            ]),
    ])
