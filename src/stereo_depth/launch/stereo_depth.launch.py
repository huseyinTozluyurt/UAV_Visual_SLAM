"""Compute disparity, depth image and point cloud from the stereo camera.

  ros2 launch stereo_depth stereo_depth.launch.py

Usually started by simulation.launch.py with depth:=true. It also works on a
recording that is played back with --clock.

The images are already rectified (see docs/sensors.md), so no rectification node
is started. A node computes only while something subscribes to its output.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    def component(package, plugin, name, remappings):
        return ComposableNode(
            package=package, plugin=plugin, name=name, namespace='/uav/stereo',
            parameters=[LaunchConfiguration('depth_config'), {'use_sim_time': True}],
            remappings=remappings)

    return LaunchDescription([
        DeclareLaunchArgument(
            'depth_config',
            default_value=PathJoinSubstitution([
                FindPackageShare('stereo_depth'), 'config', 'stereo_depth.yaml']),
            description='Parameters of the stereo matching'),
        ComposableNodeContainer(
            name='stereo_depth_container',
            namespace='/uav/stereo',
            package='rclcpp_components',
            executable='component_container_mt',      # lets matching and point cloud run in parallel
            output='screen',
            composable_node_descriptions=[
                component('stereo_image_proc', 'stereo_image_proc::DisparityNode', 'disparity_node', [
                    ('left/image_rect', 'left/image_raw'),
                    ('right/image_rect', 'right/image_raw')]),
                component('stereo_depth', 'stereo_depth::DepthImageNode', 'depth_image_node', []),
                component('stereo_image_proc', 'stereo_image_proc::PointCloudNode', 'point_cloud_node', [
                    ('left/image_rect_color', 'left/image_raw'),
                    ('points2', 'points')]),
            ],
            # Point clouds are large, so they need the same shared memory setting as images.
            additional_env={
                'FASTRTPS_DEFAULT_PROFILES_FILE': PathJoinSubstitution([
                    FindPackageShare('stereo_camera'), 'config', 'fastdds_images.xml']),
            }),
    ])
