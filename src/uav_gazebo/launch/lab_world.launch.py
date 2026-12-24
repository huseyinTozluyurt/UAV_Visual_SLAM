"""Start Gazebo with a laboratory world, and the bridge to ROS 2."""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def start_gazebo(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    world_file = PathJoinSubstitution([
        FindPackageShare('uav_gazebo'), 'worlds', value('world') + '.sdf']).perform(context)
    if not Path(world_file).is_file():
        raise RuntimeError(f'{world_file} not found; give the name of a world file, without .sdf')
    gz_args = ['-r', '-v', value('verbosity')]
    if value('headless').lower() == 'true':
        gz_args += ['-s', '--headless-rendering']
    else:
        gz_args += ['--gui-config', PathJoinSubstitution([
            FindPackageShare('uav_gazebo'), 'config', 'gui.config']).perform(context)]
    gz_args.append(world_file)
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])),
        launch_arguments={'gz_args': ' '.join(gz_args), 'on_exit_shutdown': 'true'}.items())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'world', default_value='indoor_lab',
            description='World file in uav_gazebo/worlds, without .sdf. '
                        'The <world name> inside it must be the same.'),
        DeclareLaunchArgument(
            'headless', default_value='false', description='true runs Gazebo without its window'),
        DeclareLaunchArgument(
            'verbosity', default_value='2', description='Gazebo console output, 0 to 4'),
        DeclareLaunchArgument(
            'ground_truth_tf', default_value='true',
            description='Publish odom -> base_link from ground truth. '
                        'Set to false when visual odometry provides it.'),
        OpaqueFunction(function=start_gazebo),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='gz_bridge',
            output='screen',
            parameters=[{
                'config_file': PathJoinSubstitution([
                    FindPackageShare('uav_gazebo'), 'config', 'bridge.yaml']),
                'use_sim_time': True,
            }]),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='gz_ground_truth_tf_bridge',
            output='screen',
            parameters=[{
                'config_file': PathJoinSubstitution([
                    FindPackageShare('uav_gazebo'), 'config', 'bridge_ground_truth_tf.yaml']),
                'use_sim_time': True,
            }],
            condition=IfCondition(LaunchConfiguration('ground_truth_tf'))),
    ])
