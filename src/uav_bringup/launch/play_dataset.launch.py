"""Play a recording made with record_dataset.launch.py, without losing images.

  ros2 launch uav_bringup play_dataset.launch.py input:=~/bags/tour_1
  ros2 launch uav_bringup play_dataset.launch.py input:=~/bags/tour_1 rate:=0.5 depth:=true

Stop the simulation first. Playback provides /clock, so use_sim_time stays true.
Plain "ros2 bag play" works too, but drops most images on their way to subscribers
with "best effort" quality of service. See stereo_camera/config/fastdds_images.xml.
"""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def play(context):
    recording = Path(LaunchConfiguration('input').perform(context)).expanduser().absolute()
    if not (recording / 'metadata.yaml').is_file():
        raise RuntimeError(f'{recording} is not a recording')
    return [ExecuteProcess(
        # The delay gives subscribers time to connect.
        cmd=['ros2', 'bag', 'play', str(recording), '--clock', '100', '--delay', '3',
             '--rate', LaunchConfiguration('rate')],
        additional_env={'FASTRTPS_DEFAULT_PROFILES_FILE': PathJoinSubstitution([
            FindPackageShare('stereo_camera'), 'config', 'fastdds_images.xml'])},
        output='screen')]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('input', description='Folder of the recording'),
        DeclareLaunchArgument('rate', default_value='1.0', description='Playback speed'),
        DeclareLaunchArgument('depth', default_value='false', description='true also computes stereo depth'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('stereo_depth'), 'launch', 'stereo_depth.launch.py'])),
            condition=IfCondition(LaunchConfiguration('depth'))),
        OpaqueFunction(function=play),
    ])
