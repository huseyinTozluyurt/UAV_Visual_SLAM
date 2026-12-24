"""Record everything a SLAM or detection system needs into a rosbag2 file (MCAP).

  ros2 launch uav_bringup record_dataset.launch.py output:=~/bags/tour_1

Raw images from both cameras take about 55 MB per second, so 3 minutes need 10 GB.
Stop with Ctrl+C. Play back with play_dataset.launch.py.
"""
from pathlib import Path
import shutil

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration

TOPICS = [
    '/uav/stereo/left/image_raw', '/uav/stereo/left/camera_info',
    '/uav/stereo/right/image_raw', '/uav/stereo/right/camera_info',
    '/uav/imu/data', '/tf', '/tf_static', '/uav/ground_truth/odom', '/robot_description',
]
MIN_FREE_GB = 5


def record(context):
    output = Path(LaunchConfiguration('output').perform(context)).expanduser().absolute()
    if output.exists():
        raise RuntimeError(f'{output} already exists; choose another output')
    output.parent.mkdir(parents=True, exist_ok=True)
    free = shutil.disk_usage(output.parent).free / 1e9
    if free < MIN_FREE_GB:
        raise RuntimeError(f'only {free:.1f} GB free at {output.parent}; at least {MIN_FREE_GB} GB is needed')
    return [ExecuteProcess(
        cmd=['ros2', 'bag', 'record', '--storage', 'mcap', '--use-sim-time',
             '--output', str(output), '--topics', *TOPICS],
        output='screen')]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('output', description='New folder for the recording'),
        OpaqueFunction(function=record),
    ])
