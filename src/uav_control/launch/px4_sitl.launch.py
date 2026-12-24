"""Start PX4 SITL for the UAV that is already in Gazebo, its ROS 2 link and the flight commander."""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

SHARE = Path(get_package_share_directory('uav_control'))


def default_external_dir():
    """Return <workspace>/external, where tools/setup_px4.sh puts PX4 and the agent."""
    # SHARE is <workspace>/install/uav_control/share/uav_control
    return str(SHARE.parents[3] / 'external')


def start(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    external = Path(value('external_dir')).expanduser()
    build = external / 'PX4-Autopilot' / 'build' / 'px4_sitl_uavlab'
    agent = external / 'Micro-XRCE-DDS-Agent' / 'build' / 'MicroXRCEAgent'
    for program in (build / 'bin' / 'px4', agent):
        if not program.is_file():
            raise RuntimeError(f'{program} not found. Run: bash tools/setup_px4.sh')

    # PX4 keeps its logs here. Saved parameters are removed so that every start
    # uses exactly the values in px4_params.yaml.
    work_dir = Path(os.environ.get('ROS_HOME', '~/.ros')).expanduser() / 'uav_px4'
    work_dir.mkdir(parents=True, exist_ok=True)
    for file in work_dir.glob('parameters*.bson'):
        file.unlink()

    environment = {
        'PX4_SIMULATOR': 'gz',
        'PX4_SYS_AUTOSTART': '4001',       # x500: same motor layout and thrust constants
        'PX4_GZ_STANDALONE': '1',          # attach to the running Gazebo
        'PX4_GZ_WORLD': value('world'),
        'PX4_GZ_MODEL_NAME': 'uav',
    }
    params = yaml.safe_load((SHARE / 'config' / 'px4_params.yaml').read_text())
    environment.update({f'PX4_PARAM_{name}': str(setting) for name, setting in params.items()})

    return [
        ExecuteProcess(
            cmd=[str(agent), 'udp4', '-p', '8888'], name='xrce_agent', output='log'),
        ExecuteProcess(
            cmd=[str(build / 'bin' / 'px4'), '-d', '-s', 'etc/init.d-posix/rcS',
                 '-w', str(work_dir), str(build / 'etc')],
            name='px4', additional_env=environment, output='screen'),
        Node(
            package='uav_control',
            executable='flight_commander.py',
            output='screen',
            parameters=[str(SHARE / 'config' / 'flight_commander.yaml')]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='indoor_lab'),
        DeclareLaunchArgument(
            'external_dir', default_value=default_external_dir(),
            description='Folder with PX4-Autopilot and Micro-XRCE-DDS-Agent'),
        OpaqueFunction(function=start),
    ])
