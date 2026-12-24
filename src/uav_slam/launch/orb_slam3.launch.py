"""Start visual SLAM on the UAV's stereo camera. Start the simulation first.

  ros2 launch uav_slam orb_slam3.launch.py
  ros2 launch uav_slam orb_slam3.launch.py rviz:=true
  ros2 launch uav_slam orb_slam3.launch.py map_folder:=~/my_maps
  ros2 launch uav_slam orb_slam3.launch.py load_map:=maps/map_2026-12-24_10-30-00
  ros2 launch uav_slam orb_slam3.launch.py publish_odom:=true   # simulation with ground_truth_tf:=false
"""
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

SHARE = Path(get_package_share_directory('uav_slam'))
# SHARE is <workspace>/install/uav_slam/share/uav_slam
WORKSPACE = SHARE.parents[3]
VOCABULARY = WORKSPACE / 'external' / 'ORB_SLAM3' / 'Vocabulary' / 'ORBvoc.txt'


def absolute(context, name):
    """The folder given as a launch option; ~ is allowed, and empty stays empty."""
    value = LaunchConfiguration(name).perform(context)
    return str(Path(value).expanduser().absolute()) if value else ''


def start(context):
    if not (Path(get_package_prefix('uav_slam')) / 'lib' / 'uav_slam' / 'orb_slam3_node').exists():
        raise RuntimeError('the SLAM node is not built. Run: bash tools/setup_orb_slam3.sh '
                           '&& colcon build --packages-select uav_slam')
    return [Node(
        package='uav_slam',
        executable='orb_slam3_node',
        # ORB-SLAM3 prints a lot to stdout; that goes only to the log file.
        output={'stdout': {'log'}, 'stderr': {'log', 'screen'}},
        parameters=[LaunchConfiguration('config'), {
            'vocabulary': LaunchConfiguration('vocabulary'),
            'publish_odom': ParameterValue(LaunchConfiguration('publish_odom'), value_type=bool),
            'map_folder': absolute(context, 'map_folder'),
            'load_map': absolute(context, 'load_map'),
        }])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('publish_odom', default_value='false',
                              description='Also publish odom -> base_link, from visual odometry'),
        DeclareLaunchArgument('map_folder', default_value=str(WORKSPACE / 'maps'),
                              description='Where /uav/slam/save_map puts new maps'),
        DeclareLaunchArgument('load_map', default_value='',
                              description='Folder of a saved map to continue with'),
        DeclareLaunchArgument('config', default_value=str(SHARE / 'config' / 'orb_slam3.yaml'),
                              description='Parameters of the SLAM node'),
        DeclareLaunchArgument('vocabulary', default_value=str(VOCABULARY)),
        DeclareLaunchArgument('rviz', default_value='false', description='true also opens RViz'),
        OpaqueFunction(function=start),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2_slam',
            arguments=['-d', str(SHARE / 'config' / 'slam.rviz')],
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
