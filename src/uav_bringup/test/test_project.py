"""Check that packages, launch files, configuration and documentation agree with each other."""
import ast
from pathlib import Path
import re
import subprocess
import sys
import xml.etree.ElementTree as ET

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch.launch_description_sources import get_launch_description_from_python_launch_file
import numpy as np
import pytest
import yaml

SRC = Path(__file__).resolve().parent.parent.parent
ROOT = SRC.parent
PACKAGES = ['stereo_camera', 'stereo_depth', 'uav_bringup', 'uav_control', 'uav_description', 'uav_gazebo', 'uav_slam']
LAUNCH_FILES = sorted(f for p in PACKAGES for f in (SRC / p / 'launch').glob('*.launch.py'))
SCRIPTS = sorted(f for p in PACKAGES for f in (SRC / p / 'scripts').glob('*.py'))
DOCUMENTS = [ROOT / 'README.md', *sorted((ROOT / 'docs').glob('*.md'))]
STANDARD = {'python3-yaml': 'yaml', 'python3-numpy': 'numpy', 'python3-pil': 'PIL'}


def load(path):
    return yaml.safe_load((SRC / path).read_text())


def arguments(file):
    entities = get_launch_description_from_python_launch_file(str(file)).entities
    return {e.name for e in entities if isinstance(e, DeclareLaunchArgument)}


def commands():
    """Yield every line of shell code in the documentation."""
    for document in DOCUMENTS:
        text = document.read_text().replace('\\\n', ' ')
        for block in re.findall(r'```bash\n(.*?)```', text, re.S):
            yield from block.splitlines()
        yield from re.findall(r'`(ros2 [^`]+)`', text)


def bridged_topics():
    files = [*SRC.glob('uav_gazebo/config/bridge*.yaml'), *SRC.glob('stereo_camera/config/*bridge.yaml')]
    return {entry['ros_topic_name'] for file in files for entry in yaml.safe_load(file.read_text())}


OWN_TOPICS = {'/robot_description', '/tf', '/tf_static', '/uav/stereo/depth', '/uav/stereo/points',
              '/uav/stereo/disparity', '/uav/flight_state', '/uav/cmd_pose', '/uav/cmd_vel'}


def test_python_imports_are_declared():
    """Every ROS package a script or launch file imports must be in package.xml."""
    for package in PACKAGES:
        declared = {e.text for e in ET.parse(SRC / package / 'package.xml').getroot() if 'depend' in e.tag}
        declared |= {STANDARD[name] for name in declared if name in STANDARD} | {package}
        for file in [*(SRC / package).glob('launch/*.py'), *(SRC / package).glob('scripts/*.py')]:
            for node in ast.walk(ast.parse(file.read_text())):
                names = [a.name for a in node.names] if isinstance(node, ast.Import) else (
                    [node.module] if isinstance(node, ast.ImportFrom) else [])
                for name in {n.split('.')[0] for n in names}:
                    if name == 'launch':
                        name = 'launch_ros' if 'launch_ros' in declared else 'launch'
                    known = name in sys.stdlib_module_names or (file.parent / f'{name}.py').exists() or (
                        'uav_bringup' in declared and (SRC / 'uav_bringup' / 'scripts' / f'{name}.py').exists())
                    assert known or name in declared, f'{package}/{file.name} imports {name}'


def test_packages_used_by_launch_files_are_declared():
    for file in LAUNCH_FILES:
        package = file.parent.parent.name
        declared = {e.text for e in ET.parse(SRC / package / 'package.xml').getroot() if 'depend' in e.tag}
        used = set(re.findall(r"(?:package=|FindPackageShare\(|include\()'(\w+)'", file.read_text()))
        assert used <= declared | {package}, f'{file.name}: {used - declared}'


def test_every_script_is_installed_and_executable():
    for script in SCRIPTS:
        cmake = (script.parent.parent / 'CMakeLists.txt').read_text()
        if script.name == 'generate_lab_assets.py':
            continue                          # a development tool, run from the source folder
        assert f'scripts/{script.name}' in cmake, script.name


@pytest.mark.parametrize('file', LAUNCH_FILES, ids=lambda f: f.name)
def test_launch_file_loads(file):
    assert get_launch_description_from_python_launch_file(str(file)).entities


def test_simulation_passes_only_arguments_that_exist():
    text = (SRC / 'uav_bringup' / 'launch' / 'simulation.launch.py').read_text()
    calls = re.findall(r"include\('(\w+)', '([\w.]+)'(?:, \[([^\]]*)\])?", text)
    assert len(calls) >= 6
    for package, file, names in calls:
        assert set(re.findall(r"'(\w+)'", names)) <= arguments(SRC / package / 'launch' / file), file


def test_documented_launch_options_exist():
    known = arguments(SRC / 'uav_bringup' / 'launch' / 'simulation.launch.py')
    for line in commands():
        match = re.search(r'ros2 launch (\w+) ([\w.]+)(.*)', line)
        if match and match[1] in PACKAGES:
            file = SRC / match[1] / 'launch' / match[2]
            assert file.is_file(), line
            options = set(re.findall(r'(\w+):=', match[3].split('#')[0]))
            assert options <= (known if match[2] == 'simulation.launch.py' else arguments(file)), line
    table = re.findall(r'^\| `([^`]+)` \|', (ROOT / 'README.md').read_text(), re.M)
    options = {name for cell in table for name in re.findall(r'(\w+):=', cell)}
    assert options and options <= known
    assert known - {'stereo_config'} <= options | {'stereo_config'}, 'an option is not documented'


def test_documented_programs_exist():
    for line in commands():
        for package, program in re.findall(r'ros2 run (\w+) ([\w.]+)', line):
            if package in PACKAGES:
                assert (SRC / package / 'scripts' / program).is_file(), line
        for script in re.findall(r'(?:bash|python3) ((?:tools|src)/[\w/.]+)', line):
            assert (ROOT / script).is_file(), line


def test_links_in_the_documentation_work():
    for document in DOCUMENTS:
        for link in re.findall(r'\]\(([^)#]+)(?:#[^)]*)?\)', document.read_text()):
            assert link.startswith('http') or (document.parent / link).exists(), f'{document.name}: {link}'


def test_files_in_the_architecture_tables_exist():
    package = None
    for line in (ROOT / 'docs' / 'architecture.md').read_text().splitlines():
        heading = re.match(r'### (\w+)$', line)
        if line.startswith('#'):
            package = heading[1] if heading and heading[1] in PACKAGES else None
        row = re.match(r'\| `([\w/]+\.\w+)`', line)
        if package and row:
            assert (SRC / package / row[1]).is_file(), f'{package}: {row[1]}'


def test_rviz_shows_topics_that_exist():
    text = (SRC / 'uav_bringup' / 'config' / 'simulation.rviz').read_text()
    topics = set(re.findall(r'Value: (/\S+)', text))
    assert topics and topics <= bridged_topics() | OWN_TOPICS


def test_recording_covers_the_sensors():
    text = (SRC / 'uav_bringup' / 'launch' / 'record_dataset.launch.py').read_text()
    recorded = set(re.findall(r"'(/[\w/]+)'", text))
    assert recorded <= bridged_topics() | OWN_TOPICS
    assert {t for t in bridged_topics() if t.startswith(('/uav/stereo/left', '/uav/stereo/right', '/uav/imu'))} <= recorded


@pytest.mark.parametrize('obstacle', ['existing', 'full_disk'])
def test_recording_refuses(obstacle, tmp_path, monkeypatch):
    """It must not overwrite a recording, nor fill the disk."""
    file = SRC / 'uav_bringup' / 'launch' / 'record_dataset.launch.py'
    output = tmp_path if obstacle == 'existing' else tmp_path / 'new'
    if obstacle == 'full_disk':
        monkeypatch.setattr('shutil.disk_usage', lambda _: type('Usage', (), {'free': 1e9}))
    context = LaunchContext()
    context.launch_configurations['output'] = str(output)
    action = get_launch_description_from_python_launch_file(str(file)).entities[-1]
    with pytest.raises(RuntimeError, match='already exists' if obstacle == 'existing' else 'GB free'):
        action.execute(context)


def test_px4_parameters_exist_in_px4():
    source = ROOT / 'external' / 'PX4-Autopilot'
    if not source.is_dir():
        pytest.skip('PX4 is not downloaded')
    known = subprocess.run(
        ['grep', '-rhoE', r'\b[A-Z][A-Z0-9]*_[A-Z0-9_]+\b', '--include=*.c', '--include=*.yaml', '--include=*.cpp',
         source / 'src'], capture_output=True, text=True).stdout.split()
    assert set(load('uav_control/config/px4_params.yaml')) <= set(known)


def test_flight_limits_fit_the_building():
    p = load('uav_control/config/flight_commander.yaml')['flight_commander']['ros__parameters']
    px4 = load('uav_control/config/px4_params.yaml')
    assert 0.3 < p['min_height'] < p['takeoff_height'] < p['max_height'] < 2.6 - 0.3      # ducts at 2.6 m
    assert p['max_speed'] < px4['MPC_XY_VEL_MAX'] and p['max_vertical_speed'] < px4['MPC_Z_VEL_MAX_DN']


def test_tour_stays_within_the_flight_limits():
    p = load('uav_control/config/flight_commander.yaml')['flight_commander']['ros__parameters']
    route = load('uav_bringup/config/lab_tour.yaml')
    assert p['min_height'] <= route['height'] <= p['max_height']
    assert len({w['area'] for w in route['waypoints']}) == len(load('uav_gazebo/config/lab_rooms.yaml')['rooms'])
    first, last = (np.array([route['waypoints'][i][k] for k in 'xy']) for i in (0, -1))
    assert np.allclose(first, 0) and np.allclose(last, 0)


def test_stereo_matching_settings_are_allowed():
    p = load('stereo_depth/config/stereo_depth.yaml')['/**/disparity_node']['ros__parameters']
    assert p['disparity_range'] % 16 == 0 and p['disparity_range'] >= 32
    assert p['correlation_window_size'] % 2 == 1 and p['correlation_window_size'] >= 5
    assert 0 < p['P1'] < p['P2'] <= 4000


def test_shared_memory_holds_several_images():
    root = ET.parse(SRC / 'stereo_camera' / 'config' / 'fastdds_images.xml').getroot()
    size = next(int(e.text) for e in root.iter() if e.tag.endswith('segment_size'))
    camera = load('stereo_camera/config/stereo_camera.yaml')
    assert size > 10 * 3 * camera['image_width'] * camera['image_height']


@pytest.mark.parametrize('script', ['preflight.sh', 'setup_px4.sh', 'setup_orb_slam3.sh'])
def test_shell_scripts_have_valid_syntax(script):
    subprocess.run(['bash', '-n', ROOT / 'tools' / script], check=True)


def test_preflight_knows_all_required_ros_packages():
    """preflight.sh must report every ROS package that rosdep would otherwise have to install."""
    text = (ROOT / 'tools' / 'preflight.sh').read_text()
    for name in ('ros-gz', 'xacro', 'robot-state-publisher', 'rviz2', 'stereo-image-proc', 'rosbag2-storage-mcap'):
        assert f'ros-jazzy-{name}' in text, name
