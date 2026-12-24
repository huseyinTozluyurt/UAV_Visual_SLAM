"""Check the world file, its models and the free space the UAV needs."""
from concurrent.futures import ThreadPoolExecutor
import filecmp
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml

PACKAGE = Path(__file__).resolve().parent.parent
MODELS = PACKAGE / 'models'
WORLD_FILE = PACKAGE / 'worlds' / 'indoor_lab.sdf'
WORLD = ET.parse(WORLD_FILE).getroot().find('world')
MODEL_FILES = sorted(MODELS.glob('*/model.sdf'))
UAV_RADIUS = 0.38         # m, from the centre to the tip of a propeller


def matrix(text):
    """Return the 4x4 transform of an SDF pose."""
    x, y, z, roll, pitch, yaw = map(float, (text or '0 0 0 0 0 0').split())
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, x],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, y],
        [-sp, cp * sr, cp * cr, z], [0, 0, 0, 1]])


def obstacles():
    """Yield (model name, world to shape transform, half size) of every obstacle; round shapes count as boxes."""
    for include in WORLD.findall('include'):
        name = include.findtext('uri').removeprefix('model://')
        placed = matrix(include.findtext('pose'))
        for link in ET.parse(MODELS / name / 'model.sdf').getroot().iter('link'):
            for collision in link.findall('collision'):
                shape = collision.find('geometry')[0]
                assert shape.tag in ('box', 'cylinder', 'sphere'), f'{name}: unknown collision shape {shape.tag}'
                if shape.tag == 'box':
                    half = np.array([float(v) for v in shape.findtext('size').split()]) / 2
                else:
                    radius = float(shape.findtext('radius'))
                    half = np.array([radius, radius, float(shape.findtext('length', 2 * radius)) / 2])
                pose = placed @ matrix(link.findtext('pose')) @ matrix(collision.findtext('pose'))
                yield name, np.linalg.inv(pose), half


OBSTACLES = list(obstacles())


def clearance(points):
    """Return the smallest distance from the points to any obstacle, and that obstacle."""
    points = np.c_[points, np.ones(len(points))]
    return min((float(np.linalg.norm(np.maximum(
        np.abs((points @ inverse.T)[:, :3]) - half, 0), axis=1).min()), name)
        for name, inverse, half in OBSTACLES)


def test_world_name_equals_file_name():
    assert WORLD.get('name') == WORLD_FILE.stem           # lab_world.launch.py relies on this


def test_physics_step_suits_px4():
    assert float(WORLD.findtext('physics/max_step_size')) == 0.004


def test_required_world_plugins_present():
    names = {plugin.get('name').split('::')[-1] for plugin in WORLD.findall('plugin')}
    assert names >= {'Physics', 'UserCommands', 'SceneBroadcaster', 'Imu', 'AirPressure', 'Sensors'}


def test_model_names_match_their_folders():
    for file in MODEL_FILES:
        assert ET.parse(file).getroot().find('model').get('name') == file.parent.name
        config = ET.parse(file.parent / 'model.config').getroot()
        assert (file.parent / config.findtext('sdf')).is_file()


def test_textures_and_meshes_exist():
    for file in [*MODEL_FILES, WORLD_FILE]:
        for element in ET.parse(file).getroot().iter():
            text = (element.text or '').strip()
            if text.startswith('model://') and element.tag != 'uri' or text.endswith(('.obj', '.dae', '.stl')):
                path = MODELS / text.removeprefix('model://') if text.startswith('model://') else file.parent / text
                assert path.is_file(), f'{file.parent.name}: {text}'


def test_everything_in_the_laboratory_is_static():
    for file in MODEL_FILES:
        assert ET.parse(file).getroot().findtext('model/static') == 'true', file.parent.name


@pytest.mark.skipif(shutil.which('gz') is None, reason='needs the gz command')
def test_gazebo_accepts_every_file():
    environment = {**os.environ, 'GZ_SIM_RESOURCE_PATH': str(MODELS), 'SDF_PATH': str(MODELS)}

    def check(file):
        return file, subprocess.run(
            ['gz', 'sdf', '-k', str(file)], capture_output=True, text=True, env=environment)
    with ThreadPoolExecutor(4) as pool:
        results = list(pool.map(check, [*MODEL_FILES, WORLD_FILE]))
    for file, result in results:
        assert 'Valid' in result.stdout and 'Error' not in result.stderr, f'{file}: {result.stderr}'


def test_room_models_are_up_to_date(tmp_path):
    """The models must be what the generator makes of config/lab_rooms.yaml."""
    copy = tmp_path / 'uav_gazebo'
    for folder in ('config', 'scripts'):
        shutil.copytree(PACKAGE / folder, copy / folder)
    (copy / 'models').mkdir()
    subprocess.run([sys.executable, copy / 'scripts' / 'generate_lab_assets.py', '--rooms'], check=True)
    generated = [f for f in (copy / 'models').rglob('*') if f.is_file()]
    assert generated
    for file in generated:
        assert filecmp.cmp(file, MODELS / file.relative_to(copy / 'models'), shallow=False), file.name


def test_tour_keeps_clear_of_obstacles():
    route = yaml.safe_load((PACKAGE.parent / 'uav_bringup' / 'config' / 'lab_tour.yaml').read_text())
    stops = np.array([[w['x'], w['y'], route['height']] for w in route['waypoints']])
    for start, end in zip(stops, stops[1:]):
        steps = np.linspace(0, 1, max(int(np.linalg.norm(end - start) / 0.05), 2))[:, None]
        distance, name = clearance(start + steps * (end - start))
        assert distance > UAV_RADIUS + 0.15, f'{distance:.2f} m from {name} between {start} and {end}'


@pytest.mark.parametrize('x, y', [(0, 0), (-3, 8.2), (11.5, 1.5)])      # as given in README.md
def test_documented_spawn_points_are_free(x, y):
    heights = np.linspace(UAV_RADIUS + 0.03, 1.5, 30)[:, None]       # high enough to ignore the floor
    distance, name = clearance(np.hstack([np.tile([x, y], (30, 1)), heights]))
    assert distance > UAV_RADIUS, f'{distance:.2f} m from {name}'
