"""Check the UAV model: mass, inertia, propulsion, frames and sensors."""
import math
from pathlib import Path
import shutil
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import xacro
import yaml

SOURCE = Path(__file__).resolve().parent.parent
FILE = SOURCE / 'urdf' / 'uav.urdf.xacro'
AIRFRAME = yaml.safe_load((SOURCE / 'config' / 'airframe.yaml').read_text())
IMU = yaml.safe_load((SOURCE / 'config' / 'imu.yaml').read_text())
CAMERA_FILE = SOURCE.parent / 'stereo_camera' / 'config' / 'stereo_camera.yaml'
CAMERA = yaml.safe_load(CAMERA_FILE.read_text())
GRAVITY = 9.8


def build(**arguments):
    text = xacro.process_file(str(FILE), mappings=arguments).toxml()
    return ET.fromstring(text)


UAV = build()


def numbers(text):
    return np.array([float(v) for v in text.split()])


def offset(element):
    origin = element.find('origin')
    return np.zeros(3) if origin is None else numbers(origin.get('xyz', '0 0 0'))


def positions(robot):
    """Return the position of every link in base_link. All joints here are unrotated or lead to leaves."""
    place = {'base_link': np.zeros(3)}
    joints = list(robot.findall('joint'))
    while joints:
        ready = [j for j in joints if j.find('parent').get('link') in place]
        assert ready, 'some links are not connected to base_link'
        for joint in ready:
            place[joint.find('child').get('link')] = (
                place[joint.find('parent').get('link')] + offset(joint))
            joints.remove(joint)
    return place


def sensors(robot, kind):
    return {s.get('name'): s for s in robot.iter('sensor') if s.get('type') == kind}


def test_all_links_form_one_tree():
    links = {link.get('name') for link in UAV.findall('link')}
    children = [j.find('child').get('link') for j in UAV.findall('joint')]
    assert set(positions(UAV)) == links and len(children) == len(set(children)) == len(links) - 1


def test_total_mass():
    assert sum(float(m.get('value')) for m in UAV.iter('mass')) == pytest.approx(2.0, abs=0.001)


def test_inertias_are_physical():
    for link in UAV.findall('link'):
        inertia = link.find('inertial/inertia')
        if inertia is not None:
            a, b, c = sorted(float(inertia.get(k)) for k in ('ixx', 'iyy', 'izz'))
            assert a > 0 and a + b >= c * (1 - 1e-9), link.get('name')


def test_centre_of_mass_is_between_the_rotors():
    place, total, moment = positions(UAV), 0.0, np.zeros(3)
    for link in UAV.findall('link'):
        inertial = link.find('inertial')
        if inertial is not None:
            mass = float(inertial.find('mass').get('value'))
            total, moment = total + mass, moment + mass * (place[link.get('name')] + offset(inertial))
    assert np.abs((moment / total)[:2]).max() < 0.001


def test_rotors_follow_px4_numbering():
    place, d = positions(UAV), AIRFRAME['arm']['offset']
    expected = {0: (d, -d, 'ccw'), 1: (-d, d, 'ccw'), 2: (d, d, 'cw'), 3: (-d, -d, 'cw')}
    motors = {int(p.findtext('actuator_number')): p.findtext('turningDirection')
              for p in UAV.iter('plugin') if 'MulticopterMotorModel' in p.get('name')}
    for index, (x, y, direction) in expected.items():
        assert place[f'rotor_{index}'][:2] == pytest.approx((x, y)) and motors[index] == direction


def test_thrust_is_sufficient():
    r = AIRFRAME['rotor']
    assert 4 * r['thrust_constant'] * r['max_speed'] ** 2 > 1.5 * 2.0 * GRAVITY


def test_px4_hover_throttle_fits_the_mass():
    params = yaml.safe_load((SOURCE.parent / 'uav_control' / 'config' / 'px4_params.yaml').read_text())
    hover = math.sqrt(2.0 * GRAVITY / 4 / AIRFRAME['rotor']['thrust_constant'])
    assert params['MPC_THR_HOVER'] == pytest.approx((hover - 150) / 850, abs=0.02)


def test_px4_sensors_keep_their_names():
    base = next(g for g in UAV.findall('gazebo') if g.get('reference') == 'base_link' and g.find('sensor') is not None)
    assert {s.get('name') for s in base.findall('sensor')} >= {'imu_sensor', 'air_pressure_sensor'}


def test_imu_noise_is_converted_to_samples():
    noise = sensors(UAV, 'imu')['slam_imu'].find('.//angular_velocity/x/noise')
    assert float(noise.findtext('stddev')) == pytest.approx(
        IMU['gyroscope_noise_density'] * math.sqrt(IMU['rate']))


@pytest.mark.skipif(shutil.which('gz') is None, reason='needs the gz command')
def test_gazebo_can_read_the_model(tmp_path):
    file = tmp_path / 'uav.urdf'
    file.write_bytes(ET.tostring(UAV))
    result = subprocess.run(['gz', 'sdf', '-p', str(file)], capture_output=True, text=True)
    model = ET.fromstring(result.stdout[result.stdout.index('<sdf'):]).find('model')
    assert len(list(model.iter('sensor'))) == 5 and 'Error' not in result.stderr


# --- Stereo camera ----------------------------------------------------------
def test_camera_meets_the_specification():
    assert (CAMERA['image_width'], CAMERA['image_height'], CAMERA['frame_rate']) == (640, 480, 30)
    assert CAMERA['baseline'] == 0.12 and CAMERA['horizontal_fov'] == pytest.approx(math.pi / 2, abs=1e-6)


def test_both_cameras_have_the_same_settings():
    cameras = sensors(UAV, 'camera')
    left, right = (ET.tostring(cameras[f'{side}_camera']).decode() for side in ('left', 'right'))
    normal = right.replace('right', 'left').replace('0 -0.06 0', '0 0.06 0')
    assert left == normal


def test_optical_frames_are_one_baseline_apart():
    place = positions(UAV)
    gap = place['left_camera_optical_frame'] - place['right_camera_optical_frame']
    assert gap == pytest.approx([0, CAMERA['baseline'], 0])


def test_propellers_are_outside_the_images():
    """No point of a propeller may lie inside the view of either camera."""
    place, r = positions(UAV), AIRFRAME['rotor']['radius']
    slope_x = math.tan(CAMERA['horizontal_fov'] / 2)
    slope_y = slope_x * CAMERA['image_height'] / CAMERA['image_width']
    angles = np.linspace(0, 2 * math.pi, 360)
    for side in ('left', 'right'):
        for index in range(4):
            rim = place[f'rotor_{index}'] - place[f'{side}_camera_optical_frame'] + r * np.c_[
                np.cos(angles), np.sin(angles), np.zeros(360)]
            ahead = rim[rim[:, 0] > 0.0]
            seen = (np.abs(ahead[:, 1]) < slope_x * ahead[:, 0]) & (np.abs(ahead[:, 2]) < slope_y * ahead[:, 0])
            assert not seen.any(), f'rotor_{index} in the {side} image'


def test_camera_file_controls_the_model(tmp_path):
    custom = {**CAMERA, 'image_width': 320, 'image_height': 240, 'baseline': 0.2, 'noise_stddev': 0}
    file = tmp_path / 'camera.yaml'
    file.write_text(yaml.safe_dump(custom))
    robot = build(stereo_config=str(file))
    place, camera = positions(robot), sensors(robot, 'camera')['left_camera']
    assert place['left_camera_optical_frame'][1] == pytest.approx(0.1)
    assert camera.findtext('camera/image/width') == '320' and camera.find('camera/noise') is None


@pytest.mark.parametrize('arguments, cameras, depth', [
    ({}, 2, 0), ({'cameras': 'false'}, 0, 0), ({'true_depth': 'true'}, 2, 1),
    ({'cameras': 'false', 'true_depth': 'true'}, 0, 0)])
def test_camera_switches(arguments, cameras, depth):
    robot = build(**arguments)
    assert (len(sensors(robot, 'camera')), len(sensors(robot, 'depth_camera'))) == (cameras, depth)
    assert 'left_camera_optical_frame' in positions(robot)


@pytest.mark.parametrize('bridge', ['bridge.yaml', 'true_depth_bridge.yaml'])
def test_bridged_camera_topics_exist(bridge):
    robot = build(true_depth='true')
    topics = {e.text for s in robot.iter('sensor') for e in s.iter() if e.tag in ('topic', 'camera_info_topic')}
    entries = yaml.safe_load((CAMERA_FILE.parent / bridge).read_text())
    assert entries and all(e['gz_topic_name'] in topics for e in entries)
