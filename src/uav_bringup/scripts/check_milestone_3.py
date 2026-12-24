#!/usr/bin/env python3
"""Check the stereo camera, the IMU and the sensor frames while the UAV stands on the ground.

  ros2 launch uav_bringup simulation.launch.py          # terminal 1
  ros2 run uav_bringup check_milestone_3.py             # terminal 2

The UAV must stand still on level ground with open floor ahead, as it does on the
landing pad. Everything is measured in simulated time, so a slow computer only
makes the check take longer.
"""
import argparse
import math
import sys
import time

import numpy as np
import rclpy
import rclpy.utilities
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_monitor import seconds, SensorMonitor, SIDES, to_array
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException, TransformListener

SAMPLE_TIME = 4.0         # simulated seconds
GRAVITY = 9.8             # m/s^2, from the world file


def rotation(q):
    """Rotation matrix of a quaternion message."""
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rpy_matrix(roll, pitch, yaw):
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr]])


def floor_disparity_slope(left, right, rows, slopes):
    """Return the slope that best explains the floor as disparity = slope * (row - centre).

    Level ground seen by a level stereo pair obeys this exactly, with
    slope = baseline / camera height. It is found by shifting every row of the
    right image and comparing it with the left image.
    """
    grey_left, grey_right = (image.astype(np.float32).mean(axis=2) for image in (left, right))
    height, width = grey_left.shape
    columns = np.arange(width * 0.45, width * 0.75, dtype=np.float32)
    errors = []
    for slope in slopes:
        error = 0.0
        for row in rows:
            shifted = np.interp(columns - slope * (row + 0.5 - height / 2), np.arange(width), grey_right[row])
            a, b = grey_left[row, columns.astype(int)], shifted
            error += np.abs((a - a.mean()) - (b - b.mean())).mean()
        errors.append(error)
    return slopes[int(np.argmin(errors))]


class Checker(Node):
    def __init__(self, stereo_config):
        super().__init__('check_milestone_3', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.failures = 0
        self.parents = {}
        self.lag = []
        self.monitor = SensorMonitor(self, stereo_config)
        self.monitor.on_image = self.on_image
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.create_subscription(TFMessage, '/tf', self.on_tf, 100)

    def on_image(self, side, message):
        self.lag.append(self.now() - seconds(message.header.stamp))

    def on_tf(self, message):
        for transform in message.transforms:
            self.parents.setdefault(transform.child_frame_id, set()).add(transform.header.frame_id)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def report(self, passed, name, detail):
        print(f"[{'PASS' if passed else 'FAIL'}] {name}: {detail}", flush=True)
        self.failures += not passed

    def transform(self, target, source):
        """Return (rotation, translation) of the source frame in the target frame."""
        t = self.buffer.lookup_transform(target, source, rclpy.time.Time()).transform
        return rotation(t.rotation), np.array([t.translation.x, t.translation.y, t.translation.z])

    def collect(self):
        wall = time.monotonic()
        while self.monitor.missing() and time.monotonic() - wall < 60:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.monitor.missing():
            self.report(False, 'Sensor topics', 'nothing on ' + ', '.join(self.monitor.missing())
                        + '; is the simulation running, with cameras?')
            return False
        self.report(True, 'Sensor topics', 'images, calibration and IMU data arrive')
        if not self.wait_until_still():
            self.report(False, 'Standing still', 'the UAV is moving; land it first')
            return False
        self.monitor.reset()
        self.lag.clear()
        start, wall = None, time.monotonic()
        while time.monotonic() - wall < 300:
            rclpy.spin_once(self, timeout_sec=0.1)
            times = self.monitor.image_times['left']
            if times:
                start = start or times[0]
                if times[-1] - start >= SAMPLE_TIME:
                    break
        wall = time.monotonic() - wall
        print(f'       (simulation speed with cameras: {SAMPLE_TIME / wall:.2f} x real time)')
        return True

    def wait_until_still(self):
        """Wait for half a second without shaking, for example after the drop at spawn."""
        wall, count = time.monotonic(), int(0.5 * self.monitor.imu_config['rate'])
        while time.monotonic() - wall < 60:
            rclpy.spin_once(self, timeout_sec=0.1)
            recent = np.array(self.monitor.imu_samples[-count:])
            if len(recent) == count and np.abs(recent[:, 4:7] - [0, 0, GRAVITY]).max() < 0.3:
                return True
        return False

    def check_images(self):
        c, parts, passed = self.monitor.camera, [], True
        for side in SIDES:
            image = self.monitor.images[side]
            pixels = to_array(image)
            passed &= (image.width, image.height, image.encoding) == (c['image_width'], c['image_height'], 'rgb8')
            passed &= image.header.frame_id == f'{side}_camera_optical_frame'
            colour = np.abs(pixels[..., 0].astype(int) - pixels[..., 2]).mean()
            passed &= bool(pixels.std() > 15 and colour > 2)
            parts.append(f'{side} {image.width}x{image.height} {image.encoding}, contrast {pixels.std():.0f}')
        self.report(passed, 'RGB images', '; '.join(parts))

    def check_calibration(self):
        focal, cx, cy = self.monitor.expected_intrinsics()
        passed = True
        for side in SIDES:
            info = self.monitor.infos[side]
            tx = -focal * self.monitor.camera['baseline'] if side == 'right' else 0.0
            passed &= np.allclose(info.k, [focal, 0, cx, 0, focal, cy, 0, 0, 1], atol=0.01)
            passed &= np.allclose(info.p, [focal, 0, cx, tx, 0, focal, cy, 0, 0, 0, 1, 0], atol=0.01)
            passed &= np.allclose(info.r, np.eye(3).ravel()) and not np.any(info.d)
            passed &= info.header.frame_id == f'{side}_camera_optical_frame'
            passed &= bool(set(self.monitor.info_times[side]) & set(self.monitor.image_times[side]))
        self.report(bool(passed), 'Calibration', f'focal length {info.k[0]:.1f} px, centre ({info.k[2]:.0f}, {info.k[5]:.0f}), '
                    f'no distortion, baseline {-info.p[3] / info.p[0]:.3f} m')

    def check_frames(self):
        """Compare TF with the configuration files."""
        c, i = self.monitor.camera, self.monitor.imu_config
        mount, imu_mount = rpy_matrix(*c['mount_rpy']), rpy_matrix(*i['mount_rpy'])
        optical = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])       # columns: x right, y down, z forward
        expected = {'stereo_link': (mount, np.array(c['mount_xyz'])),
                    'imu_link': (imu_mount, np.array(i['mount_xyz']))}
        for side, sign in zip(SIDES, (1, -1)):
            offset = np.array([0, sign * c['baseline'] / 2, 0])
            expected[f'{side}_camera_optical_frame'] = (mount @ optical, np.array(c['mount_xyz']) + mount @ offset)
        try:
            for frame, (r, t) in expected.items():
                actual_r, actual_t = self.transform('base_link', frame)
                if not (np.allclose(actual_r, r, atol=1e-3) and np.allclose(actual_t, t, atol=1e-4)):
                    self.report(False, 'Sensor frames', f'{frame} is at {actual_t.round(4)}, expected {t.round(4)}')
                    return
            _, t = self.transform('left_camera_optical_frame', 'right_camera_optical_frame')
        except TransformException as error:
            self.report(False, 'Sensor frames', str(error))
            return
        shared = {child: parents for child, parents in self.parents.items() if len(parents) > 1}
        self.report(not shared and np.allclose(t, [c['baseline'], 0, 0], atol=1e-4), 'Sensor frames',
                    f'all four are where the configuration puts them; the right camera is {t[0]:.3f} m to the right'
                    if not shared else f'frames with two parents: {shared}')

    def check_stereo_depth(self):
        """Measure the height of the cameras above the floor, from images and calibration alone."""
        try:
            r, t = self.transform('odom', 'left_camera_optical_frame')
        except TransformException:
            print('[SKIP] Stereo depth: needs odom to base_link; start without ground_truth_tf:=false')
            return
        if abs(r[2, 2]) > 0.02 or not 0.05 < t[2] < 0.5:
            self.report(False, 'Stereo depth', 'the UAV must stand on level ground for this check')
            return
        left, right = self.monitor.images['left'], self.monitor.images['right']
        height, slope = left.height, self.monitor.camera['baseline'] / t[2]
        # Rows that show the floor between about 0.7 and 1.7 m ahead of the landing pad's edge.
        rows = range(int(height * 0.58), int(height * 0.70), 2)
        slopes = slope * np.linspace(0.6, 1.5, 181)
        measured = self.monitor.camera['baseline'] / floor_disparity_slope(to_array(left), to_array(right), rows, slopes)
        self.report(abs(measured / t[2] - 1) < 0.05, 'Stereo depth',
                    f'the images put the cameras {measured:.3f} m above the floor, the true height is {t[2]:.3f} m')

    def check_imu(self):
        samples, message = np.array(self.monitor.imu_samples), self.monitor.imu
        gyro, accelerometer = samples[:, 1:4], samples[:, 4:7]
        mean, turning = accelerometer.mean(axis=0), np.abs(gyro.mean(axis=0)).max()
        q = message.orientation
        passed = (message.header.frame_id == 'imu_link' and np.allclose(mean, [0, 0, GRAVITY], atol=0.1)
                  and turning < 0.01 and gyro.std() > 0 and accelerometer.std(axis=0).max() < 0.2
                  and abs(math.sqrt(q.x ** 2 + q.y ** 2 + q.z ** 2 + q.w ** 2) - 1) < 1e-3)
        self.report(bool(passed), 'IMU at rest', f'acceleration ({mean[0]:.2f}, {mean[1]:.2f}, {mean[2]:.2f}) m/s^2, '
                    f'turning {turning:.4f} rad/s, orientation available')

    def check_time(self):
        lag = np.array(self.lag)
        allowed = max(0.2, 2 / self.monitor.camera['frame_rate'])     # images come about one frame late
        self.report(bool(lag.min() > -0.05 and np.median(lag) < allowed), 'Timestamps',
                    f'images are stamped with simulation time, and arrive {1000 * np.median(lag):.0f} ms later')

    def run(self):
        if not self.collect():
            return
        self.check_images()
        self.report(*self.named('Camera rate', self.monitor.judge_rate()))
        self.report(*self.named('Left and right in step', self.monitor.judge_sync()))
        self.check_calibration()
        self.check_frames()
        self.check_stereo_depth()
        self.report(*self.named('IMU rate', self.monitor.judge_imu_rate()))
        self.check_imu()
        self.check_time()

    @staticmethod
    def named(name, judgement):
        return judgement[0], name, judgement[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--stereo-config', help='the file passed to the launch file as stereo_config, if any')
    options = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    rclpy.init()
    checker = Checker(options.stereo_config)
    try:
        checker.run()
        print('\nMilestone 3 checks passed.' if not checker.failures else f'\n{checker.failures} check(s) failed.')
    except KeyboardInterrupt:
        checker.failures += 1
    failed = checker.failures > 0
    checker.destroy_node()
    rclpy.try_shutdown()
    sys.exit(1 if failed else 0)


if __name__ == '__main__':
    main()
