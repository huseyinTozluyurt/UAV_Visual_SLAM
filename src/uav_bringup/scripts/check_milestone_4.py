#!/usr/bin/env python3
"""Fly through every area of the laboratory and check all sensor data on the way.

  ros2 launch uav_bringup simulation.launch.py          # terminal 1
  ros2 run uav_bringup check_milestone_4.py             # terminal 2

Start with the UAV on the landing pad. The flight takes about 3 minutes of
simulated time. Ctrl+C lands the UAV.
"""
import argparse
import math
import sys

from fly_route import DEFAULT_ROUTE, FlightError, RoutePilot, wrap
import numpy as np
import rclpy
from rclpy.signals import SignalHandlerOptions
import rclpy.utilities
from sensor_monitor import SensorMonitor, to_array
from tf2_ros import Buffer, TransformException, TransformListener
import yaml

GRAVITY = 9.8             # m/s^2
MAX_DEVIATION = 0.3       # m from the straight line between two waypoints
MAX_JOLT = 6.0            # m/s^2; normal flight stays below 3, touching an object exceeds this
MIN_CONTRAST = 8          # standard deviation of the grey values, 0 to 255
MIN_DETAIL = 1.0          # mean brightness step between neighbouring pixels at 160 pixels width


class Inspector(RoutePilot):
    """A route pilot that also watches the sensors."""

    def __init__(self, stereo_config):
        super().__init__('check_milestone_4')
        self.failures = 0
        self.areas = {}               # area: list of (brightness, contrast, detail)
        self.deviation = 0.0
        self.turned = 0.0             # true yaw, summed over the flight
        self.last_yaw = None
        self.tf_errors = []
        self.monitor = SensorMonitor(self, stereo_config)
        self.monitor.on_image = self.on_image
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)

    def on_odometry(self, message):
        super().on_odometry(message)
        yaw = self.pose[3]
        if self.last_yaw is not None:
            self.turned += wrap(yaw - self.last_yaw)
        self.last_yaw = yaw
        if self.leg:
            start, end, here = (np.array(p) for p in (*self.leg, self.pose[:3]))
            along = np.clip(np.dot(here - start, end - start) / np.dot(end - start, end - start), 0, 1)
            self.deviation = max(self.deviation, np.linalg.norm(here - start - along * (end - start)))

    def on_image(self, side, message):
        # Judging every tenth left image is enough, and leaves time to receive the others.
        if side != 'left' or self.area is None or len(self.monitor.image_times['left']) % 10:
            return
        grey = to_array(message).astype(np.float32).mean(axis=2)
        # Average blocks of pixels, so that the result does not depend on resolution or noise.
        n = max(message.width // 160, 1)
        rows, columns = grey.shape[0] // n, grey.shape[1] // n
        grey = grey[:rows * n, :columns * n].reshape(rows, n, columns, n).mean(axis=(1, 3))
        self.areas.setdefault(self.area, []).append(
            (grey.mean(), grey.std(), np.abs(np.diff(grey, axis=1)).mean()))
        self.check_transform()

    def check_transform(self):
        """The chain from odom to the camera must exist and agree with the true pose."""
        try:
            t = self.buffer.lookup_transform('odom', 'left_camera_optical_frame', rclpy.time.Time())
        except TransformException:
            self.tf_errors.append(math.inf)
            return
        c, (x, y, z, yaw) = self.monitor.camera, self.pose
        forward, left, up = c['mount_xyz'][0], c['mount_xyz'][1] + c['baseline'] / 2, c['mount_xyz'][2]
        expected = (x + math.cos(yaw) * forward - math.sin(yaw) * left,
                    y + math.sin(yaw) * forward + math.cos(yaw) * left, z + up)
        p = t.transform.translation
        self.tf_errors.append(math.dist((p.x, p.y, p.z), expected))

    def report(self, passed, name, detail):
        print(f"[{'PASS' if passed else 'FAIL'}] {name}: {detail}", flush=True)
        self.failures += not passed

    def check_images(self, route):
        for area in dict.fromkeys(waypoint['area'] for waypoint in route['waypoints']):
            values = np.array(self.areas.get(area, []))
            if not len(values):
                self.report(False, f'Images in the {area}', 'none received')
                continue
            # Single views may be plain, for example close to a wall, so judge the median.
            brightness, contrast, detail = np.median(values, axis=0)
            self.report(bool(15 < brightness < 240 and contrast > MIN_CONTRAST and detail > MIN_DETAIL),
                        f'Images in the {area}',
                        f'brightness {brightness:.0f}, contrast {contrast:.0f}, detail {detail:.1f}')

    def check_imu(self, turned, samples):
        samples = np.array(samples)
        jolt = np.abs(np.linalg.norm(samples[:, 4:7], axis=1) - GRAVITY)
        # Average 5 samples (20 ms) so that sensor noise does not count as a jolt.
        jolt = np.convolve(jolt, np.ones(5) / 5, mode='valid').max()
        self.report(bool(jolt < MAX_JOLT), 'No collisions', f'strongest jolt {jolt:.1f} m/s^2')
        # Tilt is small, so the integral of the vertical gyroscope axis is nearly the yaw.
        measured = np.sum(samples[1:, 3] * np.diff(samples[:, 0]))
        error = math.degrees(abs(measured - turned))
        self.report(error < 5, 'IMU against true motion',
                    f'the gyroscope measured {math.degrees(measured):.0f} deg of turning, '
                    f'the UAV turned {math.degrees(turned):.0f} deg')

    def inspect(self, route):
        self.wait_for_simulation()
        self.spin_until(lambda: not self.monitor.missing(), 10)
        if self.monitor.missing():
            raise FlightError('nothing on ' + ', '.join(self.monitor.missing()) + '; was cameras:=false used?')
        home = self.pose
        self.take_off()
        self.monitor.reset()
        self.turned, start = 0.0, self.now()
        self.fly(route)
        duration, turned, samples = self.now() - start, self.turned, self.monitor.imu_samples
        self.report(self.deviation < MAX_DEVIATION, 'Tour',
                    f"{len(route['waypoints'])} waypoints in {duration:.0f} s, at most {self.deviation:.2f} m off the route")
        self.check_images(route)
        for name, judgement in (('Camera rate', self.monitor.judge_rate()),
                                ('Left and right in step', self.monitor.judge_sync()),
                                ('IMU rate', self.monitor.judge_imu_rate())):
            self.report(judgement[0], name, judgement[1])
        self.check_imu(turned, samples)
        worst = np.percentile(self.tf_errors, 95) if self.tf_errors else math.inf
        self.report(bool(worst < 0.1), 'TF from odom to the camera', f'within {worst:.3f} m of the true position')
        self.land()
        offset = math.dist(home[:2], self.pose[:2])
        self.report(offset < 0.2, 'Landing', f'{offset:.2f} m from the takeoff point')


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--route', default=DEFAULT_ROUTE)
    parser.add_argument('--stereo-config', help='the file passed to the launch file as stereo_config, if any')
    options = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    with open(options.route) as file:
        route = yaml.safe_load(file)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    inspector = Inspector(options.stereo_config)
    try:
        inspector.inspect(route)
        print('\nMilestone 4 checks passed.' if not inspector.failures else f'\n{inspector.failures} check(s) failed.')
    except (FlightError, KeyboardInterrupt) as error:
        inspector.failures += 1
        print(f'\nStopped: {error}' if str(error) else '\nStopped.')
        inspector.land_if_flying()
    failed = inspector.failures > 0
    inspector.destroy_node()
    rclpy.try_shutdown()
    sys.exit(1 if failed else 0)


if __name__ == '__main__':
    main()
