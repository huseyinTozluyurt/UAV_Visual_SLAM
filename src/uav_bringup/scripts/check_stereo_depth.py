#!/usr/bin/env python3
"""Fly through every area of the laboratory and compare stereo depth with the true depth.

  ros2 launch uav_bringup simulation.launch.py depth:=true true_depth:=true     # terminal 1
  ros2 run uav_bringup check_stereo_depth.py                                    # terminal 2

Start with the UAV on the landing pad. The flight takes about 3 minutes of
simulated time. Ctrl+C lands the UAV.
"""
import argparse
import math
import sys

from fly_route import DEFAULT_ROUTE, FlightError, RoutePilot
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
import rclpy.utilities
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_monitor import seconds
import yaml

SAMPLE_PERIOD = 0.5       # simulated seconds between two comparisons
NEAREST, FARTHEST = 0.65, 10.0      # m, the range of config/stereo_depth.yaml
MIN_COVERAGE = 0.70       # share of the image with a depth value
MAX_ERROR = 0.03          # median error relative to the true distance
MAX_WRONG = 0.08          # share of depth values that are off by more than 10 %
MIN_SHARE = 0.33          # share of the camera images for which depth is computed
BANDS = ((0.65, 2), (2, 4), (4, 7), (7, 10))       # m, for the overview by distance


def to_depth_array(image):
    return np.frombuffer(image.data, np.float32).reshape(image.height, image.step // 4)[:, :image.width]


class DepthInspector(RoutePilot):
    """A route pilot that also compares depth images."""

    def __init__(self):
        super().__init__('check_stereo_depth')
        self.failures = 0
        self.recent = {'depth': {}, 'true_depth': {}}       # the last few images by timestamp
        self.counts = {'depth': 0, 'camera': 0}
        self.areas = {}           # area: list of (coverage, median error, share of wrong values)
        self.bands = [[] for _ in BANDS]                    # median errors in metres
        self.last_sample = -math.inf
        self.info = self.cloud = None
        self.depth_header = None
        for name in self.recent:
            self.create_subscription(
                Image, f'/uav/stereo/{name}', lambda message, name=name: self.on_depth(name, message),
                qos_profile_sensor_data)
        self.create_subscription(
            CameraInfo, '/uav/stereo/left/camera_info', self.on_info, qos_profile_sensor_data)

    def on_info(self, message):
        self.info = message
        self.counts['camera'] += 1

    def on_cloud(self, message):
        self.cloud = message

    def on_depth(self, name, message):
        time = seconds(message.header.stamp)
        if name == 'depth':
            self.counts['depth'] += 1
            self.depth_header = message.header
        images = self.recent[name]
        images[time] = message
        while len(images) > 15:
            del images[min(images)]
        if time - self.last_sample >= SAMPLE_PERIOD and all(time in i for i in self.recent.values()):
            self.last_sample = time
            if self.area is not None:
                self.compare(*(to_depth_array(self.recent[n][time]) for n in ('depth', 'true_depth')))

    def compare(self, measured, true):
        within = (true > NEAREST) & (true < FARTHEST)
        valid = within & np.isfinite(measured)
        if within.sum() < 0.2 * true.size or not valid.any():
            return                # too close to a wall to say anything
        error = np.abs(measured[valid] - true[valid])
        relative = error / true[valid]
        self.areas.setdefault(self.area, []).append(
            (valid.sum() / within.sum(), np.median(relative), np.mean(relative > 0.1)))
        for (low, high), errors in zip(BANDS, self.bands):
            inside = (true[valid] >= low) & (true[valid] < high)
            if inside.sum() > 1000:
                errors.append(np.median(error[inside]))

    def report(self, passed, name, detail):
        print(f"[{'PASS' if passed else 'FAIL'}] {name}: {detail}", flush=True)
        self.failures += not passed

    def check_cloud(self):
        """The cloud must show the same distances as the depth image, in the same frame."""
        # Clouds are large, so receive them only for this check.
        subscription = self.create_subscription(
            PointCloud2, '/uav/stereo/points', self.on_cloud, qos_profile_sensor_data)
        self.spin_until(lambda: self.cloud and seconds(self.cloud.header.stamp) in self.recent['depth'], 10)
        self.destroy_subscription(subscription)
        time = seconds(self.cloud.header.stamp) if self.cloud else None
        if time not in self.recent['depth']:
            self.report(False, 'Point cloud', 'nothing on /uav/stereo/points')
            return
        cloud, depth = self.cloud, to_depth_array(self.recent['depth'][time])
        offsets = {field.name: field.offset for field in cloud.fields}
        layout = np.dtype({'names': ['x', 'y', 'z', 'rgb'], 'formats': ['<f4', '<f4', '<f4', '<u4'],
                           'offsets': [offsets[n] for n in ('x', 'y', 'z', 'rgb')], 'itemsize': cloud.point_step})
        points = np.frombuffer(cloud.data, layout).reshape(cloud.height, cloud.width)
        near = np.isfinite(depth)
        rows, columns = np.nonzero(near)
        k, p = self.info.k, points[near]
        # Every point must lie on the ray of its pixel, at the depth of the depth image.
        error = max(np.abs(p['z'] - depth[near]).max(),
                    np.abs(p['x'] - (columns - k[2]) * depth[near] / k[0]).max(),
                    np.abs(p['y'] - (rows - k[5]) * depth[near] / k[4]).max())
        self.report(bool(error < 0.01 and len(np.unique(p['rgb'])) > 50
                         and cloud.header.frame_id == 'left_camera_optical_frame'),
                    'Point cloud', f'{near.sum()} coloured points up to {FARTHEST:.0f} m away in '
                    f'{cloud.header.frame_id}, all consistent with the depth image')

    def inspect(self, route):
        self.wait_for_simulation()
        self.spin_until(lambda: all(self.recent.values()) and self.info is not None, 15)
        for name, option in (('depth', 'depth:=true'), ('true_depth', 'true_depth:=true')):
            if not self.recent[name]:
                raise FlightError(f'nothing on /uav/stereo/{name}; start the simulation with {option}')
        self.report(self.depth_header.frame_id == 'left_camera_optical_frame', 'Depth images',
                    f'arrive in {self.depth_header.frame_id}')
        self.take_off()
        self.check_cloud()
        self.counts = dict.fromkeys(self.counts, 0)
        start = self.now()
        self.fly(route)
        share = self.counts['depth'] / max(self.counts['camera'], 1)
        self.report(share >= MIN_SHARE, 'Depth rate', f"{self.counts['depth'] / (self.now() - start):.1f} "
                    f'per simulated second, for {100 * share:.0f} % of the camera images')
        for area in dict.fromkeys(waypoint['area'] for waypoint in route['waypoints']):
            values = np.array(self.areas.get(area, []))
            if not len(values):
                self.report(False, f'Depth in the {area}', 'nothing to compare')
                continue
            coverage, error, wrong = np.median(values, axis=0)
            self.report(bool(coverage > MIN_COVERAGE and error < MAX_ERROR and wrong < MAX_WRONG),
                        f'Depth in the {area}', f'{100 * coverage:.0f} % of the image has depth, typical error '
                        f'{100 * error:.1f} %, clearly wrong {100 * wrong:.1f} % ({len(values)} images)')
        print('       (typical error by distance: ' + ', '.join(
            f'{low:g} to {high:g} m: {100 * np.median(errors):.1f} cm'
            for (low, high), errors in zip(BANDS, self.bands) if errors) + ')')
        self.land()


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--route', default=DEFAULT_ROUTE)
    options = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    with open(options.route) as file:
        route = yaml.safe_load(file)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    inspector = DepthInspector()
    try:
        inspector.inspect(route)
        print('\nStereo depth checks passed.' if not inspector.failures
              else f'\n{inspector.failures} check(s) failed.')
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
