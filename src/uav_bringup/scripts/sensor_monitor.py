"""Receive the UAV's sensor streams and judge them; shared by the checks of milestones 3 and 4."""
import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import numpy as np
from rclpy.qos import QoSProfile
from sensor_msgs.msg import CameraInfo, Image, Imu
import yaml

SIDES = ('left', 'right')


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def load_config(package, name, path=None):
    file = Path(path) if path else Path(get_package_share_directory(package)) / 'config' / name
    return yaml.safe_load(file.read_text())


def to_array(image):
    """Convert an rgb8 image message to an array of shape (height, width, 3)."""
    return np.frombuffer(image.data, np.uint8).reshape(image.height, image.step)[
        :, :3 * image.width].reshape(image.height, image.width, 3)


class SensorMonitor:
    """Subscribes on behalf of a node. Only the latest images are kept, not all of them."""

    def __init__(self, node, stereo_config=None):
        self.camera = load_config('stereo_camera', 'stereo_camera.yaml', stereo_config)
        self.imu_config = load_config('uav_description', 'imu.yaml')
        self.images = {}              # side: latest Image
        self.infos = {}               # side: latest CameraInfo
        self.on_image = None          # optional function(side, Image)
        self.reset()
        # The queues are long enough to survive a short stall of this script.
        for side in SIDES:
            node.create_subscription(
                Image, f'/uav/stereo/{side}/image_raw',
                lambda message, side=side: self.image_callback(side, message), QoSProfile(depth=10))
            node.create_subscription(
                CameraInfo, f'/uav/stereo/{side}/camera_info',
                lambda message, side=side: self.info_callback(side, message), QoSProfile(depth=30))
        node.create_subscription(Imu, '/uav/imu/data', self.imu_callback, QoSProfile(depth=500))

    def reset(self):
        self.image_times = {side: [] for side in SIDES}
        self.info_times = {side: [] for side in SIDES}
        self.imu_samples = []         # time, gyroscope xyz, accelerometer xyz

    def image_callback(self, side, message):
        self.images[side] = message
        self.image_times[side].append(seconds(message.header.stamp))
        if self.on_image:
            self.on_image(side, message)

    def info_callback(self, side, message):
        self.infos[side] = message
        self.info_times[side].append(seconds(message.header.stamp))

    def imu_callback(self, message):
        w, a = message.angular_velocity, message.linear_acceleration
        self.imu = message
        self.imu_samples.append((seconds(message.header.stamp), w.x, w.y, w.z, a.x, a.y, a.z))

    def missing(self):
        """Names of streams on which nothing has arrived yet."""
        names = [f'/uav/stereo/{side}/image_raw' for side in SIDES if not self.image_times[side]]
        names += [f'/uav/stereo/{side}/camera_info' for side in SIDES if not self.info_times[side]]
        return names + ([] if self.imu_samples else ['/uav/imu/data'])

    # Each judgement returns (passed, text).

    def judge_rate(self):
        """Compare rates in simulated time, and look for lost images."""
        period, passed, parts = 1.0 / self.camera['frame_rate'], True, []
        for side in SIDES:
            steps = np.diff(self.image_times[side])
            if len(steps) < 10:
                return False, f'only {len(steps) + 1} {side} images'
            lost = int(np.sum(np.round(steps / period) - 1))
            passed &= bool(steps.min() > 0) and lost <= 0.02 * len(steps)
            passed &= abs(np.median(steps) - period) < 0.005
            parts.append(f'{side} {(len(steps) + lost) / (steps.sum()):.1f} Hz, {lost} of {len(steps) + 1} lost')
        return passed, '; '.join(parts)

    def judge_sync(self):
        left, right = (set(self.image_times[side]) for side in SIDES)
        # Ignore images from before or after the other side was being received.
        start, end = max(min(left), min(right)), min(max(left), max(right))
        left, right = ({t for t in times if start <= t <= end} for times in (left, right))
        pairs, total = len(left & right), max(len(left | right), 1)
        return pairs >= 0.96 * total, f'{pairs} of {total} images have a partner with the identical timestamp'

    def judge_imu_rate(self):
        steps = np.diff([sample[0] for sample in self.imu_samples])
        if len(steps) < 10:
            return False, 'almost no samples'
        period = 1.0 / self.imu_config['rate']
        lost = int(np.sum(np.round(steps / period) - 1))
        return (bool(steps.min() > 0) and abs(np.median(steps) - period) < 0.1 * period and lost <= 0.02 * len(steps),
                f'{(len(steps) + lost) / steps.sum():.0f} Hz, {lost} of {len(steps) + 1} samples lost')

    def expected_intrinsics(self):
        c = self.camera
        focal = c['image_width'] / 2 / math.tan(c['horizontal_fov'] / 2)
        return focal, c['image_width'] / 2, c['image_height'] / 2
