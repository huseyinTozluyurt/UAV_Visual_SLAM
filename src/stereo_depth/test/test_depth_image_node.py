"""Feed made-up disparity images to the depth image node and check what comes out."""
import os
import signal
import subprocess
import time

import numpy as np
import pytest
import rclpy
from rclpy.qos import QoSProfile
from sensor_msgs.msg import Image
from stereo_msgs.msg import DisparityImage

FOCAL, BASELINE, MAX_DEPTH = 320.0, 0.12, 10.0


@pytest.fixture(scope='module')
def link():
    """Start the node, and yield a function that sends a disparity image and returns the depth image."""
    process = subprocess.Popen([
        'ros2', 'component', 'standalone', 'stereo_depth', 'stereo_depth::DepthImageNode',
        '-r', '/disparity:=/test/disparity', '-r', '/depth:=/test/depth', '-p', f'max_depth:={MAX_DEPTH}'],
        start_new_session=True)
    rclpy.init()
    node, received = rclpy.create_node('test_depth_image_node'), []
    publisher = node.create_publisher(DisparityImage, '/test/disparity', QoSProfile(depth=5))
    node.create_subscription(Image, '/test/depth', received.append, QoSProfile(depth=5))
    end = time.monotonic() + 20
    while not publisher.get_subscription_count() and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    assert publisher.get_subscription_count(), 'the node did not start'

    def send(message, timeout=5.0):
        received.clear()
        publisher.publish(message)
        end = time.monotonic() + timeout
        while not received and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        return received[0] if received else None
    yield send
    node.destroy_node()
    rclpy.shutdown()
    os.killpg(process.pid, signal.SIGTERM)    # the node runs in a child process
    process.wait(10)


def disparity(values, padding=0):
    values = np.atleast_2d(np.array(values, np.float32))
    message = DisparityImage(f=FOCAL, t=BASELINE, min_disparity=0.0, max_disparity=63.0)
    message.image.height, message.image.width = values.shape
    message.image.encoding = '32FC1'
    message.image.step = 4 * (values.shape[1] + padding)
    message.image.data = np.pad(values, ((0, 0), (0, padding)), constant_values=99).tobytes()
    message.header.frame_id = 'left_camera_optical_frame'
    message.header.stamp.sec, message.header.stamp.nanosec = 12, 345
    return message


def depths(image):
    return np.frombuffer(image.data, np.float32).reshape(image.height, image.width)


def test_depth_is_focal_length_times_baseline_over_disparity(link):
    assert depths(link(disparity([[38.4, 19.2, 7.68]]))) == pytest.approx(np.array([[1.0, 2.0, 5.0]]))


def test_missing_matches_become_nan(link):
    assert np.isnan(depths(link(disparity([[-1.0, float('nan')]])))).all()


def test_far_points_become_infinite(link):
    assert np.isposinf(depths(link(disparity([[0.0, 1.0, 3.8]])))).all()


def test_header_and_format_are_kept(link):
    image = link(disparity(np.full((3, 4), 10.0)))
    assert (image.header.frame_id, image.header.stamp.sec, image.header.stamp.nanosec) == (
        'left_camera_optical_frame', 12, 345)
    assert (image.encoding, image.height, image.width, image.step) == ('32FC1', 3, 4, 16)


def test_padded_rows_are_read_correctly(link):
    assert depths(link(disparity([[38.4, 19.2], [12.8, 9.6]], padding=3))) == pytest.approx(
        np.array([[1.0, 2.0], [3.0, 4.0]]))


def test_broken_images_are_rejected_and_the_node_survives(link):
    wrong_type, cut_off = disparity([[10.0]]), disparity([[10.0, 10.0]])
    wrong_type.image.encoding = 'mono8'
    cut_off.image.data = cut_off.image.data[:4]
    assert link(wrong_type, 0.5) is None and link(cut_off, 0.5) is None
    assert link(disparity([[38.4]])) is not None
