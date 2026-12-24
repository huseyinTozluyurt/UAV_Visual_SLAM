#!/usr/bin/env python3
"""Fly the laboratory tour with SLAM running and compare its result with the true flight.

  ros2 launch uav_bringup simulation.launch.py          # terminal 1
  ros2 launch uav_slam orb_slam3.launch.py              # terminal 2
  ros2 run uav_slam check_slam.py                       # terminal 3

Start with the UAV on the landing pad and an empty map (a freshly started SLAM
node). The flight takes about 3 minutes of simulated time. Ctrl+C lands the UAV.

  --align           for SLAM started with publish_odom:=true: its map begins at the
                    first pose of the UAV, not at the landing pad
  --no-flight       do not fly; compare until Ctrl+C, for example during your own
                    flight or while a recording plays
  --output FOLDER   also save both trajectories, in the TUM format that tools
                    such as evo read
"""
import argparse
import math
from pathlib import Path
import sys

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as PathMessage
import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
import rclpy.utilities
from std_msgs.msg import String
import yaml

sys.path.append(str(Path(get_package_prefix('uav_bringup')) / 'lib' / 'uav_bringup'))
from fly_route import DEFAULT_ROUTE, FlightError, RoutePilot  # noqa: E402

MAX_ERROR = 0.50          # m, live pose at any moment, also before a loop closure corrects it
MAX_RMS_ERROR = 0.25      # m, live pose over the whole flight
MAX_MAP_ERROR = 0.15      # m, RMS over the keyframes of the finished map
MAX_FINAL_ERROR = 0.10    # m, after returning to the start
MIN_TRACKED = 0.98        # share of the flight time with a pose
MAX_GAP = 0.5             # s without a pose that counts as lost


def to_row(stamp, pose):
    p, q = pose.position, pose.orientation
    return stamp.sec + stamp.nanosec * 1e-9, p.x, p.y, p.z, q.x, q.y, q.z, q.w


def matrices(rows):
    """Poses (time, x, y, z, qx, qy, qz, qw) as 4 x 4 matrices."""
    x, y, z, w = np.asarray(rows)[:, 4:8].T
    result = np.tile(np.eye(4), (len(rows), 1, 1))
    result[:, 0, :3] = np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], axis=1)
    result[:, 1, :3] = np.stack([2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], axis=1)
    result[:, 2, :3] = np.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], axis=1)
    result[:, :3, 3] = np.asarray(rows)[:, 1:4]
    return result


def rotation_angle(a, b):
    """Angle in degrees between two rotation matrices, for each pair."""
    trace = np.einsum('nij,nij->n', a[:, :3, :3], b[:, :3, :3])
    return np.degrees(np.arccos(np.clip((trace - 1) / 2, -1, 1)))


class SlamCheck(RoutePilot):
    """A route pilot that also records the estimated and the true trajectory."""

    def __init__(self):
        super().__init__('check_slam')
        self.failures = 0
        self.estimate, self.truth, self.keyframes = [], [], []
        self.status = None
        self.lost = 0
        self.create_subscription(PoseStamped, '/uav/slam/pose', self.on_pose, 50)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PathMessage, '/uav/slam/path', self.on_path, latched)
        self.create_subscription(String, '/uav/slam/status', self.on_status, latched)

    def on_odometry(self, message):
        super().on_odometry(message)
        self.truth.append(to_row(message.header.stamp, message.pose.pose))

    def on_pose(self, message):
        self.estimate.append(to_row(message.header.stamp, message.pose))

    def on_path(self, message):
        self.keyframes = [to_row(pose.header.stamp, pose.pose) for pose in message.poses]

    def on_status(self, message):
        self.lost += message.data == 'lost'
        self.status = message.data

    def report(self, passed, name, detail):
        print(f"[{'PASS' if passed else 'FAIL'}] {name}: {detail}", flush=True)
        self.failures += not passed

    def wait_for_slam(self):
        # The vocabulary takes some seconds to load, more on a busy computer.
        if not self.spin_until(lambda: self.status == 'tracking' and self.estimate, 60):
            raise FlightError(f'SLAM is not tracking (status: {self.status}); is orb_slam3.launch.py running?')

    def errors(self, rows, align):
        """Position and rotation errors of the rows, at those moments the truth covers."""
        rows, truth = np.array(rows), np.array(self.truth)
        truth = truth[np.unique(truth[:, 0], return_index=True)[1]]
        rows = rows[(rows[:, 0] >= truth[0, 0]) & (rows[:, 0] <= truth[-1, 0])]
        true_rows = truth[np.minimum(np.searchsorted(truth[:, 0], rows[:, 0]), len(truth) - 1)]
        for i in (1, 2, 3):
            true_rows[:, i] = np.interp(rows[:, 0], truth[:, 0], truth[:, i])
        estimated, true = matrices(rows), matrices(true_rows)
        if align:
            estimated = true[0] @ np.linalg.inv(estimated[0]) @ estimated
        return (rows[:, 0], np.linalg.norm(estimated[:, :3, 3] - true[:, :3, 3], axis=1),
                rotation_angle(estimated, true))

    def judge(self, returned, align):
        if len(self.estimate) < 2 or len(self.truth) < 2:
            raise FlightError('no poses to compare')
        times, position, rotation = self.errors(self.estimate, align)
        truth = np.array(self.truth)
        distance = np.sum(np.linalg.norm(np.diff(truth[::25, 1:4], axis=0), axis=1))
        gaps = np.diff(times)
        tracked = 1 - gaps[gaps > MAX_GAP].sum() / (times[-1] - times[0])
        self.report(bool(tracked >= MIN_TRACKED), 'Tracking',
                    f'{100 * tracked:.1f} % of the time, {len(times)} poses, lost {self.lost} times')
        rms = math.sqrt(np.mean(position ** 2))
        self.report(rms < MAX_RMS_ERROR, 'Live position',
                    f'{100 * rms:.1f} cm RMS error over {distance:.0f} m of flight')
        self.report(bool(position.max() < MAX_ERROR), 'Largest error', f'{100 * position.max():.1f} cm')
        print(f'       Rotation: {math.sqrt(np.mean(rotation ** 2)):.2f} deg RMS error')
        if returned:
            self.report(bool(np.median(position[-15:]) < MAX_FINAL_ERROR), 'Error at the end',
                        f'{100 * np.median(position[-15:]):.1f} cm, back at the start')
        corrected = self.errors(self.keyframes, align)[1] if self.keyframes else []
        if len(corrected):
            rms = math.sqrt(np.mean(corrected ** 2))
            self.report(rms < MAX_MAP_ERROR, 'Final map',
                        f'{100 * rms:.1f} cm RMS error over {len(corrected)} keyframes')

    def save(self, folder):
        folder.mkdir(parents=True, exist_ok=True)
        for name, rows in (('slam_live', self.estimate), ('slam_keyframes', self.keyframes),
                           ('ground_truth', self.truth)):
            np.savetxt(folder / f'{name}.tum', np.array(rows).reshape(-1, 8), fmt='%.6f')
        print(f'Trajectories saved in {folder}')


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--route', default=DEFAULT_ROUTE)
    parser.add_argument('--align', action='store_true')
    parser.add_argument('--no-flight', action='store_true')
    parser.add_argument('--output', type=Path)
    options = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    route = yaml.safe_load(Path(options.route).read_text())
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    check = SlamCheck()
    try:
        if options.no_flight:
            print('Comparing until Ctrl+C.')
            try:
                while True:        # with a timeout, because Ctrl+C cannot interrupt the waiting
                    rclpy.spin_once(check, timeout_sec=0.2)
            except KeyboardInterrupt:
                print()
        else:
            check.wait_for_simulation()
            check.wait_for_slam()
            check.take_off()
            check.fly(route)
            check.land()
            check.spin_until(lambda: False, 1.5)       # receive the last keyframes
        check.judge(returned=not options.no_flight, align=options.align)
        if options.output:
            check.save(options.output.expanduser())
        print('\nSLAM checks passed.' if not check.failures else f'\n{check.failures} check(s) failed.')
    except (FlightError, KeyboardInterrupt) as error:
        check.failures += 1
        print(f'\nStopped: {error}' if str(error) else '\nStopped.')
        check.land_if_flying()
    failed = check.failures > 0
    check.destroy_node()
    rclpy.try_shutdown()
    sys.exit(1 if failed else 0)


if __name__ == '__main__':
    main()
