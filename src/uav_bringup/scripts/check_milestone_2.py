#!/usr/bin/env python3
"""Fly a short test and compare every step with Gazebo's ground truth.

  ros2 launch uav_bringup simulation.launch.py          # terminal 1
  ros2 run uav_bringup check_milestone_2.py             # terminal 2

Start with the UAV on the landing pad. The flight takes about 80 seconds and
stays within 1.5 m of the takeoff point. If something fails, or you press Ctrl+C, the
UAV lands.
"""
import math
import sys
import time

from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

TAKEOFF_HEIGHT = 1.2      # m, as in uav_control/config/flight_commander.yaml
TOLERANCE = 0.15          # m
YAW_TOLERANCE = 5.0       # degrees
OVERSHOOT = 0.20          # m past the target


class Failed(Exception):
    """A step failed, so the rest of the flight is cancelled."""


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class Checker(Node):
    def __init__(self):
        super().__init__('check_milestone_2', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.pose = None          # x, y, z, yaw in odom
        self.speed = 0.0
        self.tilt = 0.0
        self.state = None
        self.failures = 0
        self.create_subscription(
            Odometry, '/uav/ground_truth/odom', self.on_odometry, qos_profile_sensor_data)
        self.create_subscription(
            String, '/uav/flight_state', self.on_state,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.pose_pub = self.create_publisher(PoseStamped, '/uav/cmd_pose', 10)
        self.velocity_pub = self.create_publisher(Twist, '/uav/cmd_vel', 10)
        self.triggers = {name: self.create_client(Trigger, f'/uav/{name}') for name in ('takeoff', 'land')}
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)

    def on_odometry(self, message):
        p, q, v = message.pose.pose.position, message.pose.pose.orientation, message.twist.twist.linear
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (p.x, p.y, p.z, yaw)
        self.speed = math.sqrt(v.x ** 2 + v.y ** 2 + v.z ** 2)
        self.tilt = math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (q.x * q.x + q.y * q.y)))))

    def on_state(self, message):
        self.state = message.data

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def spin_until(self, condition, timeout):
        """Spin until the condition holds; the timeout is in simulated seconds."""
        start, wall = self.now(), time.monotonic()
        while self.now() - start < timeout and time.monotonic() - wall < 5 * timeout + 10:
            rclpy.spin_once(self, timeout_sec=0.05)
            if condition():
                return True
        return False

    def report(self, passed, name, detail):
        print(f"[{'PASS' if passed else 'FAIL'}] {name}: {detail}", flush=True)
        if not passed:
            self.failures += 1
            raise Failed

    def call(self, name):
        future = self.triggers[name].call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        return future.result() or Trigger.Response(success=False, message='no answer')

    def go_to(self, x, y, z, yaw):
        """Fly to a pose and return (position error, yaw error in degrees, overshoot)."""
        start, length = self.pose[:3], math.dist(self.pose[:3], (x, y, z))
        overshoot = 0.0

        def until(state):
            def condition():
                nonlocal overshoot
                overshoot = max(overshoot, math.dist(start, self.pose[:3]) - length)
                return self.state == state
            return condition
        message = PoseStamped()
        message.header.frame_id = 'odom'
        message.header.stamp = self.get_clock().now().to_msg()
        message.pose.position.x, message.pose.position.y, message.pose.position.z = x, y, z
        message.pose.orientation.z, message.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.pose_pub.publish(message)
        self.spin_until(lambda: self.state == 'moving', 2)
        if not self.spin_until(until('hovering'), 20):
            return math.inf, math.inf, overshoot
        self.spin_until(until(None), 1.5)
        return (math.dist(self.pose[:3], (x, y, z)), abs(math.degrees(wrap(self.pose[3] - yaw))),
                overshoot)

    def check_link(self):
        self.spin_until(lambda: self.pose is not None and self.state is not None, 20)
        if self.pose is None:
            self.report(False, 'Ground truth', 'nothing on /uav/ground_truth/odom; is the simulation running?')
        if self.state is None or not self.triggers['takeoff'].wait_for_service(timeout_sec=5):
            self.report(False, 'Flight commander', 'not running; was the simulation started with px4:=false?')
        if self.state != 'idle':
            self.report(False, 'Flight commander', f'the UAV is {self.state}; land it first')

        def transform():
            try:
                self.buffer.lookup_transform('odom', 'rotor_0', rclpy.time.Time())
                return True
            except TransformException:
                return False
        self.report(self.spin_until(transform, 10), 'TF', 'odom to base_link to rotor_0')

    def check_takeoff(self):
        end = time.monotonic() + 60
        answer = self.call('takeoff')
        while not answer.success and time.monotonic() < end:   # PX4 may still be starting
            self.spin_until(lambda: False, 1)
            answer = self.call('takeoff')
        if not answer.success:
            self.report(False, 'Takeoff', answer.message)
        self.spin_until(lambda: self.state in ('hovering', 'idle'), 30)
        height = self.pose[2] - self.home[2]
        self.report(self.state == 'hovering' and abs(height - TAKEOFF_HEIGHT) < TOLERANCE, 'Takeoff',
                    f'climbed {height:.2f} m, expected {TAKEOFF_HEIGHT} m')

    def check_hover(self):
        x, y, z = self.pose[:3]
        worst = {'drift': 0.0, 'height': 0.0, 'tilt': 0.0}

        def sample():
            worst['drift'] = max(worst['drift'], math.hypot(self.pose[0] - x, self.pose[1] - y))
            worst['height'] = max(worst['height'], abs(self.pose[2] - z))
            worst['tilt'] = max(worst['tilt'], self.tilt)
            return False
        self.spin_until(sample, 8)
        self.report(worst['drift'] < 0.15 and worst['height'] < 0.10, 'Hover for 8 s',
                    f"drift {worst['drift']:.3f} m, height change {worst['height']:.3f} m, "
                    f"tilt up to {worst['tilt']:.1f} deg")

    def check_moves(self):
        hx, hy, _, yaw = self.home
        z = self.home[2] + TAKEOFF_HEIGHT
        c, s = math.cos(yaw), math.sin(yaw)

        def pose(forward=0.0, left=0.0, up=0.0, turn=0.0):
            return hx + c * forward - s * left, hy + s * forward + c * left, z + up, wrap(yaw + turn)

        for name, target in (
                ('Forward 1.5 m', pose(forward=1.5)), ('Backward 1.5 m', pose()),
                ('Left 1.5 m', pose(left=1.5)), ('Right 1.5 m', pose()),
                ('Up 0.6 m', pose(up=0.6)), ('Down 0.6 m', pose()),
                ('Yaw 90 deg left', pose(turn=math.pi / 2)), ('Yaw back', pose())):
            error, yaw_error, overshoot = self.go_to(*target)
            self.report(error < TOLERANCE and yaw_error < YAW_TOLERANCE and overshoot < OVERSHOOT, name,
                        f'position error {error:.3f} m, heading error {yaw_error:.1f} deg, '
                        f'overshoot {overshoot:.2f} m')

    def check_velocity(self):
        start = self.pose
        command = Twist()
        command.linear.x = 0.4
        end = self.now() + 3.0
        while self.now() < end:
            self.velocity_pub.publish(command)
            rclpy.spin_once(self, timeout_sec=0.05)
        self.spin_until(lambda: self.state == 'hovering', 10)      # commands stopped: it must brake
        self.spin_until(lambda: False, 1.5)
        distance = math.dist(start[:2], self.pose[:2])
        self.report(0.8 < distance < 1.7 and self.speed < 0.1, 'Velocity command, then silence',
                    f'0.4 m/s for 3 s moved it {distance:.2f} m; speed afterwards {self.speed:.2f} m/s')

    def check_landing(self):
        self.go_to(self.home[0], self.home[1], self.home[2] + TAKEOFF_HEIGHT, self.home[3])
        self.call('land')
        self.spin_until(lambda: self.state == 'idle', 30)
        self.spin_until(lambda: False, 1)
        offset = math.dist(self.home[:2], self.pose[:2])
        height = self.pose[2] - self.home[2]
        self.report(self.state == 'idle' and abs(height) < 0.02 and offset < 0.2 and self.tilt < 2, 'Landing',
                    f'on the ground and disarmed, {offset:.2f} m from the takeoff point')

    def fly(self):
        self.check_link()
        self.home = self.pose
        self.check_takeoff()
        self.check_hover()
        self.check_moves()
        self.check_velocity()
        self.check_landing()


def main():
    # Leave Ctrl+C to Python, so that the UAV can still be told to land.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    checker = Checker()
    try:
        checker.fly()
        print('\nMilestone 2 checks passed.')
    except (Failed, KeyboardInterrupt) as error:
        if rclpy.ok() and checker.state not in (None, 'idle'):
            print('Landing.')
            checker.call('land')
        print('\nStopped: a check failed.' if isinstance(error, Failed) else '\nStopped.')
        checker.failures = checker.failures or 1
    failed = checker.failures > 0
    checker.destroy_node()
    rclpy.try_shutdown()
    sys.exit(1 if failed else 0)


if __name__ == '__main__':
    main()
