#!/usr/bin/env python3
"""Send wrong, extreme and interrupted commands, and check that the UAV stays safe.

  ros2 launch uav_bringup simulation.launch.py          # terminal 1
  ros2 run uav_bringup check_robustness.py              # terminal 2

Start with the UAV on the landing pad. It stays within 1.5 m of it. The check takes
about 2 minutes of simulated time and also pauses the simulation once.
Ctrl+C lands the UAV.
"""
import math
import random
import subprocess
import sys

from fly_route import FlightError, RoutePilot, wrap
from geometry_msgs.msg import PoseStamped, Twist
import rclpy
from rclpy.signals import SignalHandlerOptions
from std_srvs.srv import Trigger

LOWEST, HIGHEST = 0.4, 2.2          # m, from uav_control/config/flight_commander.yaml
MARGIN = 0.1                        # m, for the control error of PX4


class Tester(RoutePilot):
    def __init__(self):
        super().__init__('check_robustness')
        self.failures = 0
        self.track = []
        self.triggers['hold'] = self.create_client(Trigger, '/uav/hold')
        self.velocity_pub = self.create_publisher(Twist, '/uav/cmd_vel', 10)

    def on_odometry(self, message):
        super().on_odometry(message)
        self.track.append(self.pose)

    def report(self, passed, name, detail):
        print(f"[{'PASS' if passed else 'FAIL'}] {name}: {detail}", flush=True)
        self.failures += not passed

    def send(self, x, y, z, yaw=0.0, frame='odom'):
        message = PoseStamped()
        message.header.frame_id = frame
        message.pose.position.x, message.pose.position.y, message.pose.position.z = map(float, (x, y, z))
        message.pose.orientation.z, message.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.pose_pub.publish(message)

    def wait(self, seconds):
        self.spin_until(lambda: False, seconds)

    def moved(self, seconds):
        """Return how far the UAV gets from here within some time."""
        start = self.pose[:3]
        self.track.clear()
        self.wait(seconds)
        return max(math.dist(start, p[:3]) for p in self.track)

    def settle(self):
        self.spin_until(lambda: self.state != 'hovering', 1)
        return self.spin_until(lambda: self.state == 'hovering', 40)

    def expect_ignored(self, name, send):
        send()
        distance = self.moved(2)
        self.report(distance < 0.1 and self.state in ('idle', 'hovering'), name,
                    f'ignored, moved {distance:.2f} m')

    def on_ground(self):
        answer = self.call('land')
        self.report(not answer.success, 'Land while on the ground', f"refused: '{answer.message}'")
        self.expect_ignored('Position command on the ground', lambda: self.send(1, 0, 1))

    def wrong_commands(self):
        self.take_off()
        answer = self.call('takeoff')
        self.report(not answer.success, 'Takeoff while flying', f"refused: '{answer.message}'")
        self.expect_ignored('Position in an unknown frame', lambda: self.send(1, 0, 1, frame='map'))
        self.expect_ignored('Position that is not a number', lambda: self.send(math.nan, 0, 1))
        self.expect_ignored('Infinite height', lambda: self.send(0, 0, math.inf))

    def extreme_commands(self):
        for name, height, expected in (('Height 50 m', 50, HIGHEST), ('Height -5 m', -5, LOWEST)):
            self.track.clear()
            self.send(0, 0, height)
            self.settle()
            heights = [p[2] for p in self.track]
            self.report(abs(self.pose[2] - expected) < MARGIN and LOWEST - MARGIN < min(heights)
                        and max(heights) < HIGHEST + MARGIN, name, f'limited to {self.pose[2]:.2f} m')
        command = Twist()
        command.linear.z = 5.0
        self.track.clear()
        end = self.now() + 7
        while self.now() < end:
            self.velocity_pub.publish(command)
            self.spin_until(lambda: False, 0.05)
        self.settle()
        highest = max(p[2] for p in self.track)
        self.report(HIGHEST - MARGIN < highest < HIGHEST + MARGIN, 'Climbing at full speed against the limit',
                    f'highest point {highest:.2f} m')

    def changing_commands(self):
        self.send(1.2, 0, 1.2)
        self.wait(2)
        self.track.clear()
        self.send(-1.2, 0, 1.2)
        self.settle()
        farthest = min(p[0] for p in self.track)
        self.report(farthest > -1.35 and abs(self.pose[0] + 1.2) < MARGIN, 'New target in the opposite direction',
                    f'arrived, {abs(farthest) - 1.2:.2f} m too far at most')
        self.send(1.2, 0, 1.2)
        self.wait(2)
        answer = self.call('hold')
        distance = self.moved(3)
        self.report(answer.success and self.state == 'hovering' and distance < 0.9, 'Hold at full speed',
                    f'stopped within {distance:.2f} m')
        generator = random.Random(1)
        self.track.clear()
        end = self.now() + 12
        while self.now() < end:           # 20 random targets per second
            self.send(*(generator.uniform(-0.8, 0.8) for _ in range(2)), generator.uniform(0.8, 1.6),
                      generator.uniform(-3, 3))
            self.spin_until(lambda: False, 0.05)
        self.send(0, 0, 1.2)
        self.settle()
        farthest = max(max(abs(p[0]), abs(p[1])) for p in self.track)
        self.report(farthest < 1.3 and abs(self.pose[2] - 1.2) < MARGIN, 'Flood of random targets',
                    f'stayed within {farthest:.2f} m and recovered')

    def pause(self):
        """Stop simulated time for a while in the middle of a movement."""
        def set_pause(value):
            subprocess.run(['gz', 'service', '-s', '/world/indoor_lab/control', '--reqtype', 'gz.msgs.WorldControl',
                            '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', f'pause: {value}'],
                           stdout=subprocess.DEVNULL, check=True)
        self.send(1.0, 0, 1.2)
        self.wait(1)
        self.track.clear()
        set_pause('true')
        for _ in range(60):
            rclpy.spin_once(self, timeout_sec=0.05)
        set_pause('false')
        self.settle()
        error = math.dist(self.pose[:3], (1.0, 0, 1.2))
        lowest = min(p[2] for p in self.track)
        self.report(error < MARGIN and lowest > 1.0, 'Simulation paused for 3 s during a movement',
                    f'arrived with {error:.2f} m error, lowest point {lowest:.2f} m')

    def landings(self):
        self.send(-0.5, 0, 1.2)
        self.wait(1.5)
        self.land()
        self.wait(1)
        self.report(self.pose[2] < 0.3, 'Land while moving', f'on the ground at height {self.pose[2]:.2f} m')
        self.call('takeoff')
        self.spin_until(lambda: self.pose[2] > 0.6, 20)
        self.land()
        self.wait(1)
        self.report(self.pose[2] < 0.3, 'Land during the climb', f'on the ground at height {self.pose[2]:.2f} m')
        self.take_off()
        self.send(0, 0, 1.0)
        self.settle()
        self.report(self.state == 'hovering' and abs(wrap(self.pose[3])) < 0.1, 'Take off again after landing',
                    'flies normally')
        self.land()

    def run(self):
        self.wait_for_simulation()
        for test in (self.on_ground, self.wrong_commands, self.extreme_commands, self.changing_commands,
                     self.pause, self.landings):
            test()


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    tester = Tester()
    try:
        tester.run()
        print('\nRobustness checks passed.' if not tester.failures else f'\n{tester.failures} check(s) failed.')
    except (FlightError, KeyboardInterrupt) as error:
        tester.failures += 1
        print(f'\nStopped: {error}' if str(error) else '\nStopped.')
        tester.land_if_flying()
    failed = tester.failures > 0
    tester.destroy_node()
    rclpy.try_shutdown()
    sys.exit(1 if failed else 0)


if __name__ == '__main__':
    main()
