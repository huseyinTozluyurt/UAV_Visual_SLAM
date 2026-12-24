#!/usr/bin/env python3
"""Check milestone 1 against a running simulation and print PASS or FAIL per item.

  ros2 launch uav_bringup simulation.launch.py px4:=false   # terminal 1
  ros2 run uav_bringup check_milestone_1.py                 # terminal 2

The last check spins the rotors open loop for about a second, so the UAV hops a
few decimetres and drops back onto the pad. Skip it with --no-thrust. It is also
skipped when PX4 is running, because PX4 then owns the motors.

The script starts its own temporary bridge for the UAV's true pose and for motor
commands, because the simulation itself deliberately does not expose either.
"""
import argparse
import math
import os
import re
import signal
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

from actuator_msgs.msg import Actuators
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException, TransformListener

ROOMS = ['room_main_lab', 'room_corridor_north', 'room_corridor_east', 'room_office', 'room_storage']
WORLD = 'indoor_lab'
POSE_TOPIC = f'/world/{WORLD}/dynamic_pose/info'
MOTOR_TOPIC = '/uav/command/motor_speed'
ROTORS = [f'rotor_{i}' for i in range(4)]
EXPECTED_MASS = 2.0       # kg: airframe.yaml, imu.yaml and stereo_camera.yaml together
GRAVITY = 9.8


def gz(*arguments, timeout=20):
    try:
        result = subprocess.run(['gz', *arguments], capture_output=True, text=True, timeout=timeout)
    except (subprocess.TimeoutExpired, FileNotFoundError):
        return ''
    return result.stdout


def tilt_degrees(q):
    """Angle between the UAV's z axis and vertical."""
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (q.x * q.x + q.y * q.y)))))


class Checker(Node):
    def __init__(self):
        super().__init__('check_milestone_1')
        self.sim_time = None
        self.description = None
        self.joints = set()
        self.pose = None
        self.failures = 0
        self.create_subscription(Clock, '/clock', self.on_clock, qos_profile_sensor_data)
        self.create_subscription(
            String, '/robot_description', self.on_description,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(
            JointState, '/uav/joint_states', self.on_joints, qos_profile_sensor_data)
        self.create_subscription(TFMessage, POSE_TOPIC, self.on_poses, qos_profile_sensor_data)
        self.motors = self.create_publisher(Actuators, MOTOR_TOPIC, 10)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)

    def on_clock(self, message):
        self.sim_time = message.clock.sec + message.clock.nanosec * 1e-9

    def on_description(self, message):
        self.description = message.data

    def on_joints(self, message):
        self.joints.update(message.name)

    def on_poses(self, message):
        # The bridge drops the entity names. The UAV is the only movable model in
        # the world, so its pose comes first, followed by the poses of its links.
        self.pose = message.transforms[0].transform

    def position(self):
        t = self.pose.translation
        return [t.x, t.y, t.z]

    def spin_until(self, condition, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if condition():
                return True
        return False

    def wait_sim(self, seconds, timeout=30.0):
        start = self.sim_time
        return self.spin_until(lambda: self.sim_time - start >= seconds, timeout)

    def report(self, passed, name, detail):
        self.failures += not passed
        print(f"[{'PASS' if passed else 'FAIL'}] {name}: {detail}", flush=True)
        return passed

    def has_transform(self, frame):
        try:
            self.buffer.lookup_transform('base_link', frame, rclpy.time.Time())
            return True
        except TransformException:
            return False

    def check_clock(self):
        if not self.spin_until(lambda: self.sim_time is not None, 20):
            return self.report(False, 'Simulation clock',
                               'nothing on /clock; is the simulation running and not paused?')
        sim, wall = self.sim_time, time.monotonic()
        self.spin_until(lambda: False, 3)
        rate = (self.sim_time - sim) / (time.monotonic() - wall)
        return self.report(rate > 0.01, 'Simulation clock', f'/clock runs at {rate:.2f} x real time')

    def check_world(self):
        models = set(re.findall(r'-\s+(\S+)', gz('model', '--list')))
        missing = [m for m in ROOMS + ['uav'] if m not in models]
        self.report(not missing, 'Laboratory and UAV in Gazebo',
                    f'missing: {", ".join(missing)}' if missing else f'{len(models)} models loaded')
        return 'uav' not in missing

    def check_description(self):
        self.spin_until(lambda: self.description is not None, 10)
        if self.description is None:
            self.report(False, 'Robot description', 'nothing on /robot_description')
            return
        masses = [float(m.get('value')) for m in ET.fromstring(self.description).iter('mass')]
        self.report(abs(sum(masses) - EXPECTED_MASS) < 0.01, 'Mass',
                    f'{sum(masses):.3f} kg over {len(masses)} links, expected {EXPECTED_MASS} kg')

    def check_tf(self):
        self.spin_until(lambda: all(map(self.has_transform, ROTORS)), 10)
        missing = [r for r in ROTORS if not self.has_transform(r)]
        detail = (f'no transform from base_link to {", ".join(missing)}' if missing
                  else 'base_link to all four rotors')
        self.report(not missing, 'Joint states and TF', detail)

    def check_rest(self):
        """The UAV must lie still and level, 0.17 m above whatever it stands on."""
        name = 'Resting on its landing gear'
        if not self.spin_until(lambda: self.pose is not None, 15):
            return self.report(False, name, 'could not read the UAV pose from Gazebo')
        self.wait_sim(2.0)
        first = self.position()
        self.wait_sim(1.0)
        second = self.position()
        moved, tilt = math.dist(first, second), tilt_degrees(self.pose.rotation)
        return self.report(
            moved < 0.003 and tilt < 1.0 and 0.16 < second[2] < 1.5, name,
            f'height {second[2]:.3f} m, tilt {tilt:.2f} deg, moved {moved * 1000:.1f} mm in 1 s')

    def run_motors(self, speed, seconds):
        """Command all rotors, wait, and return the UAV's height."""
        self.motors.publish(Actuators(velocity=[float(speed)] * 4))
        self.wait_sim(seconds)
        return self.position()[2]

    def check_thrust(self):
        name = 'Rotor thrust'
        if not self.spin_until(lambda: self.motors.get_subscription_count() > 0, 10):
            return self.report(False, name, 'the motor command bridge did not start')
        constant = ET.fromstring(self.description).find('.//plugin/motorConstant')
        hover = math.sqrt(EXPECTED_MASS * GRAVITY / (4 * float(constant.text)))
        ground = self.position()[2]
        try:
            below = self.run_motors(0.85 * hover, 1.0) - ground
            above = self.run_motors(1.04 * hover, 0.7) - ground
        finally:
            landed = self.run_motors(0.0, 2.0) - ground
        return self.report(
            abs(below) < 0.01 and 0.05 < above < 0.5 and abs(landed) < 0.02, name,
            f'at 85% of hover speed ({hover:.0f} rad/s) rose {below:.2f} m, at 104% rose '
            f'{above:.2f} m, after stopping {landed:.2f} m')


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--no-thrust', action='store_true', help='do not spin the rotors')
    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    rclpy.init()
    bridge = subprocess.Popen(
        ['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
         f'{POSE_TOPIC}@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
         f'{MOTOR_TOPIC}@actuator_msgs/msg/Actuators]gz.msgs.Actuators'],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    checker = Checker()
    try:
        if checker.check_clock():
            spawned = checker.check_world()
            checker.check_description()
            checker.check_tf()
            if spawned and checker.check_rest() and checker.description and not args.no_thrust:
                if any(name.startswith('/fmu/') for name, _ in checker.get_topic_names_and_types()):
                    print('[SKIP] Rotor thrust: PX4 is running; start the simulation with px4:=false')
                else:
                    checker.check_thrust()
    finally:
        os.killpg(bridge.pid, signal.SIGTERM)      # SIGINT is ignored when started in the background
        bridge.wait(timeout=10)
    print(f'\n{checker.failures} check(s) failed.' if checker.failures else '\nMilestone 1 checks passed.')
    failed = checker.failures > 0
    checker.destroy_node()
    rclpy.shutdown()
    sys.exit(1 if failed else 0)


if __name__ == '__main__':
    main()
