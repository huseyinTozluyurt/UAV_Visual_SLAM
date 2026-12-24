#!/usr/bin/env python3
"""Take off, fly the waypoints of a route file and land where the route ends.

  ros2 launch uav_bringup simulation.launch.py          # terminal 1
  ros2 run uav_bringup fly_route.py                     # terminal 2: the tour of the laboratory
  ros2 run uav_bringup fly_route.py my_route.yaml

Route files are explained in config/lab_tour.yaml. Ctrl+C lands the UAV.
"""
import math
from pathlib import Path
import sys
import time

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from rclpy.signals import SignalHandlerOptions
import rclpy.utilities
from std_msgs.msg import String
from std_srvs.srv import Trigger
import yaml

DEFAULT_ROUTE = Path(get_package_share_directory('uav_bringup')) / 'config' / 'lab_tour.yaml'


class FlightError(Exception):
    """The route cannot be continued."""


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class RoutePilot(Node):
    def __init__(self, name='fly_route'):
        super().__init__(name, parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.pose = None              # x, y, z, yaw in odom
        self.state = None
        self.area = None              # where the UAV is, or is flying to
        self.leg = None               # start and end point of the current straight line
        self.create_subscription(
            Odometry, '/uav/ground_truth/odom', self.on_odometry, qos_profile_sensor_data)
        self.create_subscription(
            String, '/uav/flight_state', self.on_state,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.pose_pub = self.create_publisher(PoseStamped, '/uav/cmd_pose', 10)
        self.triggers = {name: self.create_client(Trigger, f'/uav/{name}') for name in ('takeoff', 'land')}

    def on_odometry(self, message):
        p, q = message.pose.pose.position, message.pose.pose.orientation
        self.pose = (p.x, p.y, p.z, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def on_state(self, message):
        self.state = message.data

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def spin_until(self, condition, timeout):
        """Spin until the condition holds. The timeout is in simulated seconds."""
        start, last, wall = self.now(), self.now(), time.monotonic()
        while self.now() - start < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
            if condition():
                return True
            if self.now() != last:
                last, wall = self.now(), time.monotonic()
            elif time.monotonic() - wall > 10:
                raise FlightError('the simulation has stopped')
        return False

    def call(self, name):
        future = self.triggers[name].call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        return future.result() or Trigger.Response(success=False, message='no answer')

    def wait_for_simulation(self):
        end = time.monotonic() + 30
        while (self.pose is None or self.state is None) and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.pose is None or self.state is None:
            raise FlightError('no data; is the simulation running, with PX4?')
        if self.state != 'idle':
            raise FlightError(f'the UAV is {self.state}; land it first')

    def take_off(self):
        end = time.monotonic() + 60
        answer = self.call('takeoff')
        while not answer.success and time.monotonic() < end:       # PX4 may still be starting
            self.spin_until(lambda: False, 1)
            answer = self.call('takeoff')
        if not answer.success:
            raise FlightError(f'takeoff refused: {answer.message}')
        self.spin_until(lambda: self.state in ('hovering', 'idle'), 40)
        if self.state != 'hovering':
            raise FlightError('takeoff failed')

    def go_to(self, x, y, z, yaw):
        message = PoseStamped()
        message.header.frame_id = 'odom'
        message.header.stamp = self.get_clock().now().to_msg()
        message.pose.position.x, message.pose.position.y, message.pose.position.z = x, y, z
        message.pose.orientation.z, message.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.pose_pub.publish(message)
        self.spin_until(lambda: self.state != 'hovering', 2)
        self.spin_until(lambda: self.state in ('hovering', 'idle'), 60)
        if self.state != 'hovering':
            raise FlightError(f'did not arrive at ({x}, {y}, {z}); the UAV is {self.state}')

    def fly(self, route):
        """Fly from hovering through all waypoints."""
        height = float(route['height'])
        x, y, _, yaw = self.pose
        for number, waypoint in enumerate(route['waypoints'], 1):
            target = float(waypoint['x']), float(waypoint['y'])
            if math.dist((x, y), target) > 0.3:
                yaw = math.atan2(target[1] - y, target[0] - x)
                self.go_to(x, y, height, yaw)
                self.leg = (x, y, height), (*target, height)
            self.area = waypoint['area']
            self.get_logger().info(f"{number}/{len(route['waypoints'])}: {self.area}")
            self.go_to(*target, height, yaw)
            self.leg = None
            if waypoint.get('look_around'):
                for _ in range(3):
                    yaw = wrap(yaw + 2 * math.pi / 3)
                    self.go_to(*target, height, yaw)
            x, y = target

    def land(self):
        self.call('land')
        if not self.spin_until(lambda: self.state == 'idle', 40):
            raise FlightError('landing did not finish')

    def land_if_flying(self):
        if rclpy.ok() and self.state not in (None, 'idle'):
            print('Landing.')
            self.call('land')


def main():
    arguments = rclpy.utilities.remove_ros_args(sys.argv)[1:]
    file = Path(arguments[0] if arguments else DEFAULT_ROUTE)
    if not file.is_file():
        sys.exit(f'{file} not found')
    route = yaml.safe_load(file.read_text())
    # Leave Ctrl+C to Python, so that the UAV can still be told to land.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    pilot, failed = RoutePilot(), False
    try:
        pilot.wait_for_simulation()
        pilot.take_off()
        pilot.fly(route)
        pilot.land()
        print('Route finished.')
    except (FlightError, KeyboardInterrupt) as error:
        failed = True
        print(f'Stopped: {error}' if str(error) else 'Stopped.')
        pilot.land_if_flying()
    pilot.destroy_node()
    rclpy.try_shutdown()
    sys.exit(1 if failed else 0)


if __name__ == '__main__':
    main()
