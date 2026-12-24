#!/usr/bin/env python3
"""Fly the UAV with ordinary ROS 2 interfaces; PX4 does the stabilisation.

Services (std_srvs/Trigger)
  /uav/takeoff   arm, climb to takeoff_height and hover
  /uav/land      land here and disarm
  /uav/hold      stop and hover here

Subscriptions
  /uav/cmd_pose  geometry_msgs/PoseStamped  fly to a position and heading in odom
  /uav/cmd_vel   geometry_msgs/Twist        velocity: x forward, y left, z up, yaw rate;
                                            send at 5 Hz or more

Publications
  /uav/flight_state  std_msgs/String  idle, taking_off, hovering, moving, landing

ROS uses x east, y north, z up; PX4 uses x north, y east, z down. All conversion
happens in this file. Targets are turned into a smooth setpoint with limited
speed and acceleration. There is no obstacle avoidance.
"""
import math

from geometry_msgs.msg import PoseStamped, Twist
from px4_msgs.msg import (
    OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleLocalPosition, VehicleStatus)
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import String
from std_srvs.srv import Trigger

IDLE, TAKING_OFF, HOVERING, MOVING, LANDING = 'idle', 'taking_off', 'hovering', 'moving', 'landing'
RATE = 50.0                 # Hz; PX4 needs more than 2 Hz to stay in offboard mode
WARM_UP = 1.0               # s of setpoints before PX4 accepts offboard mode
START_TIMEOUT = 15.0        # s to get armed
TAKEOFF_LEAD = 0.3          # m the setpoint may be above the UAV while the motors spin up
ARRIVED = 0.08              # m from the target


def px4_topic(name, message):
    """PX4 appends the message version to a topic name once it is above 0."""
    version = getattr(message, 'MESSAGE_VERSION', 0)
    return f'{name}_v{version}' if version else name


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value, low, high):
    return max(low, min(high, value))


def limit(x, y, longest):
    length = math.hypot(x, y)
    return (x, y) if length <= longest else (x * longest / length, y * longest / length)


class Setpoint:
    """A moving position setpoint (ENU) with bounded speed and acceleration."""

    def __init__(self, x, y, z, yaw):
        self.x, self.y, self.z, self.yaw = x, y, z, yaw
        self.vx = self.vy = self.vz = 0.0
        self.ax = self.ay = self.az = 0.0

    def follow_velocity(self, vx, vy, vz, yaw_rate, acceleration, dt):
        dx, dy = limit(vx - self.vx, vy - self.vy, acceleration * dt)
        dz = clamp(vz - self.vz, -acceleration * dt, acceleration * dt)
        self.vx, self.vy, self.vz = self.vx + dx, self.vy + dy, self.vz + dz
        self.ax, self.ay, self.az = dx / dt, dy / dt, dz / dt
        self.x += self.vx * dt
        self.y += self.vy * dt
        self.z += self.vz * dt
        self.yaw = wrap(self.yaw + yaw_rate * dt)

    def follow_position(self, target, speed, vertical_speed, yaw_rate, acceleration, dt):
        """Move towards (x, y, z, yaw). Return True once it is reached."""
        ex, ey, ez = target[0] - self.x, target[1] - self.y, target[2] - self.z
        eyaw = wrap(target[3] - self.yaw)
        distance = math.hypot(ex, ey)
        # Slow down early enough to stop at the target using half the acceleration.
        v = min(speed, math.sqrt(acceleration * distance), distance / (2 * dt))
        vx, vy = (ex / distance * v, ey / distance * v) if distance > 1e-6 else (0.0, 0.0)
        vz = min(vertical_speed, math.sqrt(acceleration * abs(ez)), abs(ez) / (2 * dt))
        self.follow_velocity(
            vx, vy, math.copysign(vz, ez), clamp(eyaw / dt, -yaw_rate, yaw_rate), acceleration, dt)
        return distance < 0.01 and abs(ez) < 0.01 and abs(eyaw) < 0.01


class FlightCommander(Node):
    def __init__(self):
        super().__init__('flight_commander')
        self.p = {name: self.declare_parameter(name, default).value for name, default in {
            'takeoff_height': 1.2, 'max_speed': 0.8, 'max_vertical_speed': 0.5,
            'max_acceleration': 0.8, 'max_yaw_rate': 0.8, 'min_height': 0.4, 'max_height': 2.2,
            'velocity_timeout': 0.5}.items()}
        self.state = None
        self.position = None          # latest VehicleLocalPosition
        self.status = None            # latest VehicleStatus
        self.setpoint = None
        self.target = None            # (x, y, z, yaw) in ENU, or None
        self.velocity = None          # latest Twist, or None
        self.velocity_time = 0.0
        self.start_time = 0.0
        self.request_time = 0.0
        self.in_control = False       # armed and in offboard mode since takeoff was requested
        self.last_tick = None

        self.mode_pub = self.create_publisher(
            OffboardControlMode, px4_topic('/fmu/in/offboard_control_mode', OffboardControlMode), 10)
        self.setpoint_pub = self.create_publisher(
            TrajectorySetpoint, px4_topic('/fmu/in/trajectory_setpoint', TrajectorySetpoint), 10)
        self.command_pub = self.create_publisher(
            VehicleCommand, px4_topic('/fmu/in/vehicle_command', VehicleCommand), 10)
        self.state_pub = self.create_publisher(
            String, '/uav/flight_state', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(
            VehicleLocalPosition, px4_topic('/fmu/out/vehicle_local_position', VehicleLocalPosition),
            self.on_position, qos_profile_sensor_data)
        self.create_subscription(
            VehicleStatus, px4_topic('/fmu/out/vehicle_status', VehicleStatus),
            self.on_status, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, '/uav/cmd_pose', self.on_pose, 10)
        self.create_subscription(Twist, '/uav/cmd_vel', self.on_velocity, 10)
        self.create_service(Trigger, '/uav/takeoff', self.on_takeoff)
        self.create_service(Trigger, '/uav/land', self.on_land)
        self.create_service(Trigger, '/uav/hold', self.on_hold)
        self.create_timer(1.0 / RATE, self.tick)
        self.set_state(IDLE)

    # --- Helpers ------------------------------------------------------------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def stamp(self):
        return self.get_clock().now().nanoseconds // 1000

    def set_state(self, state):
        if state != self.state:
            self.state = state
            self.state_pub.publish(String(data=state))
            self.get_logger().info(f'State: {state}')

    def armed(self):
        return self.status is not None and self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED

    def offboard(self):
        return (self.status is not None
                and self.status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD)

    def flying(self):
        return self.state in (HOVERING, MOVING)

    def here(self):
        """Current pose as (x, y, z, yaw) in ENU."""
        p = self.position
        return p.y, p.x, -p.z, wrap(math.pi / 2 - p.heading)

    def send_command(self, command, param1=0.0, param2=0.0):
        self.command_pub.publish(VehicleCommand(
            timestamp=self.stamp(), command=command, param1=param1, param2=param2,
            target_system=1, target_component=1, source_system=1, source_component=1,
            from_external=True))

    # --- Inputs -------------------------------------------------------------
    def on_position(self, message):
        self.position = message

    def on_status(self, message):
        self.status = message

    def on_takeoff(self, _, response):
        response.success = False
        if self.state != IDLE:
            response.message = f'not possible while {self.state}'
        elif self.position is None or self.status is None:
            response.message = 'no data from PX4 yet'
        elif not (self.position.xy_valid and self.position.z_valid and self.position.heading_good_for_control):
            response.message = 'PX4 has no valid position estimate yet'
        else:
            self.setpoint = Setpoint(*self.here())
            x, y, z, yaw = self.here()
            self.target = (x, y, min(z + self.p['takeoff_height'], self.p['max_height']), yaw)
            self.start_time = self.now()
            self.request_time = 0.0
            self.in_control = False
            self.set_state(TAKING_OFF)
            response.success, response.message = True, 'taking off'
        return response

    def on_land(self, _, response):
        response.success = self.state in (TAKING_OFF, HOVERING, MOVING) or self.armed()
        response.message = 'landing' if response.success else 'not flying'
        if response.success:
            self.set_state(LANDING)
            self.request_time = 0.0
        return response

    def on_hold(self, _, response):
        response.success = self.flying()
        response.message = 'holding' if response.success else f'not possible while {self.state}'
        if response.success:
            self.stop_here()
        return response

    def on_pose(self, message):
        if not self.flying():
            self.get_logger().warning(f'Ignored /uav/cmd_pose while {self.state}')
            return
        if message.header.frame_id not in ('', 'odom'):
            self.get_logger().warning(
                f"Ignored /uav/cmd_pose in frame '{message.header.frame_id}'; use 'odom'")
            return
        p, q = message.pose.position, message.pose.orientation
        norm = math.hypot(q.x, q.y, q.z, q.w)
        if not all(map(math.isfinite, (p.x, p.y, p.z, norm))) or norm < 1e-6:
            self.get_logger().warning('Ignored /uav/cmd_pose with invalid numbers')
            return
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), norm ** 2 - 2 * (q.y * q.y + q.z * q.z))
        self.target = (p.x, p.y, clamp(p.z, self.p['min_height'], self.p['max_height']), yaw)
        self.velocity = None
        self.set_state(MOVING)

    def on_velocity(self, message):
        values = (message.linear.x, message.linear.y, message.linear.z, message.angular.z)
        if not self.flying() or not all(map(math.isfinite, values)):
            return
        self.velocity = message
        self.velocity_time = self.now()
        self.target = None
        self.set_state(MOVING)

    # --- Control loop -------------------------------------------------------
    def tick(self):
        now = self.now()
        dt = 0.0 if self.last_tick is None else now - self.last_tick
        self.last_tick = now
        if dt <= 0.0:                     # paused, or the clock has not advanced
            return
        dt = min(dt, 0.1)

        if self.state == LANDING:
            self.tick_landing(now)
        elif self.state != IDLE:
            ready = self.armed() and self.offboard()
            self.in_control = self.in_control or ready
            if not self.in_control:
                self.tick_start(now)
            elif not ready:
                # A failsafe, a ground station or a crash took over: do not fight it.
                self.get_logger().error('PX4 left offboard mode; no longer sending commands')
                self.set_state(IDLE)
                return
            else:
                self.advance(now, dt)
            self.publish_setpoint()

    def tick_start(self, now):
        """Stream setpoints, then ask for offboard mode and arming once a second."""
        if now - self.start_time > START_TIMEOUT:
            self.get_logger().error('Takeoff failed: PX4 did not arm. See the PX4 lines in the launch output')
            self.send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0)
            self.set_state(IDLE)
        elif now - self.start_time > WARM_UP and now - self.request_time > 1.0:
            self.request_time = now
            if not self.offboard():       # custom mode 6 is offboard
                self.send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
            else:
                self.send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)

    def tick_landing(self, now):
        if not self.armed():
            self.set_state(IDLE)
        elif (self.status.nav_state != VehicleStatus.NAVIGATION_STATE_AUTO_LAND
              and now - self.request_time > 1.0):
            self.request_time = now
            self.send_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)

    def stop_here(self):
        """Hover where the setpoint comes to rest when it brakes now."""
        s = self.setpoint
        brake = math.hypot(s.vx, s.vy) / self.p['max_acceleration']
        brake_z = abs(s.vz) / self.p['max_acceleration']
        self.target = (s.x + s.vx * brake, s.y + s.vy * brake,
                       clamp(s.z + s.vz * brake_z, self.p['min_height'], self.p['max_height']), s.yaw)
        self.velocity = None
        self.set_state(MOVING)

    def advance(self, now, dt):
        p, s = self.p, self.setpoint
        if self.velocity is not None and now - self.velocity_time > p['velocity_timeout']:
            self.stop_here()
        if self.state == TAKING_OFF and s.z - self.here()[2] > TAKEOFF_LEAD:
            s.az = 0.0
            return
        if self.velocity is not None:
            v = self.velocity
            forward, left = limit(v.linear.x, v.linear.y, p['max_speed'])
            # Slow down before a height limit, so that braking does not carry the UAV past it.
            down, up = (min(p['max_vertical_speed'], math.sqrt(p['max_acceleration'] * max(room, 0.0)))
                        for room in (s.z - p['min_height'], p['max_height'] - s.z))
            vz = clamp(v.linear.z, -down, up)
            c, sn = math.cos(s.yaw), math.sin(s.yaw)
            s.follow_velocity(
                c * forward - sn * left, sn * forward + c * left, vz,
                clamp(v.angular.z, -p['max_yaw_rate'], p['max_yaw_rate']), p['max_acceleration'], dt)
        elif s.follow_position(self.target, p['max_speed'], p['max_vertical_speed'],
                               p['max_yaw_rate'], p['max_acceleration'], dt):
            x, y, z, yaw = self.here()
            if math.dist((x, y, z), self.target[:3]) < ARRIVED and abs(wrap(yaw - self.target[3])) < 0.05:
                self.set_state(HOVERING)

    def publish_setpoint(self):
        s, stamp = self.setpoint, self.stamp()
        self.mode_pub.publish(OffboardControlMode(timestamp=stamp, position=True))
        nan = float('nan')
        self.setpoint_pub.publish(TrajectorySetpoint(
            timestamp=stamp,
            position=[s.y, s.x, -s.z], velocity=[s.vy, s.vx, -s.vz],
            # Without the acceleration PX4 lags behind the setpoint and then overshoots.
            acceleration=[s.ay, s.ax, -s.az], jerk=[nan] * 3,
            yaw=wrap(math.pi / 2 - s.yaw), yawspeed=nan))


def main():
    rclpy.init()
    node = FlightCommander()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
