"""Test flight_commander.py against a simple stand-in for PX4, without a simulation."""
import importlib.util
import math
from pathlib import Path

from geometry_msgs.msg import PoseStamped, Twist
from px4_msgs.msg import VehicleCommand, VehicleLocalPosition, VehicleStatus
import pytest
import rclpy
from std_srvs.srv import Trigger

SCRIPT = Path(__file__).resolve().parent.parent / 'scripts' / 'flight_commander.py'
spec = importlib.util.spec_from_file_location('flight_commander', SCRIPT)
fc = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fc)

DT = 1.0 / fc.RATE


class Recorder:
    """Takes the place of a publisher."""

    def __init__(self, on_message=None):
        self.messages = []
        self.on_message = on_message

    def publish(self, message):
        self.messages.append(message)
        if self.on_message:
            self.on_message(message)


class Flight:
    """The commander, connected to a vehicle that follows every setpoint exactly."""

    def __init__(self, x=0.0, y=0.0, z=0.19, yaw=0.0):
        self.node = fc.FlightCommander()
        self.time = 100.0
        self.can_arm = True
        self.status = VehicleStatus(
            arming_state=VehicleStatus.ARMING_STATE_DISARMED,
            nav_state=VehicleStatus.NAVIGATION_STATE_AUTO_LOITER)
        self.track = []           # x, y, z, yaw in ENU after every step
        self.node.now = lambda: self.time
        self.node.stamp = lambda: int(self.time * 1e6)
        self.node.mode_pub = Recorder()
        self.node.setpoint_pub = Recorder()
        self.node.command_pub = Recorder(self.on_command)
        self.place(x, y, z, yaw)
        self.node.on_status(self.status)

    def place(self, x, y, z, yaw):
        self.node.on_position(VehicleLocalPosition(
            x=y, y=x, z=-z, heading=fc.wrap(math.pi / 2 - yaw),
            xy_valid=True, z_valid=True, heading_good_for_control=True))

    def on_command(self, command):
        if command.command == VehicleCommand.VEHICLE_CMD_DO_SET_MODE:
            self.status.nav_state = VehicleStatus.NAVIGATION_STATE_OFFBOARD
        elif command.command == VehicleCommand.VEHICLE_CMD_NAV_LAND:
            self.status.nav_state = VehicleStatus.NAVIGATION_STATE_AUTO_LAND
        elif command.command == VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM:
            armed = command.param1 > 0.5 and self.can_arm
            self.status.arming_state = (
                VehicleStatus.ARMING_STATE_ARMED if armed else VehicleStatus.ARMING_STATE_DISARMED)

    def step(self, seconds, before=None):
        for _ in range(round(seconds / DT)):
            if before:
                before()
            self.time += DT
            sent = len(self.node.setpoint_pub.messages)
            self.node.tick()
            if self.node.armed() and len(self.node.setpoint_pub.messages) > sent:
                s = self.node.setpoint_pub.messages[-1]
                self.place(s.position[1], s.position[0], -s.position[2], math.pi / 2 - s.yaw)
            self.track.append(self.node.here())

    def call(self, name):
        return getattr(self.node, f'on_{name}')(Trigger.Request(), Trigger.Response())

    def hover(self):
        assert self.call('takeoff').success
        self.step(12)
        assert self.node.state == fc.HOVERING
        self.track.clear()
        self.node.setpoint_pub.messages.clear()
        return self

    def go_to(self, x, y, z, yaw=0.0, frame='odom', scale=1.0):
        message = PoseStamped()
        message.header.frame_id = frame
        message.pose.position.x, message.pose.position.y, message.pose.position.z = x, y, z
        message.pose.orientation.z = scale * math.sin(yaw / 2)
        message.pose.orientation.w = scale * math.cos(yaw / 2)
        self.node.on_pose(message)

    def velocity(self, x=0.0, y=0.0, z=0.0, turn=0.0):
        message = Twist()
        message.linear.x, message.linear.y, message.linear.z, message.angular.z = x, y, z, turn
        return lambda: self.node.on_velocity(message)

    def speeds(self):
        """Return the horizontal, vertical and turning speed of every step."""
        pairs = list(zip(self.track, self.track[1:]))
        return ([math.dist(a[:2], b[:2]) / DT for a, b in pairs], [abs(b[2] - a[2]) / DT for a, b in pairs],
                [abs(fc.wrap(b[3] - a[3])) / DT for a, b in pairs])


@pytest.fixture(scope='module', autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def flight():
    flight = Flight()
    yield flight
    flight.node.destroy_node()


# --- Takeoff ----------------------------------------------------------------
def test_takeoff_refused_without_px4_data(flight):
    flight.node.position = None
    answer = flight.call('takeoff')
    assert not answer.success and 'no data' in answer.message


def test_takeoff_refused_without_valid_estimate(flight):
    flight.node.position.xy_valid = False
    assert not flight.call('takeoff').success and flight.node.state == fc.IDLE


def test_takeoff_climbs_straight_up_and_hovers(flight):
    flight.hover()
    x, y, z, yaw = flight.node.here()
    assert (x, y, z, yaw) == pytest.approx((0, 0, 0.19 + 1.2, 0), abs=0.02)


def test_takeoff_gives_up_when_px4_refuses_to_arm(flight):
    flight.can_arm = False
    flight.call('takeoff')
    flight.step(fc.START_TIMEOUT + 1)
    assert flight.node.state == fc.IDLE


def test_second_takeoff_refused_in_flight(flight):
    flight.hover()
    assert not flight.call('takeoff').success and flight.node.state == fc.HOVERING


def test_takeoff_setpoint_waits_for_the_vehicle(flight):
    flight.place = lambda *_: None            # the vehicle stays on the ground
    flight.call('takeoff')
    flight.step(8)
    assert flight.node.setpoint.z - 0.19 < fc.TAKEOFF_LEAD + 0.02


def test_failsafe_during_the_climb_is_respected(flight):
    flight.call('takeoff')
    flight.step(3)                            # armed and climbing
    assert flight.node.state == fc.TAKING_OFF and flight.node.here()[2] > 0.3
    flight.status.nav_state = VehicleStatus.NAVIGATION_STATE_AUTO_LAND
    flight.step(2)
    assert flight.node.state == fc.IDLE
    assert flight.status.nav_state == VehicleStatus.NAVIGATION_STATE_AUTO_LAND


# --- Position commands ------------------------------------------------------
def test_pose_ignored_on_the_ground(flight):
    flight.go_to(1, 1, 1)
    flight.step(1)
    assert flight.node.state == fc.IDLE and not flight.node.setpoint_pub.messages


def test_pose_in_another_frame_ignored(flight):
    flight.hover().go_to(1, 1, 1, frame='map')
    assert flight.node.state == fc.HOVERING


@pytest.mark.parametrize('bad', [math.nan, math.inf])
def test_pose_with_invalid_number_ignored(flight, bad):
    flight.hover().go_to(bad, 0, 1)
    assert flight.node.state == fc.HOVERING


def test_pose_arrives_precisely(flight):
    flight.hover().go_to(2.0, -1.5, 1.6, 1.0)
    flight.step(15)
    assert flight.node.state == fc.HOVERING
    assert flight.node.here() == pytest.approx((2.0, -1.5, 1.6, 1.0), abs=0.02)


def test_pose_respects_speed_limits(flight):
    flight.hover().go_to(4, 3, 2.2, math.pi)
    flight.step(20)
    horizontal, vertical, turning = map(max, flight.speeds())
    assert horizontal <= 0.801 and vertical <= 0.501 and turning <= 0.801


def test_pose_respects_acceleration_limit(flight):
    flight.hover().go_to(3, 0, 1.39)
    flight.step(2)
    flight.go_to(-3, 0, 1.39)                 # turn round at full speed
    flight.step(20)
    for s in flight.node.setpoint_pub.messages:
        assert math.hypot(s.acceleration[0], s.acceleration[1]) <= 0.81 and abs(s.acceleration[2]) <= 0.81


def test_pose_does_not_overshoot(flight):
    flight.hover().go_to(3, 0, 1.39)
    flight.step(15)
    assert max(p[0] for p in flight.track) < 3.02


@pytest.mark.parametrize('height, expected', [(0.0, 0.4), (9.0, 2.2)])
def test_pose_height_is_limited(flight, height, expected):
    flight.hover().go_to(0, 0, height)
    flight.step(10)
    assert flight.node.here()[2] == pytest.approx(expected, abs=0.02)


def test_pose_turns_the_short_way(flight):
    flight.hover().go_to(0, 0, 1.39, math.radians(170))
    flight.step(8)
    flight.track.clear()
    flight.go_to(0, 0, 1.39, math.radians(-170))
    flight.step(5)
    assert min(abs(p[3]) for p in flight.track) > math.radians(165)


def test_pose_with_zero_quaternion_ignored(flight):
    flight.hover().go_to(1, 0, 1.39, scale=0.0)
    assert flight.node.state == fc.HOVERING


@pytest.mark.parametrize('scale', [0.5, 2.0])
def test_pose_accepts_unnormalised_quaternion(flight, scale):
    flight.hover().go_to(0, 0, 1.39, math.radians(90), scale=scale)
    flight.step(8)
    assert flight.node.here()[3] == pytest.approx(math.radians(90), abs=0.02)


# --- Velocity commands ------------------------------------------------------
def test_velocity_is_relative_to_the_heading(flight):
    flight.hover().go_to(0, 0, 1.39, math.pi / 2)
    flight.step(6)
    flight.step(3, flight.velocity(x=0.4))    # forward is now north
    x, y = flight.node.here()[:2]
    assert abs(x) < 0.03 and y > 0.8


def test_velocity_is_limited(flight):
    flight.hover().step(4, flight.velocity(x=5, y=5, turn=9))
    horizontal, _, turning = map(max, flight.speeds())
    assert horizontal <= 0.801 and turning <= 0.801


def test_velocity_stops_when_commands_stop(flight):
    flight.hover().step(3, flight.velocity(x=0.5))
    flight.step(4)
    assert flight.node.state == fc.HOVERING and max(flight.speeds()[0][-20:]) < 0.01


@pytest.mark.parametrize('direction, low, high', [(1.0, 0.0, 2.2), (-1.0, 0.4, 9.0)])
def test_velocity_stays_within_the_height_limits(flight, direction, low, high):
    flight.hover().step(8, flight.velocity(z=direction))
    heights = [p[2] for p in flight.track]
    assert min(heights) >= low - 0.02 and max(heights) <= high + 0.02


def test_velocity_with_invalid_number_ignored(flight):
    flight.hover().velocity(x=math.nan)()
    assert flight.node.state == fc.HOVERING


# --- Hold, landing, failures ------------------------------------------------
def test_hold_brakes_smoothly(flight):
    flight.hover().go_to(4, 0, 1.39)
    flight.step(3)
    assert flight.call('hold').success
    here = flight.node.here()[0]
    flight.step(4)
    assert flight.node.state == fc.HOVERING
    # Braking from 0.8 m/s with half of the allowed acceleration takes 0.8 m.
    assert here <= max(p[0] for p in flight.track) < here + 0.85


def test_hold_while_climbing_does_not_bounce_back(flight):
    flight.hover().step(1, flight.velocity(z=0.5))
    flight.call('hold')
    flight.step(4)
    heights = [p[2] for p in flight.track]
    assert flight.node.state == fc.HOVERING and max(heights) - heights[-1] < 0.02


def test_landing_ends_idle(flight):
    flight.hover()
    assert flight.call('land').success
    flight.step(1)
    assert flight.status.nav_state == VehicleStatus.NAVIGATION_STATE_AUTO_LAND
    flight.status.arming_state = VehicleStatus.ARMING_STATE_DISARMED
    flight.step(0.1)
    assert flight.node.state == fc.IDLE


def test_landing_refused_on_the_ground(flight):
    assert not flight.call('land').success


def test_failsafe_in_flight_is_respected(flight):
    flight.hover()
    flight.status.nav_state = VehicleStatus.NAVIGATION_STATE_AUTO_LAND
    flight.step(0.1)
    sent = len(flight.node.setpoint_pub.messages)
    flight.step(1)
    assert flight.node.state == fc.IDLE and len(flight.node.setpoint_pub.messages) == sent


def test_paused_clock_does_not_move_the_setpoint(flight):
    flight.hover().go_to(3, 0, 1.39)
    flight.step(1)
    before = flight.node.setpoint.x
    for _ in range(100):
        flight.node.tick()
    assert flight.node.setpoint.x == before


def test_axes_are_converted_to_px4(flight):
    flight.hover().go_to(1.0, 2.0, 1.5, 0.0)      # 1 m east, 2 m north, facing east
    flight.step(12)
    s = flight.node.setpoint_pub.messages[-1]
    assert list(s.position) == pytest.approx([2.0, 1.0, -1.5], abs=0.02)      # north, east, down
    assert s.yaw == pytest.approx(math.pi / 2, abs=0.02)                       # clockwise from north
