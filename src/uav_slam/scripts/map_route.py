#!/usr/bin/env python3
"""Map the laboratory: take off, fly a route with SLAM running, land and save the map.

  ros2 launch uav_bringup simulation.launch.py          # terminal 1
  ros2 launch uav_slam orb_slam3.launch.py rviz:=true   # terminal 2
  ros2 run uav_slam map_route.py                        # terminal 3: every room
  ros2 run uav_slam map_route.py my_route.yaml

Route files are explained in uav_bringup/config/lab_tour.yaml. A route should end
where it began, because recognising the start corrects the whole map. The map goes
to the map_folder of orb_slam3.launch.py. Ctrl+C lands the UAV without saving.
"""
from pathlib import Path
import sys

from ament_index_python.packages import get_package_prefix
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
import rclpy.utilities
from std_msgs.msg import String
from std_srvs.srv import Trigger
import yaml

sys.path.append(str(Path(get_package_prefix('uav_bringup')) / 'lib' / 'uav_bringup'))
from fly_route import DEFAULT_ROUTE, FlightError, RoutePilot  # noqa: E402


class Mapper(RoutePilot):
    def __init__(self):
        super().__init__('map_route')
        self.status = None
        self.create_subscription(
            String, '/uav/slam/status', self.on_status,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.save_client = self.create_client(Trigger, '/uav/slam/save_map')

    def on_status(self, message):
        self.status = message.data
        if self.status == 'lost':
            self.get_logger().warning('SLAM has lost track of the position')

    def wait_for_slam(self):
        if not self.spin_until(lambda: self.status == 'tracking', 60):
            raise FlightError(f'SLAM is not tracking (status: {self.status}); is orb_slam3.launch.py running?')

    def save_map(self):
        self.spin_until(lambda: False, 2)         # let SLAM finish the last keyframes
        future = self.save_client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=120)
        if not future.result():
            raise FlightError('SLAM did not answer; the map is not saved')
        if not future.result().success:
            raise FlightError(f'map not saved: {future.result().message}')
        print(f'Map: {future.result().message}')


def main():
    arguments = rclpy.utilities.remove_ros_args(sys.argv)[1:]
    route = yaml.safe_load(Path(arguments[0] if arguments else DEFAULT_ROUTE).read_text())
    # Leave Ctrl+C to Python, so that the UAV can still be told to land.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    mapper, failed = Mapper(), False
    try:
        mapper.wait_for_simulation()
        mapper.wait_for_slam()
        mapper.take_off()
        mapper.fly(route)
        mapper.land()
        mapper.save_map()
    except (FlightError, KeyboardInterrupt) as error:
        failed = True
        print(f'Stopped: {error}' if str(error) else 'Stopped.')
        mapper.land_if_flying()
    mapper.destroy_node()
    rclpy.try_shutdown()
    sys.exit(1 if failed else 0)


if __name__ == '__main__':
    main()
