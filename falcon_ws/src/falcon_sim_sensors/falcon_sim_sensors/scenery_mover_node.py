"""
Moves the dynamic scenery (people, cars, trailers) of scenery.py in Gazebo.

Reads the movers that the launch wrote to `movers_file` (JSON) and sets each one's pose
`rate_hz` times a second of sim time through /gazebo/set_entity_state (the world needs
the gazebo_ros_state plugin, which the launch adds with scenery:=dynamic).  The calls
are not awaited: a late reply only means one pose was skipped.
"""

import json
import math

import rclpy
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import SetEntityState
from rclpy.node import Node

from falcon_sim_sensors.scenery import pose_at


class SceneryMover(Node):
    def __init__(self):
        super().__init__('scenery_mover')
        self.declare_parameter('movers_file', '')
        self.declare_parameter('rate_hz', 10.0)
        path = self.get_parameter('movers_file').value
        with open(path) as f:
            self._movers = json.load(f)
        self._cli = self.create_client(SetEntityState, '/gazebo/set_entity_state')
        self._pending = 0
        self.create_timer(1.0 / float(self.get_parameter('rate_hz').value), self._tick)
        self.get_logger().info(f'{len(self._movers)} moving scenery objects from {path}')

    def _tick(self):
        if not self._cli.service_is_ready() or self._pending > 4 * len(self._movers):
            return
        t = self.get_clock().now().nanoseconds * 1e-9
        for m in self._movers:
            x, y, yaw = pose_at(m, t)
            req = SetEntityState.Request()
            req.state = EntityState(name=m['name'], reference_frame='world')
            req.state.pose.position.x, req.state.pose.position.y = float(x), float(y)
            req.state.pose.position.z = float(m.get('z', 0.0))
            req.state.pose.orientation.z = math.sin(yaw / 2)
            req.state.pose.orientation.w = math.cos(yaw / 2)
            self._pending += 1
            self._cli.call_async(req).add_done_callback(self._done)

    def _done(self, _):
        self._pending -= 1


def main(args=None):
    rclpy.init(args=args)
    node = SceneryMover()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
