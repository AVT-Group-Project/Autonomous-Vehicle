"""Drive the route WITHOUT a map, so slam_toolbox can build one.  Subteam 4 (Navigation).

Uses odometry (/odom) and a pure-pursuit controller: aim at the route point
`lookahead` metres ahead, steer towards it, publish /cmd_vel. The car has
Ackermann (car-like) steering, so it cannot turn on the spot: the turn rate is
limited to speed * tan(max_steer) / wheelbase, and it slows down for corners.
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

from avt_navigation.route import load_route


class RouteDriver(Node):
    def __init__(self):
        super().__init__('route_driver')
        self.declare_parameter('route_file', '')
        self.declare_parameter('speed', 1.5)
        self.declare_parameter('lookahead', 4.0)
        self.declare_parameter('wheelbase', 3.0)
        self.declare_parameter('max_steer', 0.7)
        self.declare_parameter('exit_when_done', False)
        self.route = load_route(self.get_parameter('route_file').value)
        self.speed = float(self.get_parameter('speed').value)
        self.lookahead = float(self.get_parameter('lookahead').value)
        self.k_turn = math.tan(float(self.get_parameter('max_steer').value)) / float(self.get_parameter('wheelbase').value)
        self.idx = 0
        self.done = False
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.get_logger().info(f'Driving route of {len(self.route)} waypoints at {self.speed} m/s')

    def on_odom(self, msg):
        if self.done:
            return
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        # Advance along the route to the first point at least `lookahead` away.
        while self.idx < len(self.route) - 1 and math.hypot(self.route[self.idx][0] - p.x,
                                                            self.route[self.idx][1] - p.y) < self.lookahead:
            self.idx += 1
        gx, gy, _ = self.route[self.idx]
        dist = math.hypot(gx - p.x, gy - p.y)
        cmd = Twist()
        if self.idx == len(self.route) - 1 and dist < 1.5:
            self.pub.publish(cmd)
            self.done = True
            self.get_logger().info('Route finished. Save the map now (see README).')
            if self.get_parameter('exit_when_done').value:
                raise SystemExit
            return
        # Pure pursuit: curvature = 2 * sin(alpha) / L
        alpha = math.atan2(gy - p.y, gx - p.x) - yaw
        alpha = math.atan2(math.sin(alpha), math.cos(alpha))
        curvature = 2.0 * math.sin(alpha) / max(dist, 0.5)
        # Slow down for sharp curves and near the end of the route.
        v = self.speed / (1.0 + 2.0 * abs(curvature)) * min(1.0, dist / 2.0 + 0.3)
        v = max(v, 0.4)
        w_max = v * self.k_turn
        cmd.linear.x = v
        cmd.angular.z = max(-w_max, min(w_max, v * curvature))
        self.pub.publish(cmd)


def main():
    rclpy.init()
    node = RouteDriver()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        if rclpy.ok():
            node.pub.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
