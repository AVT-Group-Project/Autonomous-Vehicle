"""Follow the campus route WITH the saved map, using Nav2.  Subteam 4 (Navigation).

Nav2 localises the vehicle on the saved map (AMCL), plans around obstacles,
and visits every `stride`-th route waypoint in order.
"""
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.node import Node

from avt_navigation.route import load_route


def pose(nav, x, y, yaw):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x, p.pose.position.y = x, y
    p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return p


def main():
    rclpy.init()
    params = Node('route_follower_params')
    params.declare_parameter('route_file', '')
    params.declare_parameter('stride', 5)  # 2 m spacing x 5 = a goal every 10 m
    route = load_route(params.get_parameter('route_file').value)
    stride = int(params.get_parameter('stride').value)

    nav = BasicNavigator()
    nav.setInitialPose(pose(nav, *route[0]))
    nav.waitUntilNav2Active()
    goals = [pose(nav, *w) for w in route[stride::stride]]
    if route[-1] != route[::stride][-1]:
        goals.append(pose(nav, *route[-1]))
    nav.get_logger().info(f'Following {len(goals)} route goals')
    nav.followWaypoints(goals)
    while not nav.isTaskComplete():
        fb = nav.getFeedback()
        if fb:
            nav.get_logger().info(f'Goal {fb.current_waypoint + 1}/{len(goals)}', throttle_duration_sec=5.0)
    result = nav.getResult()
    nav.get_logger().info('Route complete' if result == TaskResult.SUCCEEDED else f'Route ended: {result}')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
