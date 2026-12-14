#!/usr/bin/env python3
"""TEST TOOL, not the real mapper: paints LiDAR hits into a grid using the
simulator's odometry as the pose. It shows what the route looks like and checks
that sensors and frames line up. The real map comes from slam_toolbox."""
import math
import signal
import sys

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

RES, SIZE, LIDAR_X = 0.2, 2400, 1.10  # 480 m x 480 m grid, lidar 1.10 m ahead of base


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else '/tmp/preview.pgm'
    rclpy.init()
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt))
    n = rclpy.create_node('odom_map_preview')
    hits = bytearray(SIZE * SIZE)
    seen = bytearray(SIZE * SIZE)
    poses = []  # (stamp, x, y, yaw), matched to each scan by timestamp
    stamp = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9

    def on_odom(m):
        q = m.pose.pose.orientation
        poses.append((stamp(m.header), m.pose.pose.position.x, m.pose.pose.position.y,
                      math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))))
        del poses[:-200]

    def cell(x, y):
        i, j = int(x / RES + SIZE / 2), int(y / RES + SIZE / 2)
        return j * SIZE + i if 0 <= i < SIZE and 0 <= j < SIZE else None

    def on_scan(m):
        if not poses:
            return
        _, x0, y0, th = min(poses, key=lambda p: abs(p[0] - stamp(m.header)))
        sx, sy = x0 + LIDAR_X * math.cos(th), y0 + LIDAR_X * math.sin(th)
        for k in range(0, len(m.ranges), 2):
            r = m.ranges[k]
            a = th + m.angle_min + k * m.angle_increment
            rr = r if math.isfinite(r) and r < m.range_max else m.range_max
            for t in range(0, int(rr / RES), 2):
                c = cell(sx + t * RES * math.cos(a), sy + t * RES * math.sin(a))
                if c is not None:
                    seen[c] = 1
            if rr < m.range_max:
                c = cell(sx + rr * math.cos(a), sy + rr * math.sin(a))
                if c is not None:
                    hits[c] = min(255, hits[c] + 1)

    n.create_subscription(Odometry, '/odom', on_odom, 10)
    n.create_subscription(LaserScan, '/scan', on_scan, qos_profile_sensor_data)
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, Exception):  # SIGTERM/SIGINT end the recording
        pass
    with open(out, 'wb') as f:
        f.write(f'P5 {SIZE} {SIZE} 255\n'.encode())
        for j in reversed(range(SIZE)):
            f.write(bytes(0 if hits[j * SIZE + i] >= 2 else (254 if seen[j * SIZE + i] else 205)
                          for i in range(SIZE)))
    print('wrote', out)


if __name__ == '__main__':
    main()
