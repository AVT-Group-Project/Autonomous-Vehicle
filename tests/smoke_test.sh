#!/usr/bin/env bash
# Headless smoke test: start the sim, check sensors, drive part of the route.
# Run inside the ROS 2 Jazzy environment from the workspace root.

source /opt/ros/jazzy/setup.bash
source install/setup.bash
DRIVE_SECONDS=${DRIVE_SECONDS:-60}
ros2 launch avt_gazebo sim.launch.py gui:=false > /tmp/sim.log 2>&1 &
SIM=$!
sleep 25
echo "== topics"; ros2 topic list | grep -E '^/(scan|odom|imu|clock|tf|joint_states)$'
echo "== one scan (range count, finite hits)"
timeout 15 python3 - <<'PY'
import math, rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
rclpy.init(); n = rclpy.create_node('probe'); got = []
n.create_subscription(LaserScan, '/scan', lambda m: got.append(m), qos_profile_sensor_data)
while not got: rclpy.spin_once(n, timeout_sec=1.0)
m = got[0]; hits = [r for r in m.ranges if math.isfinite(r) and r < m.range_max]
print(f'frame={m.header.frame_id} ranges={len(m.ranges)} hits={len(hits)} nearest={min(hits) if hits else None:.2f}')
PY
echo "== drive ${DRIVE_SECONDS}s"
timeout $DRIVE_SECONDS ros2 run avt_navigation route_driver --ros-args -p route_file:=install/avt_navigation/share/avt_navigation/config/route_waypoints.yaml -p use_sim_time:=true -p speed:=2.0 > /tmp/driver.log 2>&1
echo "== odom after drive"; timeout 10 ros2 topic echo --once /odom --field pose.pose.position
tail -3 /tmp/driver.log
kill $SIM; sleep 3; pkill -f gz; grep -iE "error|exception" /tmp/sim.log | head -5
