#!/usr/bin/env bash
# Headless: spawn the car in the world and save Gazebo camera pictures of it
# from several angles into docs/views/. Run from the workspace root.
source /opt/ros/jazzy/setup.bash; source install/setup.bash
mkdir -p docs/views
ros2 launch avt_gazebo sim.launch.py gui:=false > /tmp/sim.log 2>&1 &
sleep 22
# name  x y z pitch yaw   (car: rear axle at origin, nose towards +x)
VIEWS="front34 7.2 4.4 2.0 0.22 -2.55
rear34 -3.6 -3.4 2.2 0.25 0.72
side 1.5 -7.5 0.9 0.04 1.5708
front 9.5 0 1.3 0.10 3.1416
top 1.6 0 8.5 1.5708 0"
i=0
echo "$VIEWS" | while read N X Y Z P YAW; do
  CAM="<sdf version=\"1.9\"><model name=\"cam_$N\"><static>true</static><link name=\"l\"><sensor name=\"c\" type=\"camera\"><topic>cam_$N</topic><update_rate>5</update_rate><always_on>true</always_on><camera><horizontal_fov>0.9</horizontal_fov><image><width>1280</width><height>800</height><format>R8G8B8</format></image><clip><near>0.1</near><far>300</far></clip></camera></sensor></link></model></sdf>"
  ros2 run ros_gz_sim create -name cam_$N -string "$CAM" -x $X -y $Y -z $Z -P $P -Y $YAW > /dev/null 2>&1
  ros2 run ros_gz_bridge parameter_bridge /cam_$N@sensor_msgs/msg/Image[gz.msgs.Image > /dev/null 2>&1 &
  sleep 6
  timeout 20 python3 - "$N" <<'PY'
import sys, rclpy
from sensor_msgs.msg import Image
n = sys.argv[1]
rclpy.init(); node = rclpy.create_node('grab_' + n); got = []
node.create_subscription(Image, '/cam_' + n, got.append, 10)
while len(got) < 3: rclpy.spin_once(node, timeout_sec=1)
m = got[-1]
open(f'docs/views/{n}.ppm', 'wb').write(b'P6 %d %d 255\n' % (m.width, m.height) + bytes(m.data))
print('saved', n)
PY
  pkill -f "parameter_bridge /cam_$N"
done
pkill -f "gz sim"
