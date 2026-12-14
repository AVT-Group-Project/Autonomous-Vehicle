#!/usr/bin/env bash
# Headless: load the test track with the car at the start and save camera
# pictures of the track into docs/track_views/. Run from the workspace root.
source /opt/ros/jazzy/setup.bash; source install/setup.bash
mkdir -p docs/track_views
W=$PWD/install/avt_gazebo/share/avt_gazebo/worlds/test_track.sdf
R=$PWD/install/avt_navigation/share/avt_navigation/config/test_track_route.yaml
ros2 launch avt_gazebo sim.launch.py gui:=false world:=$W route_file:=$R > /tmp/sim.log 2>&1 &
sleep 25
# name x y z pitch yaw fov
VIEWS="aerial 70 -110 150 0.85 1.5708 1.3
start -9 -6 3.2 0.12 0.35 1.0
hill 40 -14 9 0.32 0.75 1.2
chicane 140 40 14 0.55 1.1 1.2
hairpins 95 105 30 0.75 1.1 1.3
small_hill 40 178 6 0.18 -0.2 1.1
traffic 10 20 9 0.35 0.45 1.2"
echo "$VIEWS" | while read N X Y Z P YAW FOV; do
  CAM="<sdf version=\"1.9\"><model name=\"cam_$N\"><static>true</static><link name=\"l\"><sensor name=\"c\" type=\"camera\"><topic>cam_$N</topic><update_rate>5</update_rate><always_on>true</always_on><camera><horizontal_fov>$FOV</horizontal_fov><image><width>1280</width><height>800</height><format>R8G8B8</format></image><clip><near>0.1</near><far>800</far></clip></camera></sensor></link></model></sdf>"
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
open(f'docs/track_views/{n}.ppm', 'wb').write(b'P6 %d %d 255\n' % (m.width, m.height) + bytes(m.data))
print('saved', n)
PY
  pkill -f "parameter_bridge /cam_$N"
done
pkill -f "gz sim"
