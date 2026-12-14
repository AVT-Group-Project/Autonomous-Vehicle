#!/usr/bin/env bash
# Headless: drive the whole route once, record a rosbag of the sensors, and
# paint a quick odometry-based preview map. Run from the workspace root.
source /opt/ros/jazzy/setup.bash
source install/setup.bash
OUT=${OUT:-recordings}
TRACK=${TRACK:-campus}   # campus or test_track
if [ "$TRACK" = campus ]; then ROUTE=route_waypoints.yaml; WORLD=campus_route.sdf; else ROUTE=${TRACK}_route.yaml; WORLD=$TRACK.sdf; fi
ROUTE=install/avt_navigation/share/avt_navigation/config/$ROUTE
WORLD=install/avt_gazebo/share/avt_gazebo/worlds/$WORLD
mkdir -p $OUT
ros2 launch avt_gazebo sim.launch.py gui:=false world:=$PWD/$WORLD route_file:=$PWD/$ROUTE > /tmp/sim.log 2>&1 &
SIM=$!
sleep 25
rm -rf $OUT/${TRACK}_drive
ros2 bag record -o $OUT/${TRACK}_drive /scan /odom /imu /tf /tf_static /clock /joint_states > /tmp/bag.log 2>&1 &
BAG=$!
python3 tests/odom_map_preview.py $OUT/${TRACK}_preview.pgm > /tmp/preview.log 2>&1 &
PRE=$!
sleep 2
timeout ${DRIVE_TIMEOUT:-600} ros2 run avt_navigation route_driver --ros-args \
  -p route_file:=$ROUTE \
  -p use_sim_time:=true -p speed:=2.0 -p exit_when_done:=true 2>&1 | tail -3
echo "== final odom"; timeout 10 ros2 topic echo --once /odom --field pose.pose.position
gz model -m avt_car -p | tail -2
# Background jobs ignore SIGINT in scripts, so stop the recorder with SIGTERM.
kill -TERM $BAG $PRE; wait $BAG $PRE 2>/dev/null; sleep 2
kill $SIM; sleep 3; pkill -f "gz sim"
cat /tmp/preview.log; ros2 bag info $OUT/${TRACK}_drive | grep -E "Duration|Messages|Bag size"
