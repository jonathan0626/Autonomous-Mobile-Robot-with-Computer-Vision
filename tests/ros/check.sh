#!/usr/bin/env bash
# Run from the repository root in a fresh ROS 1 build environment.
set -eo pipefail
(cd catkin_ws && catkin_make -j2 -DPYTHON_EXECUTABLE=/usr/bin/python3)
source catkin_ws/devel/setup.bash
export ROS_IP=127.0.0.1
unset ROS_HOSTNAME ROS_NAMESPACE
export ROS_MASTER_URI=http://127.0.0.1:11384
python3 -c 'import socket; socket.socket().bind(("127.0.0.1", 11384))'
roscore -p 11384 >catkin_ws/build/roscore.log 2>&1 &
master=$!
trap 'kill -TERM "$master" 2>/dev/null || true; wait "$master" || true' EXIT
for _ in {1..25}; do
  kill -0 "$master" || { cat catkin_ws/build/roscore.log; exit 1; }
  if rosparam list >/dev/null 2>&1; then
    timeout 75 python3 tests/ros/smoke.py
    exit 0
  fi
  sleep 0.5
done
cat catkin_ws/build/roscore.log
exit 1
