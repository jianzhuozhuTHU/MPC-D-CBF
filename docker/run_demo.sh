#!/bin/bash
# Headless MPC-D-CBF demo; exits 0 on PASS, 1 on FAIL.
source /opt/ros/noetic/setup.bash
source /catkin_ws/devel/setup.bash
export ROS_LOG_DIR=/tmp/roslog
LOG=${DEMO_LOG:-/tmp/demo.log}
roslaunch --screen osrr_demo demo.launch timeout:="${DEMO_TIMEOUT:-150}" 2>&1 | tee "$LOG" \
  | grep --line-buffered -E '\[demo\]|has died|No p gain' | grep --line-buffered -v 'demo_monitor-'
echo "[demo] infeasible MPC solves logged: $(grep -c 'Infeasible Solution' $LOG)"
if grep -q '\[demo\] RESULT: PASS' "$LOG"; then exit 0; fi
grep -q '\[demo\] RESULT' "$LOG" || { echo '[demo] launch failed, last log lines:'; tail -40 "$LOG"; echo '[demo] RESULT: FAIL'; }
exit 1
