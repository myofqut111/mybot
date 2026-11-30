#!/bin/bash
# 用历史包回放验证 0.18.x：冻结→重配准→S3→S0
set +u
source /opt/ros/humble/setup.bash
source ~/fishbot_full_ws/install/setup.bash
BAG=${1:-$HOME/bags/base_1130_2002}
OFF=${2:-85}
DUR=${3:-35}
LOG=/tmp/replay18.log
: > $LOG
ros2 run fishbot_slip slip_node --ros-args \
  -p scan_topic:=/scan \
  -p cmd_topic:=/cmd_vel \
  -p recovery_enabled:=false \
  -p pose_topic:=/odometry/filtered \
  -p refit_on_release:=true \
  > $LOG 2>&1 &
PID=$!
sleep 3
timeout "$DUR" ros2 bag play "$BAG" --start-offset "$OFF" --rate 1 \
  > /tmp/play18.log 2>&1
sleep 3
kill -INT $PID 2>/dev/null
sleep 2
kill -9 $PID 2>/dev/null
echo "===== slip 日志（关键行）"
grep -a -E "状态|可信状态|冻结|解冻|重配准|重锚|S0|S1|S2|S3" $LOG | head -40
echo "===== play"
tail -3 /tmp/play18.log
