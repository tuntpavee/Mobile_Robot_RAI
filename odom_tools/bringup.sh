#!/bin/bash
# Start/stop the iRED bringup in the background. Log: /tmp/bringup.log
# Usage: ~/odom_tools/bringup.sh start|stop|restart|status
source /opt/ros/jazzy/setup.bash
source ~/ired_ws/install/setup.bash
export ROS_DOMAIN_ID=101
PIDFILE=/tmp/bringup.pid

stop() {
  if [ -f "$PIDFILE" ]; then
    PGID=$(cat "$PIDFILE")
    kill -INT -- "-$PGID" 2>/dev/null
    for _ in $(seq 10); do kill -0 -- "-$PGID" 2>/dev/null || break; sleep 0.5; done
    kill -TERM -- "-$PGID" 2>/dev/null
    rm -f "$PIDFILE"
  fi
  # also catch a launch started by hand (match on executable paths, not this script's argv)
  for p in $(pgrep -f "/opt/ros/jazzy/bin/ros2 launch ired_bringup"); do kill -INT "$p"; done
  sleep 2
  pkill -TERM -f "ired_ws/install/.*/lib/" 2>/dev/null
  pkill -TERM -f "/opt/ros/jazzy/lib/(robot_localization|laser_filters|robot_state_publisher)/" 2>/dev/null
  sleep 1
  echo "stopped"
}

start() {
  setsid ros2 launch ired_bringup bringup.launch.py > /tmp/bringup.log 2>&1 < /dev/null &
  echo $! > "$PIDFILE"
  echo "started (pgid $(cat $PIDFILE)), log /tmp/bringup.log"
}

case "$1" in
  start) start ;;
  stop) stop ;;
  restart) stop; start ;;
  status) pgrep -af "ired_ws/install/.*/lib/|robot_localization/ekf_node" ;;
  *) echo "usage: $0 start|stop|restart|status"; exit 1 ;;
esac
