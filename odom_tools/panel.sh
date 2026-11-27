#!/bin/bash
# Start/stop the iRED control panel (robot_panel.py) in the background. Page: http://<robot-ip>:8000
# Usage: ~/odom_tools/panel.sh start|stop|restart|status     log: ~/odom_tools/panel_logs/panel.log
cd ~/odom_tools || exit 1
PIDFILE=/tmp/robot_panel.pid
mkdir -p panel_logs
start() {
  if [ -f $PIDFILE ] && kill -0 "$(cat $PIDFILE)" 2>/dev/null; then echo "running (pid $(cat $PIDFILE))"; return; fi
  # ROS env here too, so the live map / camera / teleop also work when started from a plain ssh shell
  setsid bash -c 'source /opt/ros/jazzy/setup.bash; source ~/ired_ws/install/setup.bash; export ROS_DOMAIN_ID=101; exec python3 -u robot_panel.py' \
    > panel_logs/panel.log 2>&1 < /dev/null &
  echo $! > $PIDFILE
  sleep 1
  echo "started (pid $(cat $PIDFILE)): http://$(hostname -I | awk '{print $1}'):8000"
}
stop() {
  [ -f $PIDFILE ] && kill -TERM "$(cat $PIDFILE)" 2>/dev/null && echo stopped || echo "not running"
  rm -f $PIDFILE
}
case "$1" in
  start) start ;;
  stop) stop ;;
  restart) stop; sleep 1; start ;;
  status) [ -f $PIDFILE ] && kill -0 "$(cat $PIDFILE)" 2>/dev/null && echo "running (pid $(cat $PIDFILE))" || echo stopped ;;
  *) echo "usage: $0 start|stop|restart|status"; exit 1 ;;
esac
