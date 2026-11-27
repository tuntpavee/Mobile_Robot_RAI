#!/bin/bash
# Extra EKF variants for odom_compare.py (no TF published, the main EKF stays in charge).
# Usage: ~/odom_tools/odom_compare_setup.sh start|stop|status   (needs bringup running)
#   /odometry/enc_old      encoder (twist cov forced to 4e-4, the pre-2026-10-20 value) + gated ICP + gyro
#   /odometry/noenc_gated  gated ICP + gyro, no encoder
#   /odometry/noenc_raw    ungated ICP + gyro, no encoder
source /opt/ros/jazzy/setup.bash
source ~/ired_ws/install/setup.bash
export ROS_DOMAIN_ID=101
PIDFILE=/tmp/odom_compare_setup.pid
EKF=~/ired_ws/src/ired_bringup/param/ekf.yaml

start() {
  python3 - "$EKF" <<'EOF'
import copy, sys, yaml
base = yaml.safe_load(open(sys.argv[1]))['ekf_filter_node']['ros__parameters']
icp_cfg = base['odom1_config']
variants = {
    'enc_old': {'odom0': '/odom_enc_old', 'odom1': '/odom_icp_gated'},
    'noenc_gated': {'odom0': '/odom_icp_gated', 'odom0_config': icp_cfg, 'odom1': None},
    'noenc_raw': {'odom0': '/odom_icp', 'odom0_config': icp_cfg, 'odom1': None},
}
for name, v in variants.items():
    p = copy.deepcopy(base)
    p['publish_tf'] = False
    for k, val in v.items():
        if val is None:
            for kk in [x for x in p if x.startswith(k)]:
                del p[kk]
        else:
            p[k] = val
    yaml.safe_dump({f'ekf_{name}': {'ros__parameters': p}}, open(f'/tmp/ekf_{name}.yaml', 'w'), sort_keys=False)
print('wrote /tmp/ekf_{enc_old,noenc_gated,noenc_raw}.yaml')
EOF
  cat > /tmp/odom_enc_old_relay.py <<'EOF'
# /odom with the old encoder twist covariance (4e-4 on vx, vy) -> /odom_enc_old
import rclpy
from nav_msgs.msg import Odometry
rclpy.init()
n = rclpy.create_node('odom_enc_old_relay')
pub = n.create_publisher(Odometry, '/odom_enc_old', 10)
def cb(m):
    c = list(m.twist.covariance)
    c[0] = c[7] = 4e-4
    m.twist.covariance = c
    pub.publish(m)
n.create_subscription(Odometry, '/odom', cb, 10)
rclpy.spin(n)
EOF
  setsid bash -c '
    python3 /tmp/odom_enc_old_relay.py &
    for v in enc_old noenc_gated noenc_raw; do
      ros2 run robot_localization ekf_node --ros-args -r __node:=ekf_$v -r odometry/filtered:=/odometry/$v --params-file /tmp/ekf_$v.yaml &
    done
    wait' > /tmp/odom_compare_setup.log 2>&1 < /dev/null &
  echo $! > "$PIDFILE"
  echo "started (pgid $(cat $PIDFILE)), log /tmp/odom_compare_setup.log"
}

stop() {
  if [ -f "$PIDFILE" ]; then
    PGID=$(cat "$PIDFILE")
    kill -INT -- "-$PGID" 2>/dev/null
    sleep 2
    kill -TERM -- "-$PGID" 2>/dev/null
    rm -f "$PIDFILE"
  fi
  echo "stopped"
}

case "$1" in
  start) start ;;
  stop) stop ;;
  status) [ -f "$PIDFILE" ] && kill -0 -- "-$(cat $PIDFILE)" 2>/dev/null && echo "running (pgid $(cat $PIDFILE))" || echo "not running" ;;
  *) echo "usage: $0 start|stop|status"; exit 1 ;;
esac
