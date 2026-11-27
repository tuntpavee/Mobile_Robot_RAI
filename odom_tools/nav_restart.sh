#!/bin/bash
# Restart Nav2 on a map, keeping AMCL's current pose. Usage: nav_restart.sh <map.yaml>
source /opt/ros/jazzy/setup.bash
source ~/ired_ws/install/setup.bash
export ROS_DOMAIN_ID=101
MAP=$1
ls -l ~/ired_ws/install/ired_navigation/share/ired_navigation/param/navigation.yaml | grep -q -- '->' || echo "WARN: param not symlinked, rebuild needed"
rm -f /tmp/amcl_pose_saved.yaml
timeout 15 python3 - <<'EOF'
# save map->base_footprint from TF in the /amcl_pose message layout
import time, rclpy, yaml
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
rclpy.init(); n = rclpy.create_node('pose_saver'); b = Buffer(); TransformListener(b, n)
end = time.time() + 8
while time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.2)
    if b.can_transform('map', 'base_footprint', Time()):
        t = b.lookup_transform('map', 'base_footprint', Time()).transform
        p = {'position': {'x': t.translation.x, 'y': t.translation.y, 'z': 0.0},
             'orientation': {'x': 0.0, 'y': 0.0, 'z': t.rotation.z, 'w': t.rotation.w}}
        yaml.safe_dump({'pose': {'pose': p}}, open('/tmp/amcl_pose_saved.yaml', 'w'))
        break
EOF
grep -q position /tmp/amcl_pose_saved.yaml && echo "saved amcl pose" || echo "WARN: no amcl pose saved"
# every running Nav2: the saved pid (gone after a reboot: /tmp is wiped) AND any other navigation launch,
# so pressing Nav2 start never leaves two stacks driving the robot (2026-11-16)
PIDS="$(cat /tmp/nav2.pid 2>/dev/null) $(pgrep -f "ros2 launch ired_navigation navigation.launch")"
echo "stopping Nav2: $PIDS"
for P in $PIDS; do kill -INT -- -$P 2>/dev/null || kill -INT $P 2>/dev/null; done
for i in $(seq 1 20); do ps -eo args | grep -q "[c]omponent_container_isolated" || break; sleep 1; done
if ps -eo args | grep -q "[c]omponent_container_isolated"; then
  echo "container still alive, TERM"
  for P in $PIDS; do kill -TERM -- -$P 2>/dev/null || kill -TERM $P 2>/dev/null; done
  pkill -TERM -f component_container_isolated; sleep 3
fi
setsid ros2 launch ired_navigation navigation.launch.xml map_path:=$MAP > /tmp/nav2.log 2>&1 < /dev/null &
echo $! > /tmp/nav2.pid
for i in $(seq 1 60); do [ "$(grep -c 'Managed nodes are active' /tmp/nav2.log)" -ge 2 ] && break; sleep 2; done
grep -c 'Managed nodes are active' /tmp/nav2.log
grep -E "ERROR|FATAL" /tmp/nav2.log | cut -c1-170 | head -5
if grep -q position /tmp/amcl_pose_saved.yaml; then
  python3 - <<'EOF'
import yaml, subprocess
d = yaml.safe_load(open('/tmp/amcl_pose_saved.yaml').read().split('---')[0])
p = d['pose']['pose']
msg = {'header': {'frame_id': 'map'}, 'pose': {'pose': p, 'covariance': [0.01 if i in (0, 7) else 0.005 if i == 35 else 0.0 for i in range(36)]}}
subprocess.run(['ros2', 'topic', 'pub', '--once', '-w', '1', '/initialpose', 'geometry_msgs/msg/PoseWithCovarianceStamped', yaml.safe_dump(msg, default_flow_style=True)], timeout=20)
print('re-published pose', p['position'])
EOF
fi
for n in controller_server velocity_smoother amcl; do echo "$n: $(timeout 5 ros2 lifecycle get /$n 2>&1 | head -1)"; done
echo "critics: $(timeout 5 ros2 param get /controller_server FollowPath.critics 2>&1 | tail -1)"
