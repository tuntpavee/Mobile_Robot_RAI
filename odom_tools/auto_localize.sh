#!/bin/bash
# Hands-free AMCL localization on the loaded map (no motion):
# 1) AMCL global localization + no-motion updates, 2) local scan-to-map refine, 3) publish /initialpose.
source /opt/ros/jazzy/setup.bash; source ~/ired_ws/install/setup.bash; export ROS_DOMAIN_ID=101
cd ~/odom_tools
timeout 60 python3 amcl_global.py 40 2>&1 | grep -v "terminate called\|core" | tail -2
timeout 30 python3 scan_match_check.py 2>&1 | grep "scan points"
python3 refine_pose.py --publish
sleep 2
timeout 30 python3 scan_match_check.py 2>&1 | grep -E "pose|scan points"
echo "check: >65% of scan points on walls = good lock"
