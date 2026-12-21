#!/bin/bash
# Jalankan di terminal KEDUA saat simulasi sedang berjalan:  bash ~/ros2_ws/src/uts_lambo_sim_v6/tools/diagnose.sh
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
echo "ROS_DOMAIN_ID = '${ROS_DOMAIN_ID}'"
echo "--- node ---";   ros2 node list
echo "--- topic penting ---"; ros2 topic list | grep -E "cmd_vel|odom|scan|clock|tf$|joint_states"
echo "--- gz topic ---"; gz topic -l 2>/dev/null | grep -E "cmd_vel|odom|scan" 
echo "--- kamera ---"; timeout 4 ros2 topic hz /camera/image_raw --window 10 2>&1 | head -3; ls -la ~/uts_photos 2>/dev/null
echo "--- /odom (1 pesan) ---"; timeout 5 ros2 topic echo /odom --once --field pose.pose.position
echo "--- /cmd_vel (1 pesan) ---"; timeout 5 ros2 topic echo /cmd_vel --once
echo "--- peta di RViz ---"; ros2 topic info /arena_markers 2>&1 | head -3; ros2 topic info /waypoints 2>&1 | head -3
