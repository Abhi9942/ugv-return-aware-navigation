#!/bin/bash
# Installs the robot system into your home folder (~/). Run from inside this folder: bash install.sh
cd "$(dirname "$0")"
for f in a_star_navigation.py start_robot_system.sh stop_robot_system.sh robot_cmd.sh robot_nav.rviz README.txt; do
    sed 's/\r$//' "$f" > "$HOME/$f"      # copy + fix Windows line endings
done
chmod +x "$HOME"/a_star_navigation.py "$HOME"/start_robot_system.sh "$HOME"/stop_robot_system.sh "$HOME"/robot_cmd.sh

echo "Installed to $HOME"
[ -f /opt/ros/jazzy/setup.bash ] || echo "WARNING: ROS 2 Jazzy not found at /opt/ros/jazzy"
for f in iphone_bridge.py yolo_3d_node.py; do
    [ -f "$HOME/$f" ] || echo "WARNING: $HOME/$f is missing (needed from your old setup)"
done
echo
echo "Start everything with:   ~/start_robot_system.sh"
