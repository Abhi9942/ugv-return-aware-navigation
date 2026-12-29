#!/bin/bash
# Stop every process started by start_robot_system.sh
[ "$1" = "quiet" ] || echo "Stopping full robot system..."

for p in a_star_navigation.py yolo_3d_node.py iphone_bridge.py point_cloud_xyzrgb \
         static_transform_publisher rtabmap rgbd_odometry rgbd_sync rtabmap.launch.py \
         sensorstream_node rviz2; do
    pkill -f "$p" 2>/dev/null || true
done
sleep 1
for p in rtabmap rgbd_odometry sensorstream_node; do
    pkill -9 -f "$p" 2>/dev/null || true
done

[ "$1" = "quiet" ] || echo "All robot processes stopped."
exit 0
