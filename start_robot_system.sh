#!/bin/bash
# Full iPhone LiDAR SLAM + A* navigation system (ROS 2 Jazzy)
#
# Options (environment variables):
#   KEEP_MAP=1        keep the previous RTAB-Map database instead of starting a new map
#   NO_YOLO=1         do not start YOLO
#   NO_RVIZ=1         do not open RViz
#   MODE=EXPLORE      initial planner mode (EXPLORE | GOAL | RETURN | STOP)
#   GOAL_X / GOAL_Y   goal in map frame (metres), used in GOAL mode
#
# IMPORTANT: hold the phone upright and level, facing the direction you want
# to be "forward", BEFORE running this script. The start pose defines the map
# origin and which way is "up".

source /opt/ros/jazzy/setup.bash
source ~/sensorstream_driver/install/setup.bash

LOGDIR="$HOME/robot_logs"
mkdir -p "$LOGDIR"
MODE="${MODE:-EXPLORE}"
GOAL_X="${GOAL_X:-5.0}"
GOAL_Y="${GOAL_Y:-0.0}"
DB="$HOME/.ros/robot_rtabmap.db"

echo "=============================================="
echo "        IPHONE LIDAR SLAM + A* ROBOT"
echo "=============================================="

"$HOME/stop_robot_system.sh" quiet
sleep 2

if [ "${KEEP_MAP:-0}" = "1" ]; then
    DELETE_DB=""
    echo "Keeping previous map database."
else
    DELETE_DB="--delete_db_on_start"
fi

bg() {  # bg <logname> <command...>
    local name="$1"; shift
    nohup bash -c "source /opt/ros/jazzy/setup.bash; source ~/sensorstream_driver/install/setup.bash; $*" \
        > "$LOGDIR/$name.log" 2>&1 &
}

wait_topic() {  # wait_topic <topic> <seconds>
    for i in $(seq 1 "$2"); do
        if ros2 topic list 2>/dev/null | grep -qx "$1"; then return 0; fi
        sleep 1
    done
    return 1
}

echo "[1/7] SensorStream"
bg sensorstream "ros2 run sensorstream_driver sensorstream_node"
sleep 5

echo "[2/7] iPhone RGB + CameraInfo bridge"
bg iphone_bridge "python3 ~/iphone_bridge.py"
if wait_topic /color_image 30; then
    echo "      /color_image is up"
else
    echo "      WARNING: /color_image not found after 30 s. Check the iPhone app / USB / $LOGDIR/sensorstream.log"
fi

# Camera frame names (from your driver: colour = color_image, depth = depth_camera_link).
# Override with CAM_FRAME=... DEPTH_FRAME=... if your driver changes.
CAM_FRAME="${CAM_FRAME:-color_image}"
DEPTH_FRAME="${DEPTH_FRAME:-depth_camera_link}"
echo "[3/7] TF: base_link (x fwd, y left, z up) -> $CAM_FRAME (optical)"
bg static_tf "ros2 run tf2_ros static_transform_publisher --x 0 --y 0 --z 0 --roll -1.5707963 --pitch 0 --yaw -1.5707963 --frame-id base_link --child-frame-id $CAM_FRAME"
bg static_tf_depth "ros2 run tf2_ros static_transform_publisher --x 0 --y 0 --z 0 --roll 0 --pitch 0 --yaw 0 --frame-id $CAM_FRAME --child-frame-id $DEPTH_FRAME"
sleep 1

echo "[4/7] Point cloud"
if ros2 pkg executables 2>/dev/null | grep -q "point_cloud_xyzrgb"; then
    bg pointcloud "ros2 run point_cloud_xyzrgb point_cloud_xyzrgb"
else
    echo "      point_cloud_xyzrgb not found; assuming existing pipeline provides /pointcloud"
fi
sleep 2

echo "[5/7] RTAB-Map RGB-D SLAM (visual odometry + 2D/3D map)"
bg rtabmap "ros2 launch rtabmap_launch rtabmap.launch.py \
frame_id:=base_link \
rgb_topic:=/color_image \
depth_topic:=/depth_image \
camera_info_topic:=/camera_info \
subscribe_depth:=true \
subscribe_rgbd:=false \
visual_odometry:=true \
icp_odometry:=false \
rtabmap_viz:=false \
rviz:=false \
approx_sync:=true \
approx_sync_max_interval:=1.0 \
topic_queue_size:=30 \
sync_queue_size:=30 \
qos:=2 \
database_path:=$DB \
args:='$DELETE_DB \
--Grid/FromDepth true \
--Grid/3D false \
--Grid/CellSize 0.1 \
--Grid/RangeMax 4.0 \
--Grid/MaxObstacleHeight 0.4 \
--Grid/MaxGroundHeight 0.0 \
--Grid/NormalsSegmentation true \
--Grid/MaxGroundAngle 60 \
--Grid/NoiseFilteringRadius 0.2 \
--Grid/NoiseFilteringMinNeighbors 8 \
--RGBD/ProximityBySpace true \
--RGBD/LoopClosureReextractFeatures true'"
echo "      waiting for the map to start (move the phone slowly)..."
if wait_topic /rtabmap/map 40; then
    echo "      /rtabmap/map is up"
else
    echo "      WARNING: /rtabmap/map not yet visible. Check $LOGDIR/rtabmap.log"
fi

if [ "${NO_YOLO:-0}" != "1" ] && [ -f "$HOME/yolo_3d_node.py" ]; then
    echo "[6/7] YOLO 3D"
    bg yolo "source ~/yolo_env/bin/activate; python3 ~/yolo_3d_node.py"
else
    echo "[6/7] YOLO skipped"
fi
sleep 3

echo "[7/7] A* navigation (mode=$MODE)"
bg planner "python3 ~/a_star_navigation.py --ros-args \
-p mode:=$MODE \
-p goal_x:=$GOAL_X \
-p goal_y:=$GOAL_Y \
-p base_frame:=base_link \
-p map_frame:=map"
sleep 2

cat <<EOF

==============================================
 SYSTEM STARTED   (logs in $LOGDIR)
==============================================
 Map (2D)     : /rtabmap/map
 3D map       : /rtabmap/cloud_map
 YOLO markers : /yolo/markers
 Path         : /robot/planned_path     Trail: /robot/trail
 Direction    : /robot/direction  (FORWARD LEFT RIGHT TURN_AROUND STOP ARRIVED)
 Status       : /robot/status

 Walk the phone slowly. Then control it from another terminal:
   ~/robot_cmd.sh go chair   drive to the nearest chair (any YOLO class: bottle, person, tv ...)
   ~/robot_cmd.sh objects    what objects have been seen and how far
   ~/robot_cmd.sh watch      live direction + status
   ~/robot_cmd.sh return     come back to the start point
   ~/robot_cmd.sh explore    go forward again
   ~/robot_cmd.sh stop
   ~/robot_cmd.sh set_home   make the current spot the new home
 Or click "2D Goal Pose" in RViz to send it anywhere on the map.
==============================================
EOF

if [ "${NO_RVIZ:-0}" != "1" ]; then
    if [ -f "$HOME/robot_nav.rviz" ]; then RV="$HOME/robot_nav.rviz"; else RV="$HOME/robot_ai.rviz"; fi
    echo "Opening RViz ($RV) ... close it to leave the system running; use ~/stop_robot_system.sh to stop."
    rviz2 -d "$RV"
fi
