IPHONE LIDAR SLAM + AUTONOMOUS A* NAVIGATION (ROS 2 Jazzy)  -  hand-carried test mode
====================================================================================

What it does
  iPhone RGB-D (SensorStream) -> RTAB-Map visual SLAM -> 3D map + 2D occupancy map
  YOLO 3D                      -> objects with distances (/yolo/markers)
  A* planner                   -> /robot/direction  FORWARD / LEFT / RIGHT / TURN_AROUND / STOP / ARRIVED
                                  /robot/planned_path, /robot/trail, /robot/home, /robot/status
  Return-to-start              -> A* back to home; falls back to retracing your trail.
  No GPS: position comes from visual odometry + loop closure on the map.

GO TO AN OBJECT (new)
  ~/robot_cmd.sh go chair      "chair" can be any YOLO class: bottle, person, tv, laptop, cell phone ...
  ~/robot_cmd.sh objects       list remembered objects + distance
  How it works: every YOLO detection (with its 3D position from the depth camera) is
  converted to the map frame and stored. An object counts once it was seen in 2+ frames.
  GO <object>: if several of that class are known, A* is run to each and the one with the
  SHORTEST WALKING PATH (not straight-line distance) is chosen; it sticks with that choice
  unless another is 20% shorter. The goal is a point 0.8 m in front of the object, kept
  clear of obstacles. When you are there: direction = ARRIVED.
  If the object has not been seen yet, the planner explores forward (steering around
  obstacles) and switches to it the moment YOLO spots it - status says "searching for ...".
  People/animals are forgotten after 5 s (they move); static objects after 15 min.
  Objects farther than 6 m are ignored (depth gets unreliable). They show in RViz as
  orange balls with labels ("Remembered Objects").
  If a class is never matched, run:  grep "YOLO marker sample" ~/robot_logs/planner.log
  and check the label/frame of the markers - the parser reads the label from the marker
  text or namespace.

Install (WSL2 Ubuntu / Linux terminal)
  cp a_star_navigation.py start_robot_system.sh stop_robot_system.sh robot_cmd.sh robot_nav.rviz ~/
  chmod +x ~/a_star_navigation.py ~/*.sh
  (iphone_bridge.py and yolo_3d_node.py stay where they already are, in ~/)

Run
  1. Open the iPhone SensorStream app and start streaming.
  2. Hold the phone UPRIGHT and LEVEL, facing the way you want "forward" to be.
     (Start pose = map origin, and defines which way is up.)
  3. ~/start_robot_system.sh
  4. Walk/hand-carry the phone SLOWLY (walking pace or slower, no fast pans,
     aim at textured surfaces, not blank walls/glass; keep 0.3 m - 4 m from things).
  5. Second terminal:
        ~/robot_cmd.sh watch        live direction
        ~/robot_cmd.sh return       guide you back to the start point
        ~/robot_cmd.sh explore      forward exploring again (default)
        ~/robot_cmd.sh set_home     make this spot the new home
        ~/robot_cmd.sh stop
     RViz: "2D Goal Pose" button sends the planner to any point on the map.
  Stop: ~/stop_robot_system.sh

Options:  KEEP_MAP=1 ~/start_robot_system.sh      reuse the previous map
          NO_YOLO=1 / NO_RVIZ=1                   skip those
          MODE=GOAL GOAL_X=5.0 GOAL_Y=0.0 ...     start in goal mode (map frame, metres,
                                                  +x = direction phone faced at start, +y = left)
          Each run starts a NEW map by default (old database is deleted).

How the directions are produced
  The planner reads the phone pose from TF (map -> base_link), plans on the map with
  A* (obstacles inflated 0.30 m, unknown space allowed but costlier), looks 0.6 m down
  the path and compares it with the direction the phone is facing:
  within 20 deg = FORWARD, left/right otherwise, >140 deg = TURN_AROUND.
  STOP if an obstacle is <0.5 m straight ahead or no safe path exists
  (then slowly rotate the phone to scan more of the scene).

Important fixes versus the previous version
  - Robot frame is now base_link (x fwd, z up) + a static transform to the camera's
    optical frame. Before, the 2D map was built in the wrong plane.
  - Robot pose comes from TF, not "grid centre". Directions are relative to heading.
  - Unknown space no longer blocks planning (it did, so nothing could be planned).
  - Home position, return mode, breadcrumb trail, goal from RViz, mode topic.
  - Ceiling is ignored (Grid/MaxObstacleHeight 0.4 m above the phone), floor is ground.
  - New map each run; stop script now also kills RTAB-Map / odometry / rviz.
  - Planner works on a cropped window, so it stays fast as the map grows.

Troubleshooting
  "waiting for TF map->base_link": RTAB-Map has no odometry yet. See ~/robot_logs/rtabmap.log.
      Point at a textured scene, move slowly. If the log says a frame doesn't exist, the
      depth image may use a different frame_id than the colour image: add
      ros2 run tf2_ros static_transform_publisher --frame-id <rgb frame> --child-frame-id <depth frame>
  Map looks tilted / floor shows up as obstacle: you started with the phone tilted. Restart
      holding it level. Tune --Grid/MaxGroundHeight and --Grid/MaxObstacleHeight in
      start_robot_system.sh (heights are relative to the PHONE, floor is about -1.2 m).
  Odometry keeps getting lost: slower motion, more light, avoid blank walls.
  Left/right reversed: your bridge may publish a mirrored/rotated image; change the
      --roll/--pitch/--yaw of the static transform in start_robot_system.sh.
  Check:  ros2 run tf2_ros tf2_echo map base_link     ros2 topic hz /rtabmap/map

Limits (honest)
  Visual-inertial-free odometry drifts over long distances; loop closure corrects it when
  you revisit seen places. iPhone LiDAR range is ~5 m, so the map only grows where you point it.
  The planner outputs high-level commands only. For a real vehicle, add a motor controller
  (set -p publish_cmd_vel:=true to also get /cmd_vel) with its own emergency stop and
  collision checking.
