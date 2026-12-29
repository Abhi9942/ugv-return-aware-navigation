#!/bin/bash
# Control the robot from a second terminal.
#   ./robot_cmd.sh go chair        drive to the nearest detected chair (searches if not seen yet)
#   ./robot_cmd.sh objects         list objects seen so far and their distance
#   ./robot_cmd.sh explore | return | stop | goal | set_home | watch | status
source /opt/ros/jazzy/setup.bash
CMD="${1,,}"; shift
case "$CMD" in
  go|find|goto)
      [ -z "$*" ] && { echo "usage: $0 go <object>   e.g. $0 go bottle"; exit 1; }
      M="GO $*" ;;
  objects)  exec timeout 5 ros2 topic echo /robot/object_list --once --field data ;;
  explore)  M=EXPLORE ;;
  return|home|back) M=RETURN ;;
  stop)     M=STOP ;;
  goal)     M=GOAL ;;
  set_home|home_reset) M=HOME_RESET ;;
  watch)    exec ros2 topic echo /robot/status --field data ;;
  status)   exec ros2 topic echo /robot/status ;;
  *) echo "usage: $0 go <object>|objects|explore|return|stop|goal|set_home|watch|status"; exit 1 ;;
esac
ros2 topic pub --once -w 1 /robot/mode std_msgs/msg/String "{data: $M}"
