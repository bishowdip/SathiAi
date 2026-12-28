#!/bin/bash
# Runs inside the ROS 2 sandbox. Start.cmd, Demo.cmd and Stop.cmd call it: run.sh start | demo | stop | map
WS=/home/ubuntu/sathi_ws
NEED="ros-jazzy-nav2-amcl ros-jazzy-nav2-map-server ros-jazzy-nav2-lifecycle-manager ros-jazzy-slam-toolbox"
LAUNCH="bin/ros2 launch delivery_robot sim.launch.py"

family() {      # a program and everything it started
  echo "$1"; local kid; for kid in $(pgrep -P "$1"); do family "$kid"; done
}

ours() {        # Gazebo programs that were started from this project's workspace, not from other lessons
  for p in $(pgrep -f "gz sim"); do
    tr '\0' '\n' < "/proc/$p/environ" 2>/dev/null | grep -q "^AMENT_PREFIX_PATH=.*$WS/install/delivery_robot" && echo "$p"
  done
}

stop() {        # only this project's own simulation
  all=$(for p in $(pgrep -f "$LAUNCH"); do family "$p"; done; ours)
  for p in $(pgrep -f "$LAUNCH"); do
    kill -TERM "$p"
    for _ in $(seq 8); do kill -0 "$p" 2>/dev/null || break; sleep 1; done
  done
  [ -n "$all" ] && kill -KILL $all 2>/dev/null
  pkill -KILL -f "$WS/install/delivery_robot"
  return 0
}

ready() { source /opt/ros/jazzy/setup.bash; source "$WS/install/setup.bash"; export DISPLAY=${DISPLAY:-:20}; }

case "$1" in
stop) stop; echo "The simulation is stopped." ;;
start|map)
  if ! dpkg -s $NEED >/dev/null 2>&1; then
    echo "Adding the map programs to the sandbox. Only the first time."
    sudo apt-get update >/dev/null && sudo DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends $NEED \
      || { echo "That did not work. Is there internet?"; exit 1; }
  fi
  stop
  cd "$WS" || exit 1
  source /opt/ros/jazzy/setup.bash
  colcon build --base-paths "$WS/src" --packages-select delivery_robot > /tmp/sathi_build.log 2>&1 \
    || { tail -30 /tmp/sathi_build.log; echo "The programs could not be built."; exit 1; }
  ready
  if [ "$1" = map ]; then
    setsid nohup ros2 launch delivery_robot sim.launch.py mapping:=true > /tmp/sathi.log 2>&1 < /dev/null &
    sleep 12; echo "The robot drives round for 4 minutes to draw the map."
    ros2 run delivery_robot survey --ros-args -p use_sim_time:=true
    sleep 4; ros2 run nav2_map_server map_saver_cli -f "$WS/src/delivery_robot/maps/street" --ros-args -p use_sim_time:=true
    stop; exit
  fi
  setsid nohup ros2 launch delivery_robot sim.launch.py "${@:2}" > /tmp/sathi.log 2>&1 < /dev/null &
  for _ in $(seq 60); do
    curl -s localhost:6081/api/state | grep -q '"place": \[' && { echo "Ready."; exit 0; }
    sleep 1
  done
  tail -30 /tmp/sathi.log; echo "The simulation did not start."; exit 1 ;;
demo)
  ready; exec ros2 run delivery_robot trials --ros-args -p use_sim_time:=true -p "doors:='${2:-2}'" ;;
esac
