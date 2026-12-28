#!/bin/bash
# robot.sh runs this inside the container: inside.sh esp32, lidar, map or start
set -eo pipefail
TX2=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
WORK=${WORK:-/tmp/work}
LOG=$SATHI_CONFIG/log.txt

if [ "$1" = esp32 ]; then exec python3 "$TX2/sathi_link.py"; fi

for setup in /opt/ros/humble/setup.bash /opt/lidar/install/setup.bash; do
  if [ -e "$setup" ]; then . "$setup"; fi
done
if [ "$1" = lidar ]; then
  LIDAR=$(python3 "$TX2/find_ports.py" --lidar 2>&1) || { echo "STOP: $LIDAR"; exit 1; }
  export ROS_LOG_DIR=$WORK/ros PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1
  export RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTRTPS_DEFAULT_PROFILES_FILE=$TX2/fastdds.xml
  # The same settings as in robot.launch.py
  /opt/lidar/install/sllidar_ros2/lib/sllidar_ros2/sllidar_node --ros-args \
    -p channel_type:=serial -p serial_port:="$LIDAR" -p serial_baudrate:=460800 -p frame_id:=laser_frame \
    -p inverted:=false -p angle_compensate:=true -p scan_mode:=Standard > "$LOG" 2>&1 &
  DRIVER=$!
  trap 'kill -INT $DRIVER 2>/dev/null; wait $DRIVER 2>/dev/null || true' EXIT     # so that it stops turning
  python3 "$TX2/lidar_view.py"
  exit
fi
# The same programs as in the simulation. Built at each start, so an update always counts
mkdir -p "$WORK"
cd "$WORK"
colcon --log-base log build --base-paths "$TX2/../../simulation/delivery_robot" > "$LOG" 2>&1 || {
  cat "$LOG"; exit 1; }
. install/setup.bash
export ROS_LOG_DIR=$WORK/ros PYTHONUNBUFFERED=1 PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=$TX2:$PYTHONPATH
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTRTPS_DEFAULT_PROFILES_FILE=$TX2/fastdds.xml

if [ -z "$PORTS" ]; then PORTS=$(python3 "$TX2/find_ports.py" 2>&1) || { echo "STOP: $PORTS" | tee -a "$LOG"; exit 1; }; fi
read -r ESP32 LIDAR <<< "$PORTS"
OPTIONS=(esp32:="$ESP32")
if [ -n "$LIDAR" ]; then OPTIONS+=(lidar:="$LIDAR"); fi

if [ "$1" = map ]; then
  # setsid: Ctrl+C is for teach.py only. env: without it, a program in the background ignores SIGINT
  setsid env --default-signal=INT ros2 launch "$TX2/robot.launch.py" mapping:=true "${OPTIONS[@]}" >> "$LOG" 2>&1 &
  RUNNING=$!
  trap 'kill -INT $RUNNING 2>/dev/null; wait $RUNNING 2>/dev/null || true' EXIT
  python3 "$TX2/teach.py"
else
  exec ros2 launch "$TX2/robot.launch.py" "${OPTIONS[@]}" >> "$LOG" 2>&1
fi
