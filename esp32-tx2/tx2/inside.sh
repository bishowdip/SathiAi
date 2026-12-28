#!/bin/bash
# robot.sh runs this inside the container: inside.sh esp32, map or start
set -eo pipefail
TX2=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
WORK=${WORK:-/tmp/work}
LOG=$SATHI_CONFIG/log.txt

if [ "$1" = esp32 ]; then exec python3 "$TX2/sathi_link.py"; fi

for setup in /opt/ros/humble/setup.bash /opt/lidar/install/setup.bash; do
  if [ -e "$setup" ]; then . "$setup"; fi
done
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
  # setsid: Ctrl+C is for teach.py only
  setsid ros2 launch "$TX2/robot.launch.py" mapping:=true "${OPTIONS[@]}" >> "$LOG" 2>&1 &
  RUNNING=$!
  trap 'kill -INT $RUNNING 2>/dev/null; wait $RUNNING 2>/dev/null || true' EXIT
  python3 "$TX2/teach.py"
else
  exec ros2 launch "$TX2/robot.launch.py" "${OPTIONS[@]}" >> "$LOG" 2>&1
fi
