#!/bin/bash
# The one command for the real robot. Run it on the TX2:
#
#   ./robot.sh install   once: put ROS 2 and the lidar's driver into a Docker image (about 2 GB)
#   ./robot.sh esp32     try the ESP32 alone, with the keyboard
#   ./robot.sh lidar     try the lidar alone, with a picture in the browser
#   ./robot.sh camera    try the camera, and see whether it finds people
#   ./robot.sh map       once for each place: drive by hand, draw the map, mark the doors
#   ./robot.sh start     drive orders
#   ./robot.sh stop      stop everything
#   ./robot.sh log       see what it does. Ctrl+C only leaves the view
#
# The robot's sizes, its map and the shop's key are in ~/sathi, so an update never touches them.
# Nothing here changes the TX2's own system.
set -euo pipefail

CODE=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
DATA=$HOME/sathi
IMAGE=sathi-robot:1
BASE=ros:humble-ros-core-jammy
PORT=6081
PICTURES=6082       # here the container waits for the camera's pictures. Only the TX2 itself can reach it

if docker info >/dev/null 2>&1; then DOCKER=(docker); else DOCKER=(sudo docker); fi

say() { printf '\n%s\n' "$*"; }
fail() { printf '\nSTOP: %s\n' "$*" >&2; exit 1; }

# Docker 18.09 doesn't know some new system calls of Ubuntu 22.04 and answers them wrongly.
# Then programs in the container can't even start a thread. seccomp=unconfined lets the
# calls through to Linux itself, which answers them rightly. So Docker needs no update.
OLD_DOCKER=(--security-opt seccomp=unconfined)

install() {
  local free
  free=$(df --output=avail -BG "$("${DOCKER[@]}" info --format '{{.DockerRootDir}}')" 2>/dev/null | tail -1 | tr -dc 0-9) || true
  [ "${free:-99}" -ge 8 ] || fail "Only $free GB are free. It needs 8 while installing."
  say "1 of 4: downloading ROS 2 Humble"
  "${DOCKER[@]}" pull "$BASE"
  say "2 of 4: can this TX2 run it?"
  "${DOCKER[@]}" run --rm "${OLD_DOCKER[@]}" "$BASE" python3 -c \
    'import threading; t = threading.Thread(target=print, args=("Yes, it runs.",)); t.start(); t.join()' \
    || fail "ROS 2 Humble does not run here. Send a photo of the lines above."
  say "3 of 4: installing. This takes 10 to 40 minutes"
  "${DOCKER[@]}" rm -f sathi-install >/dev/null 2>&1 || true
  "${DOCKER[@]}" run --name sathi-install --network host "${OLD_DOCKER[@]}" \
    -v "$CODE/esp32-tx2/tx2:/sathi:ro" "$BASE" bash /sathi/install_inside.sh \
    || fail "The installing broke off. Check the internet, then run it again."
  say "4 of 4: saving. This takes a few minutes"
  "${DOCKER[@]}" commit sathi-install "$IMAGE" >/dev/null
  "${DOCKER[@]}" rm sathi-install >/dev/null
  data
  say "Ready. Next: measure the robot and write its sizes into $DATA/robot.yaml"
}

data() {
  mkdir -p "$DATA"
  [ -e "$DATA/robot.yaml" ] || cp "$CODE/esp32-tx2/tx2/config/robot.yaml" "$DATA/"
  if [ ! -e "$DATA/shop_key" ]; then
    (umask 077; echo "SATHI_SHOP_KEY=$(head -c 12 /dev/urandom | od -An -tx1 | tr -d ' \n')" > "$DATA/shop_key")
  fi
}

# inside MORE_DOCKER_OPTIONS... -- WHAT...
# To stop, all programs get the same signal as from Ctrl+C (SIGINT). Only then does the lidar's driver
# switch its motor off. tini passes the signal on. Docker's own --init is the same program, but
# Docker 18.09 puts it into /dev, and there -v /dev:/dev hides it.
inside() {
  local options=()
  while [ "$1" != -- ]; do options+=("$1"); shift; done
  shift
  "${DOCKER[@]}" run --rm --name sathi --network host "${OLD_DOCKER[@]}" --stop-signal SIGINT \
    --user "$(id -u):$(id -g)" --group-add "$(getent group dialout | cut -d: -f3)" \
    -v /dev:/dev --device-cgroup-rule 'c 188:* rmw' --device-cgroup-rule 'c 166:* rmw' \
    -v "$CODE:/code:ro" -v "$DATA:/data" --env-file "$DATA/shop_key" -e SATHI_CONFIG=/data -e HOME=/tmp \
    "${options[@]}" "$IMAGE" tini -g -- bash /code/esp32-tx2/tx2/inside.sh "$@"
}

# NVIDIA's camera program needs the TX2's own libraries, so it runs outside the container. The camera is on
# only while a program inside takes its pictures. When none did for 2 minutes, this ends too.
camera_on() {
  setsid "${BASH_SOURCE[0]}" pictures </dev/null >/dev/null 2>&1 &
}

has_camera() { [ -e /dev/video0 ] && command -v gst-launch-1.0 >/dev/null; }

pictures() {
  exec 9<"$DATA"
  flock -n 9 || return 0        # it runs already
  local idle=0
  while [ $idle -lt 60 ]; do
    idle=$((idle + 1))
    if (: </dev/tcp/127.0.0.1/$PICTURES) 2>/dev/null; then
      idle=0
      # 640 x 360 as in camera.py, 3 a second. Always the newest one. It starts again if the camera hangs
      gst-launch-1.0 nvarguscamerasrc ! 'video/x-raw(memory:NVMM),width=1280,height=720,framerate=30/1' \
        ! nvvidconv ! video/x-raw,width=640,height=360,format=BGRx ! videorate drop-only=true \
        ! video/x-raw,framerate=3/1 ! queue leaky=downstream max-size-buffers=1 ! watchdog timeout=5000 \
        ! tcpclientsink host=127.0.0.1 port=$PICTURES sync=false >"$DATA/camera.txt" 2>&1 || true
    fi
    sleep 2
  done
}

ready() {
  "${DOCKER[@]}" image inspect "$IMAGE" >/dev/null 2>&1 || fail "First run: ./robot.sh install"
  [ -z "$("${DOCKER[@]}" ps -q -f name='^/sathi$')" ] || fail "It runs already. To end it: ./robot.sh stop"
  data
}

start() {
  ready
  [ -e "$DATA/map.yaml" ] && [ -e "$DATA/street.yaml" ] || fail "There is no map yet. First run: ./robot.sh map"
  if has_camera; then
    inside -d -e CAMERA=yes -- start >/dev/null
    camera_on
  else
    inside -d -- start >/dev/null
  fi
  printf '\nStarting. The robot must stand at its home, looking the same way as when you made the map.\n'
  local i address key
  for i in $(seq 60); do
    if curl -s -o /dev/null "http://localhost:$PORT/order"; then
      address=$(hostname -I | cut -d' ' -f1)
      key=$(cut -d= -f2 "$DATA/shop_key")
      say "It runs. Open these on a phone in the same Wi-Fi:"
      echo "  Order:            http://$address:$PORT/order"
      echo "  Shop (keep secret): http://$address:$PORT/shop?key=$key"
      return
    fi
    [ -n "$("${DOCKER[@]}" ps -q -f name='^/sathi$')" ] || break
    sleep 1
  done
  tail -n 15 "$DATA/log.txt" 2>/dev/null || true
  fail "It did not start. The last lines above say why."
}

case "${1:-}" in
  install) install ;;
  esp32) ready; inside -it -- esp32 ;;
  lidar)
    ready
    say "Open http://$(hostname -I | cut -d' ' -f1):$PORT in a browser in the same Wi-Fi. Ctrl+C ends it."
    inside $([ -t 0 ] && echo -it) -- lidar ;;
  camera)
    ready
    has_camera || fail "This computer has no camera of the TX2's kind."
    key=$(head -c 6 /dev/urandom | od -An -tx1 | tr -d ' \n')
    say "Open http://$(hostname -I | cut -d' ' -f1):$PORT/$key/ in a browser in the same Wi-Fi. Ctrl+C ends it."
    camera_on
    inside $([ -t 0 ] && echo -it) -- camera "$key" ;;
  map) ready; inside -it -- map ;;
  start) start ;;
  stop) "${DOCKER[@]}" stop -t 10 sathi >/dev/null 2>&1 && echo "Stopped." || echo "It was not running." ;;
  log) tail -n 40 -f "$DATA/log.txt" ;;
  pictures) pictures ;;     # only for camera_on
  *) sed -n '2,14s/^# \{0,1\}//p' "${BASH_SOURCE[0]}" ;;
esac
