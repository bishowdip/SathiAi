@echo off
rem A whole delivery by itself: orders, loads, unlocks and sends the robot home. Run Start.cmd first.
rem Another door:  Demo.cmd 3      All doors:  Demo.cmd 1,2,3
docker exec ros2-docker-sandbox-ros-1 bash /home/ubuntu/sathi_ws/src/delivery_robot/run.sh demo "%*"
pause
