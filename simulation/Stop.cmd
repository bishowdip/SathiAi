@echo off
rem Stops the simulation. Your sandbox keeps running.
docker exec ros2-docker-sandbox-ros-1 bash /home/ubuntu/sathi_ws/src/delivery_robot/run.sh stop
