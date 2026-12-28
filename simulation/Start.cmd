@echo off
rem Starts the delivery robot simulation and opens it in the browser. Double-click it.
set BOX=ros2-docker-sandbox-ros-1
docker start %BOX% >nul 2>&1 || (echo Please start Docker Desktop first, then try again. & pause & exit /b 1)
echo Starting the simulation. This takes about a minute.
docker exec %BOX% mkdir -p /home/ubuntu/sathi_ws/src
tar -C "%~dp0." --exclude=__pycache__ -cf - delivery_robot | docker exec -i %BOX% tar -C /home/ubuntu/sathi_ws/src -xf -
docker exec %BOX% bash /home/ubuntu/sathi_ws/src/delivery_robot/run.sh start || (pause & exit /b 1)
start "" http://localhost:6081
