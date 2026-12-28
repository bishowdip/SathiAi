# Delivery robot simulation

A virtual version of our delivery robot, in ROS 2 Jazzy and Gazebo.

![Order, drive, unlock, home. Five times as fast](simulation.gif)

The film is a little older than the programs. They keep more distance from people now.

## Start it

1. Start the course's sandbox (`ros2-docker-sandbox`) in Docker Desktop.
2. Double-click `Start.cmd`. Your browser opens with Gazebo, the customer's phone and the shop side by side.
3. **Phone:** choose a door and tap *Order*.
4. **Shop:** when the parcel is in the box, press *Parcel is in. Go!*
5. **Phone:** when the robot is at the door, tap *Unlock the box*, take the parcel, then tap *Lock the box*.

`Demo.cmd` does a whole delivery by itself. `Stop.cmd` stops everything.

Under *Test the robot* on the shop page you can send a person across, or block the street.

## Parts of the robot

| Part | In the simulation | Topic |
| --- | --- | --- |
| RPLIDAR C1 | 500 points, 10 times a second, up to 12 m | `/scan` |
| 3 ultrasonic sensors | 30 degree beams, up to 4 m | `/sonar/left`, `/sonar/front`, `/sonar/right` |
| 4 infrared edge sensors | look down at the floor | `/edge/...` |
| 2 crash sensors | the two halves of the red bumper | `/bumper` |
| Camera | YOLO finds people in the picture | `/camera/image`, `/people` |
| Motion sensor (small blue board) | accelerometer and gyro, feels tilt and turning | `/imu` |
| Parcel box | servo lock and lid switch. People lift and close the lid by hand | `/box/unlock`, `/box/unlocked` |
| Base | two driven back wheels, two free front wheels | `/cmd_vel`, `/odom` |
| ESP32 | `virtual_esp32.py`, same rules as the real `rules.h` | `/board/status` |

**The sizes are guesses until we measure our real frame.** They are all in `delivery_robot/config/robot.yaml`.

## Programs (agents)

| Agent | File |
| --- | --- |
| Safety: the only one that may move the motors | `safety_node.py` |
| Driving: follows the way, goes round things, waits | `drive_node.py` |
| Place: where am I, am I sure? (with AMCL) | `place_node.py` |
| People: camera and lidar together | `people_node.py` |
| What walks, seen by the lidar alone | `movers.py`, used by `drive_node.py` |
| Route: cheapest way, another one if blocked | `route.py` |
| Delivery, Order and Box | `delivery_node.py` |
| Web pages | `web_node.py` |

Only in the simulation: `virtual_esp32.py`, `street_life.py` (man, car, customer), `survey.py`, `trials.py`.

## Many tries without Gazebo

`quick/street.py` drives whole orders with the same programs, but it calculates the street, the sensors and the
people itself. It needs no ROS and no Docker, and an order takes about a second instead of minutes:

```
pip install numpy opencv-python PyYAML
python3 simulation/quick/street.py            # the man of the simulation steps in front of the robot
python3 simulation/quick/street.py wild 100   # a man who walks where he likes, 100 orders
python3 simulation/quick/street.py nobody     # nobody there: it must not wait for anyone
```

Use it after each change of `drive_node`, `people_node` or `safety_node`. It can't show slipping wheels, real
pictures or a computer that is too slow, so try the change in Gazebo too.

`config/street.yaml` holds the street, doors and paths. After a change, run `python make_world.py`, then
draw a new map: `docker exec ros2-docker-sandbox-ros-1 bash /home/ubuntu/sathi_ws/src/delivery_robot/run.sh map`.

## Not like the real robot yet

- The wheels tell exactly how far they turned. The real motors have no encoders yet.
- The pages work only on this computer (`localhost`), not on a phone in the Wi-Fi.

Parts of this come from the group's earlier code in bishowdip/SathiAi (Apache-2.0). The YOLO model is AGPL-3.0:
see `delivery_robot/models/README.md`.
