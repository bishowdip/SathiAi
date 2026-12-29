# Progress

Updated: 28 December 2026

Change this page in the same pull request as your work, so that it always tells the truth.

## Finished

- Research: how Yandex's delivery robots work, and what a small one can take from them
- [The plan](delivery-robot.md): what we build, the parts, the tests and the order of work
- The Jetson TX2 is set up. It runs JetPack 4.3, sees its own small camera, and answers over the network
- ROS 2 Humble runs on it, and the RPLIDAR C1 works. All the robot's programs start there too, so far with a [pretend ESP32](esp32-tx2/TX2-HANDOFF.md#what-is-tested)
- Its camera [looks for people](esp32-tx2/TX2-HANDOFF.md#how-the-camera-finds-people), and the driving program gets to know where they stand. It saves no picture
- The whole delivery runs [in the simulation](simulation/README.md), there and back, for each of the three doors
- The box opens from the phone that ordered, and only at the door
- [The ESP32's program and its link to the TX2](esp32-tx2/README.md) pass 40 tests on a pretend board.
  New: wheel encoders, at most 0.3 m/s for each wheel, and a stop when a wheel is stuck
- Wiring guides [with pictures](wiring-guide/README.md) and [in 3D](wiring-3d/index.html), in Nepali

**On the real ESP32, only the blue light and the two crash sensors are tested.** The infrared sensors stayed dark in a first try, and the cause isn't known. No other wire of the guides has been tried.

## What the simulation has shown

In Gazebo in the night to 29 December 2026, with bishowdip's repaired driving program (commit 2e4ff4e). 17 orders set off, and all were delivered and came home:

| | Door 1 | Door 2 | Door 3 |
| --- | --- | --- | --- |
| Orders | 3 | 11 | 3 |
| Distance from the door's mark | 5.4 to 9.0 cm | 3.1 to 6.6 cm | 2.5 to 3.1 cm |
| Time there | 79 s | 137 to 158 s | 168 to 215 s |

- The nearest it came to a walking person was 53 cm, and to the car 86 cm
- In 3 of the orders to door 2, the camera's search for people was switched off. It still kept 63 cm or more
- With an older program it was once still moving with the person 5 cm away. **The cause is found and repaired**, and tried in
  100 orders on the [quick street](simulation/README.md#many-tries-without-gazebo) and in these 17. See [the open problems](esp32-tx2/TX2-HANDOFF.md#open-problems)
- 3 more orders never set off: the test program found no parcel in the box after 3 seconds. It now waits up to 15 seconds, but that has not been run yet
- In 10 of the 17 we also looked at the lock: a wrong link, unlocking while driving and unlocking a second time were refused each time
- With one street blocked, it took the other one. When nobody came to the door, it drove home
- When the lid was opened on the way, it stopped and asked for help

The last two points were single tries with an older program. The plan asks for about 20 of each, so those pieces are not finished.

## What comes next

The plan says for each piece [when it is finished](delivery-robot.md#7-order-of-work-one-branch-for-each-piece).
Write your name in the last column when you take one.

| Branch | Work | State | Who |
| --- | --- | --- | --- |
| `street-world` | A simulated street with a shop, doors, a crossing and people | Works in the simulation | Arbaz, in `arbaz` |
| `parcel-box` | Box, lock, lid switch, and unlocking from the phone | Works in the simulation. Next: the real box | Arbaz, in `arbaz` |
| `order-page` | Pages for customer, sender and operator | Works on the simulation's own computer. Next: open it from a real phone | Arbaz, in `arbaz` |
| `esp32-program` | The real ESP32's program | On the real board, the blue light and both crash sensors work. Next: the motion sensor | Arbaz, in `arbaz` |
| `tx2-setup` | ROS 2 Humble on the TX2 in its present Docker (18.09.7), then the LiDAR | Works on the TX2: ROS 2, the lidar, the camera and all small tests. Next: [the real ESP32](esp32-tx2/TX2-HANDOFF.md#what-is-left-to-do-on-the-tx2) on its USB port | bishowdip, in `bishowdip` |
| `map-and-place` | Make the map, and find the robot's place on it | Works in the simulation. Next: measure 20 places | Arbaz, in `arbaz` |
| `route-and-drive` | Choose the way, and drive along it | Works in the simulation. Next: 20 drives | Arbaz, in `arbaz` |
| `people-and-crossing` | Wait for people, and cross only when it is free | The 5 cm fault is repaired by bishowdip, in `bishowdip`. 17 orders in Gazebo went well. Next: the rest of the 20, and people who walk in other ways | Arbaz, in `arbaz` |
| `delivery-manager` | A whole delivery, there and back | Works in the simulation | Arbaz, in `arbaz` |
| `base-and-power` | Base, motors, battery and red button | Needs the missing parts | Arbaz, in `arbaz` |
| `real-map` | Map a real corridor | Needs `tx2-setup` and `base-and-power` | bishowdip, in `bishowdip` |
| `real-deliveries` | The tests with the real robot | Needs all of the above | Both, in `arbaz` |
| `report` | The group's report | Can start now | |

## Questions to settle first

They are in [section 10 of the plan](delivery-robot.md#10-decide-first). The first two hold up everything else:

- Does the whole group want this project?
- Does the lecturer accept the topic?
