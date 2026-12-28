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

**Nothing of the last four has run on the real boards yet.** No wire of the guides has been tried.

## What the simulation has shown

In Gazebo on 28 December 2026, one drive to each door. The driving program has been repaired since then, so these drives must be repeated:

| | Door 1 | Door 2 | Door 3 |
| --- | --- | --- | --- |
| Distance from the door's mark | 10.0 cm | 4.6 cm | 1.0 cm |
| Time there | 79 s | 137 s | 180 s |

- The nearest it came to a walking person was 63 cm, and to the car 87 cm
- On a later drive to door 2 it was once still moving with the person 5 cm away. **The cause is found and repaired**, and tried in
  100 orders on the [quick street](simulation/README.md#many-tries-without-gazebo), but not in Gazebo yet. See [the open problems](esp32-tx2/TX2-HANDOFF.md#open-problems)
- A wrong link, unlocking while driving and unlocking a second time were all refused
- With one street blocked, it took the other one. When nobody came to the door, it drove home
- When the lid was opened on the way, it stopped and asked for help

These are single tries. The plan asks for about 20 of each, so those pieces are not finished.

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
| `people-and-crossing` | Wait for people, and cross only when it is free | The 5 cm fault is repaired by bishowdip, in `bishowdip`. Next: 20 tries in Gazebo | Arbaz, in `arbaz` |
| `delivery-manager` | A whole delivery, there and back | Works in the simulation | Arbaz, in `arbaz` |
| `base-and-power` | Base, motors, battery and red button | Needs the missing parts | Arbaz, in `arbaz` |
| `real-map` | Map a real corridor | Needs `tx2-setup` and `base-and-power` | bishowdip, in `bishowdip` |
| `real-deliveries` | The tests with the real robot | Needs all of the above | Both, in `arbaz` |
| `report` | The group's report | Can start now | |

## Questions to settle first

They are in [section 10 of the plan](delivery-robot.md#10-decide-first). The first two hold up everything else:

- Does the whole group want this project?
- Does the lecturer accept the topic?
