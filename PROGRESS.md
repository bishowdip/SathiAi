# Progress

Updated: 28 December 2026

Change this page in the same pull request as your work, so that it always tells the truth.

## Finished

- Research: how Yandex's delivery robots work, and what a small one can take from them
- [The plan](delivery-robot.md): what we build, the parts, the tests and the order of work
- The Jetson TX2 is set up. It runs JetPack 4.3, sees its own small camera, and answers over the network

## What comes next

The plan says for each piece [when it is finished](delivery-robot.md#7-order-of-work-one-branch-for-each-piece).
Write your name in the last column when you take one.

| Branch | Work | State | Who |
| --- | --- | --- | --- |
| `street-world` | A simulated street with a shop, doors, a crossing and people | Can start now | |
| `parcel-box` | Box, lock, lid switch and PIN | Can start now | |
| `order-page` | Pages for customer, sender and operator | Can start now | |
| `esp32-program` | The real ESP32's program | Can start now | |
| `tx2-setup` | A newer Docker and ROS 2 Humble on the TX2, then the LiDAR | Begun | |
| `map-and-place` | Make the map, and find the robot's place on it | Needs `street-world` | |
| `route-and-drive` | Choose the way, and drive along it | Needs `map-and-place` | |
| `people-and-crossing` | Wait for people, and cross only when it is free | Needs `route-and-drive` | |
| `delivery-manager` | A whole delivery, there and back | Needs all of the above, except the real parts | |
| `base-and-power` | Base, motors, battery and red button | Needs the missing parts | |
| `real-map` | Map a real corridor | Needs `tx2-setup` and `base-and-power` | |
| `real-deliveries` | The tests with the real robot | Needs all of the above | |
| `report` | The group's report | Can start now | |

## Questions to settle first

They are in [section 10 of the plan](delivery-robot.md#10-decide-first). The first two hold up everything else:

- Does the whole group want this project?
- Does the lecturer accept the topic?
