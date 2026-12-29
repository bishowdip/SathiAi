# A small delivery robot, like Yandex's

**Group 8**, module ST6058CEM Intelligent Agents. Draft of 28 December 2026.

The group and the lecturer still have to agree to this plan. Numbers in brackets lead to the
[sources](#11-sources). Anything without a number is our own choice or estimate.

## 1. In short

We build a small robot that brings a parcel to a door by itself. You order with your phone. The robot
drives there on its own map, and waits for people on the way. When it stands at your door, you tap *Unlock
the box* on the same phone. You take your parcel, and the robot drives home.

It thinks in the same steps as Yandex's robot, but it is much smaller:

| | Yandex's third robot [1] | Ours |
| --- | --- | --- |
| Weight, empty | 70 kg | About 5 kg |
| Parcel | Up to 20 kg | Up to 0.5 kg |
| Top speed | 8 km/h | About 1 km/h (0.3 m/s) |
| Place | City pavements, in rain and snow | One floor of a building, later a private yard |

Why it suits us:

- **We have its main sensor.** It needs the LiDAR most.
- **It is easy to judge.** A parcel arrives at the right door, or it doesn't.
- **Part of it exists.** We have programs for safety, driving and the simulation that we can use again.

## 2. How Yandex's robot works, and our version of it

Yandex began in June 2019. Two engineers built the first drivable base in about two days, from plywood,
aluminium profiles and hoverboard wheels [1]. By October 2025, its robots had made more than 250,000
deliveries in that year alone [3].

| Step | What Yandex does | What we do |
| --- | --- | --- |
| Make a map | Someone drives over all the paths once, by hand. The LiDAR's data becomes a 3D map. People then draw in pavements, crossings and traffic lights [2] | We drive through the building once, by hand. SLAM Toolbox makes a flat map. A small file adds our paths, doors and the crossing |
| Know its place | Compares the LiDAR with the map. Adds satellites, gyro and wheels [2] | The same on the flat map, with AMCL, wheels and gyro. No GPS: half of our module's positions are more than 2.5 m off [8] |
| Choose the way | A network of paths with costs, searched with A* [2] | The same, on our small file |
| See what is there | A LiDAR with 64 beams, cameras all round, ultrasonic sensors. Neural networks find people and cars [2] | A LiDAR with one flat beam, one camera, three ultrasonic sensors, four edge sensors. YOLO finds people |
| Expect what people do | Works out where each person and car may go next [2] | Slows down near people, stops, and waits until the way is free |
| Drive | Plans the next 20 m, then steers for a point ahead on that path [2] | Our driving program does this already, with up to 1.5 m |
| Stop in time | Nine ultrasonic sensors are there only for safety [1] | `safety_node` and the ESP32's rules. Both work in the simulation |
| Guard the parcel | The box is locked. It opens only from the app, and only for the recipient [1] | A servo as the lock, a switch at the lid, and an unlock button on the customer's phone |
| Get help | It calls an operator when something unusual happens [4] | A page for the operator: watch, stop, take over |

Two of their troubles will be ours too. Children, pigeons and dogs stop their robots most often [4]. And
the robot can lose its place where everything looks alike [2], as in a corridor with equal doors.

## 3. What we promise

1. Order on a web page with the phone, and choose one of three doors.
2. Drive there alone, on the robot's own map, and stop within 30 cm of the door's mark.
3. Go round things in the way. Wait for people. Cross the marked crossing only when it is free.
4. Open the box only at the door, and only from the phone that ordered.
5. Bring the parcel back if nobody comes within 5 minutes.
6. Ask the operator for help when it is stuck, instead of guessing.

**How the phone opens the box.** Each order gets a secret link, and only the phone that ordered has it. The
unlock button appears when the robot stands at the door. After the delivery, the link can't open the box any
more.

**Only if there is time:** an outdoor yard, two robots that share the orders, a face with lights and sounds.
The two robots would suit our module well: each says how long it needs, and the faster one gets the order.

**Not in this project:** public roads and pavements, stairs, kerbs, rain, hot food.

## 4. Parts

This list comes from the photos of our parts. Please correct it.

| We have | Use |
| --- | --- |
| Jetson TX2 with its small camera | The robot's computer. The camera looks for people |
| RPLIDAR C1 | Map, place, obstacles |
| ESP32, 3 ultrasonic sensors, IR sensors, 2 crash sensors, gyro | The safety layer |
| 2 small servos | One locks the lid. The other is a spare |
| Buzzer, switch, 2 step-down modules, GPS | Sounds and power. The GPS only for the yard |
| Small car with 4 yellow motors and the L298N driver | First motor tests. It is probably too weak for the whole robot |

| We still need | Why |
| --- | --- |
| Battery (3S LiPo, 5000 mAh), charger, fuse, fire-safe bag | Without them, it can't leave its cable |
| Red emergency button that cuts the motors' power | Before the first drive on the floor |
| Two 12 V geared motors with encoders, and drivers for them | For about 5 kg, and to measure the way |
| Plywood base with a caster, about 30 x 35 cm | The small car has no room for the TX2 |
| USB hub with its own power | The TX2 has one normal USB port |
| Plastic box with a lid, about 20 x 15 x 10 cm | The parcel |

We don't need a depth camera. It would help, though, because the flat LiDAR misses low and high things.

## 5. Programs that we can use again

They are in [an earlier version of this repository](https://github.com/bishowdip/SathiAi/tree/25e19a4/companion_robot),
and worked in the simulation.

| As they are | With changes | Still to write |
| --- | --- | --- |
| Safety program, the ESP32's rules, robot model, finding people with YOLO, test program | Driving program (along a path), decisions, web page | Map, place, route, parcel box, street world |

The new programs get a package of their own, `delivery_robot`.

## 6. The agents

| Agent | It decides | Starts from |
| --- | --- | --- |
| Order | Which order is next, and which phone it belongs to | New |
| Route | The cheapest way, and another one if that is blocked | New: A* on our paths |
| Place | Where the robot is, and whether it is sure | AMCL, plus our own check |
| Driving | How to steer and how fast, for the next metres | `follow_node.py` |
| People | Whether someone is in the way, and when to go on | `find_legs.py`, `yolo.py` |
| Box | Whether the lid may open | New |
| Delivery | What to do now: the states below | `decision_node.py` |
| Safety | Whether to stop everything | `safety_node.py` and the ESP32 |

```mermaid
stateDiagram-v2
  [*] --> WAITING
  WAITING --> LOADING: an order comes
  LOADING --> DRIVING: lid closed, Go pressed
  DRIVING --> HOLDING: person or crossing not free
  HOLDING --> DRIVING: free again
  DRIVING --> NEEDS_HELP: blocked for 30 s, or unsure of its place
  NEEDS_HELP --> DRIVING: the operator clears it
  DRIVING --> ARRIVED: at the door
  ARRIVED --> OPEN: unlocked from the phone
  OPEN --> RETURNING: lid closed
  ARRIVED --> RETURNING: nobody came in 5 minutes
  RETURNING --> WAITING: home
  note right of NEEDS_HELP
    EMERGENCY_STOP is possible from every state.
    Only a person can end it.
  end note
```

Rules that no agent may break:

1. Only the safety agent talks to the motors.
2. The ESP32 stops the wheels by itself when no command comes for 0.2 s.
3. The lid stays locked while the wheels turn.
4. The robot never waits on a ramp, in a doorway or on the crossing. People in wheelchairs have been
   blocked like that by real delivery robots [10].
5. The camera looks for people, but saves no pictures. Avride, whose robots come from Yandex, says the same
   about its own: no personal data, and blurred faces [9].

## 7. Order of work: one branch for each piece

| Branch | Work | Finished when | Real parts |
| --- | --- | --- | --- |
| `street-world` | A simulated street: shop, three doors, a crossing, walking people | You can drive the robot through it by hand | No |
| `map-and-place` | Make the map, then find the robot's place on it | It is less than 10 cm off in 20 places | No |
| `route-and-drive` | Paths, doors, A*, driving along the path | 18 of 20 drives end within 30 cm of the door's mark | No |
| `people-and-crossing` | Wait for people, and cross only when it is free | It touches nobody in 20 tries | No |
| `parcel-box` | Box, lock, lid switch, and unlocking from the phone | It opens only from the phone that ordered, and never while driving | Later |
| `order-page` | Pages for customer, sender and operator | An order from a phone reaches the robot | No |
| `delivery-manager` | The states of section 6 | A whole delivery runs by itself, there and back | No |
| `esp32-program` | The real ESP32's program | The wheels stop within 0.5 s, 10 of 10 times, when the cable is pulled | Yes |
| `tx2-setup` | ROS 2 Humble in a container on the TX2 | The LiDAR's picture shows in a browser, and our small tests pass | Yes |
| `base-and-power` | Base, motors, battery, red button | The red button stops it 20 of 20 times | Yes |
| `real-map` | Map a real corridor | The walls on the map agree with a tape measure within 5 cm | Yes |
| `real-deliveries` | The tests of section 8 with the real robot | The table is filled, failures too | Yes |
| `report` | The group's report | It says what worked, what failed, and how AI was used | |

Five pieces can start at the same time, one for each of us: `street-world`, `parcel-box`, `order-page`,
`esp32-program` and `tx2-setup`.

**The TX2 doesn't need to be erased for this.** It has JetPack 4.3 and Ubuntu 18.04. The programs for map,
place and LiDAR exist ready-made for its processor, for ROS 2 Humble on Ubuntu 22.04 [12], and that system
runs in a container. Docker made this easier in 20.10.10 [13], but it also runs with the TX2's old 18.09.7. We
tried it on 28 December 2026: the LiDAR and the camera work, and with all programs running the TX2 is about 70 %
busy. YOLO looks at 3 pictures a second there, on the normal processor. That is enough at 0.3 m/s. A faster one
on the graphics chip may need JetPack 4.6. The TurtleBot 4, a robot for teaching, makes its maps and drives by
itself with a Raspberry Pi 4 and an RPLIDAR A1 [7].

## 8. Tests

The targets are our own. A student robot with a Raspberry Pi 4 and an RPLIDAR A1 reached its goal in 9 of
10 drives [5]. Another one with an ESP32 was 3 cm off, and finished 95% of its tasks [6].

| Test | How | Target |
| --- | --- | --- |
| Whole delivery | 20 orders to three doors, in random order | 18 parcels handed over, and the robot is home again |
| Right place | Measure from the door's mark, 20 times | Within 30 cm |
| Unlocking | 20 times from the phone that ordered, 20 times from another one, 10 times while it drives | Opens the first 20 times, and never for the rest |
| People | Someone steps in front of it, 20 times | Touches nobody, and goes on afterwards |
| Crossing | 20 times, with something moving on it | Never drives in while it moves |
| Blocked way | 10 times | Takes another way, or asks for help within 30 s |
| Nobody comes | 5 times | Brings the parcel home |
| Red button | Press it 20 times while it drives | Stops 20 of 20 times |
| Pulled cable | Pull the ESP32's cable 10 times while it drives | Stops within 0.5 s, 10 of 10 times |
| Edges and bumper | Drive at an edge 20 times, and into a low kerb 10 times | Never goes over, and stops every time |

Every run goes into a table, failures too.

## 9. What can go wrong

| Trouble | What we do |
| --- | --- |
| It thinks it is somewhere else | It checks how well the LiDAR fits the map. If the fit is bad, it stops and asks |
| Glass doors: the LiDAR looks through them | Test at one early. Put tape at the LiDAR's height, or choose another floor |
| Things below or above the LiDAR's beam | Ultrasonic sensors, bumper, and slow driving |
| Too heavy for its motors | Weigh everything first. Test with a full water bottle as the parcel |
| Wi-Fi drops out | Map and driving work on the robot itself. But the phone can't unlock the box without Wi-Fi. The robot waits 5 minutes, then it brings the parcel home |
| The customer's phone is empty, or its page is closed | The link is the only key. The robot waits 5 minutes, then it brings the parcel home |
| Too much work | Sections 3 and 7 come first. The extras can wait |

We haven't checked Nepal's rules for such robots. In Russia, special rules limit them to 10 km/h where
people walk, and 6 km/h on crossings, as reported in [11]. So we stay on private ground, with permission.

## 10. Decide first

- [ ] Does the whole group want this change?
- [ ] Does the lecturer accept the new topic?
- [ ] What is the deadline?
- [ ] On which floor may it drive?
- [ ] Can we get the battery, the motors and the red button?
- [x] Which RPLIDAR is it? A C1. It works with its maker's newer driver, because the ready-made one is older [14]

## 11. Sources

All read on 28 December 2026. Sources 1 to 4 and 11 are in Russian.

1. Yandex engineer A. Lavrenyuk: [the story of three generations of the robot](https://habr.com/ru/companies/yandex/articles/590997/), 2021
2. Yandex engineer T. Penskaya: [how the delivery robot works, from seeing to planning](https://habr.com/ru/companies/yandex/articles/845958/), 2024
3. Yandex: [press release about the fourth generation](https://www.yandex.ru/company/news/23-10-2025-02), 23 October 2025
4. Rossiyskaya Gazeta: [what stops delivery robots most often](https://rg.ru/2026/02/26/deti-i-zhivotnye-iavliaiutsia-samoj-chastoj-prichinoj-ostanovki-robotov-dostavshchikov.html), 26 February 2026
5. Jamaluddin and Abdul Rahman: [Development of a Mobile Robot Based on ROS2 Architecture](https://publisher.uthm.edu.my/periodicals/index.php/eeee/article/view/23229), 2026
6. [Design and Development of an Autonomous Mobile Robot for Unstructured Indoor Environments](https://www.mdpi.com/2075-1702/13/11/1044), Machines 13(11), 1044, 2025
7. [TurtleBot 4 manual](https://turtlebot.github.io/turtlebot4-user-manual/overview/features.html): a robot for teaching, with a Raspberry Pi 4 and an RPLIDAR A1, that makes maps and drives by itself
8. u-blox: [data sheet of the NEO-6](https://content.u-blox.com/sites/default/files/products/documents/NEO-6_DataSheet_%28GPS.G6-HW-09005%29.pdf), horizontal accuracy
9. Avride: [its delivery robot](https://avride.ai/robot). That the company split off from Yandex, says [3DNews](https://3dnews.ru/1113319/avride-pokazala-chetiryohkolyosnogo-robotakurera-na-chipe-nvidia/amp)
10. [Co-design Accessible Public Robots](https://arxiv.org/abs/2404.05050), CHI 2024: 15 people with mobility disabilities about such robots
11. Pervyy Tekhnicheskiy: [how the robots are built, and which rules they follow](https://www1.ru/articles/2026/11/03/ii-razognal-rovery-iandeksa-na-43-kak-ustroeny-roboty-dostavshhiki-i-kto-reguliruet-ix-dvizenie.amp.html), 3 November 2026
12. [ROS package list](http://packages.ros.org/ros2/ubuntu/dists/jammy/main/binary-arm64/) for ARM processors: `navigation2` 1.1.20, `slam-toolbox` 2.6.10, `rplidar-ros` 2.1.4
13. Docker: [release notes of version 20.10](https://docs.docker.com/engine/release-notes/20.10/), see 20.10.10
14. Slamtec: [changes of the RPLIDAR driver](https://github.com/Slamtec/rplidar_ros/blob/ros2/CHANGELOG.rst)
