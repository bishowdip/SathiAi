# Progress

Updated: 28 December 2026

The whole robot works in a simulation. No real part has moved yet. This page says what is finished, what
comes next, and which branch each piece of work belongs to. Change it in the same pull request as your
work, so that `main` always tells the truth.

## The 11 steps of the plan

These are the steps of section 9 in [the plan](<outdoor-companion-robot (2).md>). "Done" means that it is
built, and has worked in tests of the simulation.

| Step | In the simulation | With the real parts |
| --- | --- | --- |
| 1. Table tests | Not needed | Open |
| 2. ROS 2 basics | Done: the sandbox runs, and our package builds in it | Not needed |
| 3. Tracking on video | Done, with the simulated camera | Open: a phone video |
| 4. Chassis | Done: driving by keyboard, and the red button | Open |
| 5. Sensors in ROS 2 | Done: all of them show up in RViz | Open |
| 6. Indoor following | Done, in the living room | Open |
| 7. Obstacle stopping | Done: LiDAR, ultrasonic sensors, bumper, edge sensors | Open |
| 8. Owner recognition | Done, with one visitor in another shirt | Open |
| 9. Gestures and photo mode | Done | Open |
| 10. App, GPS log and highlights | Monitoring page and GPS log done. No highlight videos | Open |
| 11. Outdoor version | Only a first try in a virtual park | Open |

## Finished

| What | Where |
| --- | --- |
| The robot's shapes, weights and joints, with every sensor in its place | `companion_robot/urdf` and `meshes` |
| A living room and a park, with a man who walks and a visitor | `companion_robot/worlds` and `models` |
| Ten programs for the real robot too: find the owner, hold on to them, follow, decide, stop, read arm signals, take photos, write the GPS log, show the monitoring page | `companion_robot/companion_robot` |
| The virtual ESP32. It shows what the real one has to do | `virtual_esp32.py` |
| 14 tests: the seven of section 10 of the plan and seven more. Also 87 small tests of the rules in the code | `trials.py` and `companion_robot/test` |
| The guide to every part, program, test and limit | [docs/guide.md](docs/guide.md) |
| The 3D design with all parts, wires and building steps | A [page on claude.ai](https://claude.ai/artifact/VENxVDF47XQ14Z96JFH9c5). Ask Bishowdip to share it with you |

The tests found 13 faults before a real part could break. The guide lists
[each fault and its cure](docs/guide.md#faults-that-the-tests-found).

## Tests of the plan

All 14 tests have run in the simulation, in shorter rounds with earlier versions. The full round has 238
runs. It has to run with the newest version, and its results will stand here.

With the real robot, none has been done.

## What comes next: one branch for each piece

Write your name in the last column when you take one.

| Branch | Work | Finished when | Needs first | Who |
| --- | --- | --- | --- | --- |
| `full-test-round` | All 238 runs in the simulation | Every result is written down here, failures too | Nothing | Bishowdip, in progress |
| `table-tests` | TX2, depth camera, LiDAR and ESP32 each work alone | Each has shown its data, and a page in `docs` says how | Nothing | |
| `measurements` | Measure the real parts, and correct `companion.urdf` and the 3D design | Every place in the guide's [Numbers to measure](docs/guide.md#numbers-to-measure) holds a real number | Nothing | |
| `phone-video` | Let the robot's eyes watch a real phone video. Keep the video itself off GitHub | The box stays on the right person, also when someone walks past | Nothing | |
| `esp32-program` | The real ESP32's program, in a new folder `esp32` | With the wheels in the air, they stop within 0.5 s, 10 times out of 10, when the cable is pulled | `table-tests` | |
| `serial-link` | The program that carries messages between the USB cable and ROS 2 | `/odom`, `/bumper` and the others show what the real board feels | Agree on the [messages](docs/guide.md#messages-on-the-usb-cable) with `esp32-program` | |
| `real-drivers` | A launch file for LiDAR, depth camera, photo camera and GPS | You appear in the right place in RViz | `table-tests` | |
| `tx2-setup` | ROS 2 Humble in a container on the TX2, with our package in it | The small tests pass there, and it finds the owner in 2.5 pictures a second | Ask the college: this erases the TX2 | |
| `power-and-wiring` | Battery, fuse, 5 V modules, and the red button with its extra wire | Every box in section 5 of the plan is ticked, before the first power | `measurements` | |
| `body` | Decks, mounts and bumper, by the 3D design's steps | It drives by keyboard, and the red button stops it 20 times out of 20 | `measurements`, `power-and-wiring`, `esp32-program` | |
| `real-tests` | The tests of the plan with the real robot, indoors | The same tables as in the simulation, with the real results | All of the above | |
| `report` | The group's report | It says what was tested, what failed, which licences apply, and how AI was used | Can start now | |

The first four need nothing from each other, so they can start today. Later come voice commands, highlight
videos and the outdoor version.

Before anyone builds or wires a part, read the
[faults in the design](docs/guide.md#faults-in-the-design-to-fix-before-you-build). One example: nothing cuts off
the battery yet when it's empty.

## Questions to settle first

Section 12 of the plan lists the open questions. Four of them hold up the work above:

- Who takes each role?
- What is the deadline?
- Which RealSense camera and which LiDAR did we receive?
- May we erase the TX2 and set it up again?
