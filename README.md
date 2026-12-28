# Delivery robot

A small robot that brings a parcel to a door by itself, like Yandex's delivery robots. It's the project of
Group 8 in the module ST6058CEM Intelligent Agents.

You order on a web page. The robot drives to your door on its own map, waits for people on the way, and opens
its box only when you unlock it from the phone that ordered.

**The phone is the key.** Each order gets a secret link, and only the phone that ordered has it. At your door,
you tap *Unlock the box* there.

**Today the whole delivery runs in a simulation, and the ESP32's program is written. The Jetson TX2 runs the
robot's programs with the real LiDAR and camera. The real robot has not driven yet.**

![The simulated robot brings a parcel to a door](simulation/simulation.gif)

| Read this | To find out |
| --- | --- |
| [The plan](delivery-robot.md) | How Yandex's robot works, what we build, with which parts, and in which order |
| [simulation](simulation/README.md) | How to start the simulated street and robot, in ROS 2 and Gazebo |
| [esp32-tx2](esp32-tx2/README.md) | The ESP32's program, its cable to the Jetson TX2, and their tests |
| [wiring-guide](wiring-guide/README.md) | How to wire the parts, step by step with pictures (in Nepali) |
| [wiring-3d](wiring-3d/index.html) | The same wiring as a 3D model (in Nepali). Download the folder and open `index.html` in a browser, with internet |
| [PROGRESS.md](PROGRESS.md) | What is finished, what comes next, and who does it in which branch |

## Work on your own branch

Every piece of work has a branch of its own, and [PROGRESS.md](PROGRESS.md) lists their names. To begin
one, for example `street-world`:

```
git switch main
git pull
git switch -c street-world
```

Write your name beside that branch in PROGRESS.md. When something works, save it and send it to GitHub:

```
git add -A
git commit -m "Add the crossing"
git push -u origin street-world
```

When the whole piece works, open a pull request on GitHub, and let someone else of the group look at it.

This repository is public. Keep photos and videos of people out of it, and passwords too.
