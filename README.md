# SathiAI

SathiAI is a small robot that learns who its owner is, follows them slowly, and stops when something
is wrong. It's the project of Group 8 in the module ST6058CEM Intelligent Agents.

Today the whole robot works in a simulation. No real part has moved yet.

![The robot follows the man in the red shirt through a virtual living room](companion_robot/docs/follow_man.gif)

| Read this | To find out |
| --- | --- |
| [The plan](<outdoor-companion-robot (2).md>) | What we build, with which parts, and in which order |
| [PROGRESS.md](PROGRESS.md) | What is finished, what comes next, and in which branch |
| [The guide](docs/guide.md) | How every part, program and test works, and what can go wrong |
| [companion_robot](companion_robot/README.md) | The ROS 2 package: how to build it, run it and test it |

## See the robot drive

You need the course's sandbox, which brings ROS 2 Jazzy and Gazebo in Docker:
https://github.com/albertmaharjan94/ros2-docker-sandbox

Put this repository into the sandbox's workspace:

```
cd ros2-docker-sandbox/ros2_ws/src
git clone https://github.com/bishowdip/SathiAi.git
```

Start the sandbox, open its desktop at http://localhost:6080, and type in the terminal there:

```
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch companion_robot sim.launch.py
```

The first pictures take about half a minute. The monitoring page is at http://localhost:6081.

## Work on your own branch

`main` always holds a version that works. Every piece of work has a branch of its own, and
[PROGRESS.md](PROGRESS.md) lists their names. To begin one, for example `esp32-program`:

```
git switch main
git pull
git switch -c esp32-program
```

Write your name beside that branch in PROGRESS.md. When something works, save it and send it to GitHub:

```
git add -A
git commit -m "Read both encoders"
git push -u origin esp32-program
```

When the whole piece works, open a pull request on GitHub and let someone else of the group look at it.
Then merge it into `main`. After a change to `companion_robot`, its small tests must pass first:

```
cd ~/ros2_ws
colcon test --packages-select companion_robot && colcon test-result --verbose
```

This repository is public. Keep photos and videos of people out of it, and passwords too.

## Licences

Our code is under the [Apache License 2.0](companion_robot/LICENSE). The YOLO model file is by
Ultralytics and has a stricter licence, the AGPL-3.0: see [models](companion_robot/models/README.md).
The course's sandbox isn't part of this repository.
