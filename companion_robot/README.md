# companion_robot

The SathiAI robot in ROS 2: the same shapes, sizes and weights as the 3D design, with every sensor and
motor working. This is the short version. [The guide](../docs/guide.md) explains every part, program,
test and limit.

## Build

The course's sandbox has everything that the package needs. The whole repository goes into its
`ros2_ws/src` folder, as the [first page](../README.md) says. Then build in a terminal on the sandbox's
desktop (http://localhost:6080):

```
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

Run the `source` line in every new terminal.

If the running sandbox can't see this folder, copy the package into a workspace of its own there. Type
this in a terminal on your Mac, in the folder that holds `companion_robot`, and then use `~/sathi_ws`
wherever this page says `~/ros2_ws`:

```
docker exec ros2-docker-sandbox-ros-1 mkdir -p /home/ubuntu/sathi_ws/src
COPYFILE_DISABLE=1 tar --exclude __pycache__ --no-xattrs -cf - companion_robot | docker exec -i ros2-docker-sandbox-ros-1 tar -C /home/ubuntu/sathi_ws/src -xf - --no-same-owner
```

## Move the joints by hand

```
ros2 launch companion_robot show.launch.py
```

Drag the sliders: drive wheels, caster, bumper, and the photo camera's pan and tilt.

## Run the whole virtual robot

```
ros2 launch companion_robot sim.launch.py
```

The robot finds the man in its own camera picture and follows him. At the start he stands 1 to 2 m in
front of it, so that it can learn his shirt. Press Ctrl+C to stop.

| Option | Choices (the first is the default) |
| --- | --- |
| `place` | `home`: a living room. `park`: a path outdoors, with GPS and steps down |
| `owner` | `walk`. `tour`: he also gives every arm signal and has his photo taken. `still` |
| `visitor` | `none`. `still` or `cross`: a second man in a green shirt, whom it must not follow |
| `camera` | `yolo`. `pretend`: Gazebo tells the robot where the owner is |
| `mode` | `follow`. `drive`: you drive it |
| `start` | `true`: it follows as soon as it knows its owner. `false`: it waits for a signal |
| `battery` | `100`: percent at the start |
| `gui`, `rviz`, `web` | `true`. `false` leaves that window or page out, which is faster |

To drive it yourself, start with `mode:=drive owner:=still`. In a second terminal, hold `i` to go,
`,` to go back, `j` and `l` to turn:

```
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.3 -r cmd_vel:=/cmd_vel_raw
```

Other things to try:

```
ros2 topic pub --once /sim/stop_button std_msgs/msg/Bool "{data: true}"     # press the red button
ros2 topic pub --once /sim/stop_button std_msgs/msg/Bool "{data: false}"    # release it: it stays still
ros2 service call /reset_stop std_srvs/srv/Trigger                          # now it may drive again
ros2 topic pub --once /sim/unplug std_msgs/msg/Bool "{data: true}"          # pull out the USB cable
ros2 topic pub --once /robot/command std_msgs/msg/String "{data: photo}"    # or follow, or stay
ros2 topic pub --once /sim/owner/script std_msgs/msg/String "{data: '3,0 face both wait:12'}"
```

The monitoring page is at http://localhost:6081. It has no password: anyone on the network can press
its buttons.

## The programs

Topics under `/sim/` exist only in the simulation. All the others are the same on the real robot.

| Program | Job | On the real robot |
| --- | --- | --- |
| `find_owner` | YOLO finds people, the depth picture gives their distance, the shirt says who is the owner | Same, if the TX2 manages 2.5 pictures a second |
| `find_legs` | The LiDAR holds on to the owner for up to 20 s while they are beside the camera's picture, or too near for it | Same |
| `predict_owner` | Smooths the owner's position and bridges 0.8 s | Same |
| `follow_node` | Walks where the owner walked, stops 1.5 m from them, goes round things. Held up for 2 s, it leaves that trail and turns to the owner | Same |
| `decision_node` | The states: idle, following, lost, searching, photo, emergency stop | Same |
| `safety_node` | The only program that sends `/cmd_vel`. Slows, stops, and stays stopped until a reset | Same |
| `gestures` | One arm out: stay, or follow. Both arms out: take a photo | Same |
| `photo_node` | Aims the photo camera, counts down and saves in `~/sathi_data/photos` | Same |
| `journey_log` | Writes a GPX file from the GPS in `~/sathi_data/journeys` | Same |
| `web_page` | The monitoring page | Same |
| `virtual_esp32` | Sensors, motors, battery and the board's own stops | Replaced by the real ESP32's program, which must do the same |
| `pretend_camera`, `walker`, `trials` | Stand-in for the camera, the people's walking, the tests | Not used |

The programs send each other messages over the computer's own network, as `config/fastdds.xml` says.
ROS 2 normally uses shared memory for that. In one test, a hiccup of the computer then left the safety
node deaf: it heard nothing any more, and the robot stood still until it was started again.

## Test it

```
ros2 run companion_robot trials                       # list the tests
ros2 run companion_robot trials following --runs 4    # a few runs; leave out --runs for all of them
ros2 run companion_robot trials following --first 7   # begin with the seventh
ros2 run companion_robot trials park --look-time 0.4  # as if YOLO needed 0.4 s for each picture
cd ~/ros2_ws && colcon test --packages-select companion_robot && colcon test-result --verbose
```

Each test starts its own simulation, and two tests may run side by side. Every run becomes a line in
`~/sathi_data/trials`: date, place, light, speed, result and reason. A failed run gets a second table,
which says ten times a second where everyone was and what the robot did.

The full round has 238 runs. It still has to run with the newest version, and its results will stand in
[PROGRESS.md](../PROGRESS.md).

## Known limits

- The two men are simple drawings in even daylight. Real people, clothes and light are harder.
- It knows its owner by shirt colour and place. A visitor in the same clothes would probably confuse it.
- The LiDAR can't tell people apart. Beside the camera's picture, it can hold on to someone who walks
  close past the owner.
- It goes round only what the LiDAR sees, higher than about 26 cm. For lower things it stops and waits,
  even when they stand up to about 10 cm beside its path. Walk round to the free side: after 2 s it
  turns to you. If it still waits, come back to its side and walk on from there.
- Something wide right between you and the robot is hard for it. While it goes round, it has to look
  away from you, so it stops and looks for you again. It took 20 s to pass a thing 1.2 m wide, and
  found no way round one of 2.4 m.
- When the owner disappears behind something high, it stops, looks round for them and gives up. It does
  not walk on to the place where it last saw them.
- Things lower than 4 cm pass under the bumper. Nothing sees low things beside the tail.
- When a pulled-out cable is put back, the robot goes on by itself.
- If one of its programs crashes, the robot stops and the monitoring page names the program. Start
  everything again: nothing restarts by itself.
- The battery's use and both cameras' width of view are assumptions. Measure the real ones.

## What the real robot still needs

1. A program for the ESP32 that does what `virtual_esp32` does: its own 0.2 s time limit, gentle
   braking (1.5 m/s per second; above 3.8 the robot tips over), and stops for bumper and edges.
2. A program that carries the topics between the ESP32 and the Jetson, and a launch file with the real
   drivers for LiDAR, depth camera, photo camera and GPS.
3. A second contact on the red button, or a wire that senses the motor voltage. Otherwise the ESP32
   can't know that the button is pressed.
4. A check that everything runs with the Python version in the TX2's container, and that YOLO manages
   2.5 pictures a second there: `ros2 topic hz /owner/pose`.
5. A larger network buffer for the camera pictures. Do this once on the TX2 itself, not in its
   container. With Linux's usual buffer, a third of the pictures got lost in the sandbox.

```
echo 'net.core.rmem_max=4194304' | sudo tee /etc/sysctl.d/60-companion.conf
sudo sysctl --system
```

`robot.launch.py` starts the robot's own programs without a simulation. It has been tried with the real
clock and made-up sensor messages, not with real sensors.

## The YOLO model

`models/yolov8n_person.onnx` is YOLOv8n from Ultralytics, cut down to the "person" class and made for
320 x 192 pictures, so that the sandbox's OpenCV 4.6 can run it. Its licence is AGPL-3.0, not this
package's Apache-2.0: say so in the report. [models/README.md](models/README.md) says more.
