# SathiAI companion robot: complete guide

This is a copy from 28 December 2026 of the guide that Bishowdip keeps on claude.ai. "Your notes" means
[the plan](<../outdoor-companion-robot (2).md>), and [PROGRESS.md](../PROGRESS.md) says what comes next.

## What SathiAI is, and what works today

SathiAI is a small robot that learns who its owner is, follows them slowly, and stops when something is wrong. This guide is about its virtual copy: the robot of the [3D design](https://claude.ai/artifact/VENxVDF47XQ14Z96JFH9c5) with every sensor, motor and program, in a simulated living room and park.

Everything that your notes promise is built there, and worked in shorter test rounds. The full round with the newest version is still to come. No real part has moved yet, so every result in this guide comes from the simulation.

| Your notes promise | The virtual robot | Still missing on the real one |
| --- | --- | --- |
| Follow one owner slowly indoors | Walks where the owner walked, 1.5 m behind them, also round corners | The parts, the ESP32 program and the link node |
| Stop for obstacles, and when the owner is lost | Goes round what the LiDAR sees, and waits in front of lower things. Looks for a lost owner, then gives up | The same |
| A few fixed gestures | One arm out: stay, or follow. Both arms out: a photo | A try with real people in real light |
| Photo mode | Makes room, aims the camera, counts down, takes the photo | The width that the webcam really sees |
| Basic monitoring page | Live picture, map, battery, Stop button | Nothing: it is the same page |
| GPS journey log | One GPX file for each walk outdoors | The Neo-6M with its driver |

The stretch goals of the notes aren’t built: voice commands, terrain, facial expressions, highlight videos, and walking pace outdoors.

### Where to read on

| You want to | Go to |
| --- | --- |
| See it drive on your screen | [Build it, run it, choose the options](#build-it-run-it-choose-the-options) |
| Know what was tested, and what went wrong | [The tests and their results](#the-tests-and-their-results) |
| Build the real robot | [The faults to fix first](#faults-in-the-design-to-fix-before-you-build), then [the order of work](#the-order-of-work) |
| Write the report | [What it can’t do](#what-it-cant-do-and-what-isnt-proven), and [licences, sources and files](#for-the-report-licences-sources-and-files) |

### What differs from your notes

| In the notes | Here | Reason |
| --- | --- | --- |
| ByteTrack and Re-ID recognise the owner | Their shirt and their last place do | No second model for the TX2 to run |
| MediaPipe reads hand signs, on a laptop | The depth picture shows raised arms | At 2 m a hand is too small in the picture, and no laptop is needed |
| The robot stops when the camera hasn’t seen the owner for 1 s | At corners, the LiDAR may hold on to them for longer | The camera loses the owner at every corner |
| The ESP32 waits 0.5 s for a command | It waits 0.2 s | The wheels need time to stop too, and both together must stay under 0.5 s |
| TT motors with one L298N driver | Two geared motors, each with its own BTS7960 driver | The robot weighs 4.5 kg, and its battery has 11.1 V |
| YOLO runs in its own GPU container | It runs through OpenCV, beside the other programs | One container less. [On the TX2](#on-the-tx2) says what to do if that is too slow |

## Every part and its virtual copy

The virtual robot has the shapes, the mounting places and the weight (4.49 kg) of the [3D design](https://claude.ai/artifact/VENxVDF47XQ14Z96JFH9c5), and every sensor and motor on it works. The last column says what the copy can’t show. Test those points on the real parts.

| Part | On the real robot | Virtual copy | What only the real part can show |
| --- | --- | --- | --- |
| Drive | Two 12 V gearmotors (107 rpm) with encoders, 100 mm wheels, two BTS7960 drivers | Two driven wheels, which also give `/odom` | Virtual wheels reach the wanted speed exactly. Real ones slip, and need a speed control loop on the encoders |
| LiDAR | RPLIDAR, model not read yet | 360 points, 10 times a second, 0.15 to 12 m, 1 cm of noise | Range, and what sunlight does to it |
| Depth camera | RealSense, model not known yet | Colour and depth, 424 x 240, 10 times a second, 69 degrees wide, 2 cm of noise | Depth gets worse with distance and in the sun. The 69 degrees are an assumption, but the program reads the real value from the camera |
| Photo camera | USB webcam on a pan-tilt bracket with two servos | 1280 x 720, turns 80 degrees to each side and 25 up or down | Its width of view: 69 degrees is an assumption |
| Ultrasonic sensors | Three HC-SR04 at the front | 15 rays each, in a flat fan of 30 degrees, up to 2 m, 5 times a second | The real beam is a cone, so it also sees lower and higher things. Soft cloth can swallow it. It can measure 10 times a second |
| Edge sensors | Four infrared sensors, 33 mm above the floor | They report an edge when there is no floor within 60 mm | A dark floor can look like a hole |
| Bumper | Sliding bar with two springs and two switches | The bar slides, and clicks after 3 mm | In the design, the bar stops 0.4 mm short of its switches. Move them forward, as its steps say |
| Gyro module | Tells the robot that it leans over | The same, with the noise of a cheap module | Shaking from the motors |
| GPS | Neo-6M with antenna, only for the journey log | One place a second, outdoors only. Half of them are within 2.5 m, as in the data sheet | Real errors drift, and grow beside houses |
| Stop button | Cuts the motors’ power by wire | A message that stops the virtual motors | That the wire really does it: press it 20 times |
| Battery | 3S LiPo, 11.1 V, 5000 mAh | Runs down with use: 20 W always, 5 W more while driving | Both watt figures are estimates. A real voltage also dips when the motors start |
| Buzzer | Beeps | Writes “beep beep” in the terminal | Whether you can hear it outdoors |
| ESP32 | Needs its own program, which isn’t written yet | `virtual_esp32` does that job | Real wires and timing |
| Jetson TX2 | Runs the robot’s programs | Your Mac runs them, in the sandbox | How fast YOLO is there, and whether its older Python runs everything |
| 5 V modules, fuse, USB hub, voltage alarm, wires | As in the design’s wiring steps | Shape and weight only | Everything electrical: heat, voltage drops, a wrong wire |
| People | You and others | Two drawn men, 1.78 m tall, who walk and raise their arms | Real clothes, light and crowds |

Four things from the shopping list in the notes aren’t used: the TT motors, the L298N driver, the slotted speed sensors and the breadboard. TT motors are rated for 3 to 6 V, and this robot weighs 4.5 kg on an 11.1 V battery.

### Where each sensor sits

All places are in metres from the point on the floor midway between the drive wheels. If you mount a real part somewhere else, change it in `urdf/companion.urdf`. Three places are also written in the code. The LiDAR’s is `LASER_X` in `common.py`, and the photo camera’s is `LENS` in `photo_node.py`. The ultrasonic sensors’ are `SONARS` in `safety_node.py`, and once more in `web/index.html`. A unit test fails if the code and the model don’t agree.

| Sensor | Ahead | Left | Up | Looks |
| --- | --- | --- | --- | --- |
| LiDAR | 0.055 | 0 | 0.264 | All round, level |
| Depth camera | 0.109 | 0 | 0.202 | Ahead, 28 degrees up |
| Photo camera | 0.065 | 0.122 | 0.224 | Where the servos point it |
| Ultrasonic, middle | 0.136 | 0 | 0.112 | Ahead |
| Ultrasonic, left and right | 0.125 | 0.085 and -0.085 | 0.112 | 10 degrees outward, so that the three beams overlap |
| Edge sensors, front | 0.114 | 0.147 and -0.147 | 0.033 | Down |
| Edge sensors, rear | -0.206 | 0.085 and -0.085 | 0.033 | Down |
| Gyro module | -0.139 | 0.090 | 0.094 | Flat, with its z axis up |
| GPS antenna | -0.112 | -0.118 | 0.151 | Up |

The body reaches from 0.215 m behind that point to 0.161 m ahead of it, and is 0.308 m wide over the tires.

## How the software fits together

Ten small programs run on the Jetson, and each has one job. They talk through ROS 2 topics, so one can be tested or replaced without touching the others.

Every speed command passes two guards, `safety_node` and the ESP32:

```mermaid
flowchart TB
  depth(["Depth camera"]) -->|"/camera/image, /camera/depth"| find_owner["find_owner<br>finds people, knows the owner by their shirt"]
  depth --> gestures["gestures<br>one arm: stay or follow, both arms: photo"]
  lidar(["LiDAR"]) -->|"/scan"| find_legs["find_legs<br>holds on beside the picture"]
  lidar --> follow_node
  lidar --> safety_node
  gps(["GPS"]) -->|"/gps/fix"| journey_log["journey_log<br>writes the route"]
  find_owner -->|"/owner/pose"| predict_owner["predict_owner<br>smooths, and bridges 0.8 s"]
  find_legs -->|"/owner/legs"| predict_owner
  predict_owner -->|"/owner/predicted_pose"| follow_node["follow_node<br>walks 1.5 m behind the owner"]
  gestures -->|"/robot/command"| decision_node["decision_node<br>chooses one of six states"]
  web_page["web_page<br>monitoring page with buttons"] -->|"/robot/command"| decision_node
  decision_node -->|"/robot/state"| follow_node
  decision_node -->|"/robot/state"| photo_node["photo_node<br>aims the photo camera, takes the photo"]
  follow_node -->|"/cmd_vel_raw"| safety_node["safety_node, the first guard<br>slows down or stops"]
  safety_node -->|"/cmd_vel"| esp32["ESP32, the second guard<br>stops at edges, bumps and lost commands"]
  sensors(["Ultrasonic, edges, bumper, gyro, stop button, battery"]) --> esp32
  esp32 -->|"/sonar, /edge, /bumper, /imu, /estop"| safety_node
  esp32 --> motors(["Two motors"])
```

A speed command starts in `follow_node`. It reaches the motors only after `safety_node` and the ESP32 have both let it through, and each of them can stop the robot alone. The red button needs neither of them.

### The seven agents of the notes

Each agent in the notes is a program of its own here, and two of them are split in two. `journey_log` isn’t in the table, because it only writes things down.

| Agent in the notes | Program | It notices (percepts) | It does (actions) |
| --- | --- | --- | --- |
| Human recognition | `find_owner`, and `find_legs` at corners | Camera pictures, LiDAR | Says where the owner is |
| Prediction | `predict_owner` | The owner’s last places | Says where they are right now |
| Navigation | `follow_node` | The predicted place, LiDAR, the robot’s state | Chooses a speed, and a way round things |
| Obstacle avoidance and safety | `safety_node`, with the ESP32 behind it | Distances, edges, bumps, leaning, silence | Lets the speed through, lowers it, or stops |
| Photography | `photo_node` | The photo camera, the owner’s place | Aims the servos, counts down, saves the photo |
| Interaction | `gestures` and `web_page` | Arm signals, buttons | Sends follow, stay or photo. Voice commands aren’t built |
| Decision | `decision_node` | The owner, commands, safety, battery | Chooses one of the six states |

The notes plan a behaviour tree for the last one. Six states need only one short function, and that is easier to test.

### Robot states

The robot moves in three of its six states: FOLLOWING, PHOTO_MODE and SEARCHING.

```mermaid
stateDiagram-v2
  [*] --> IDLE
  IDLE --> FOLLOWING: follow
  FOLLOWING --> IDLE: stay
  FOLLOWING --> PHOTO_MODE: photo
  PHOTO_MODE --> FOLLOWING: photo saved
  FOLLOWING --> OWNER_LOST: unseen for 1 s
  OWNER_LOST --> FOLLOWING: seen again
  OWNER_LOST --> SEARCHING: after 2 s
  SEARCHING --> FOLLOWING: found
  SEARCHING --> IDLE: not found in 14 s
  EMERGENCY_STOP --> IDLE: a person resets it
  note right of EMERGENCY_STOP
    From every state: stop button, bump, edge or tilt
  end note
```

“Unseen” means that neither the camera nor the LiDAR has the owner. A photo can also start from IDLE, and then ends there. A low battery (10.8 V) always leads to IDLE, until you change the battery and start again.

The buzzer says what happens. One beep: it follows you. Two: it lost you, or you are too far ahead. Three: it gave up the search. Four: emergency stop. Five: low battery.

### Topics and services

Every topic that starts with `/sim/` exists only in the simulation. All the others are the same on the real robot, so these programs can move there unchanged.

| Topic | Message type | From | Used by | Meaning |
| --- | --- | --- | --- | --- |
| `/owner/pose` | PoseStamped | `find_owner` | `find_legs`, `predict_owner`, `decision_node`, `gestures`, `photo_node`, `web_page` | Where the camera sees the owner: metres ahead and to the left |
| `/owner/legs` | PoseStamped | `find_legs` | `predict_owner`, `decision_node` | The same from the LiDAR, while the camera can’t see them |
| `/owner/predicted_pose` | PoseStamped | `predict_owner` | `follow_node`, `find_legs`, `web_page` | Smoothed, and right for this moment |
| `/owner/image` | Image | `find_owner` | `web_page` | The camera picture with a box round each person |
| `/robot/command` | String | `gestures`, `web_page` | `decision_node` | `follow`, `stay` or `photo` |
| `/robot/state` | String | `decision_node` | `follow_node`, `photo_node`, `gestures`, `find_legs`, `web_page` | One of the six states |
| `/cmd_vel_raw` | Twist | `follow_node`, or your keyboard | `safety_node` | The speed that it would like |
| `/cmd_vel` | Twist | `safety_node` only | ESP32 | The speed that is safe |
| `/safety/stopped`, `/safety/status` | Bool, String | `safety_node` | `decision_node`, `follow_node`, `web_page` | Whether it stays stopped, and why |
| `/scan` | LaserScan | LiDAR | `find_legs`, `follow_node`, `safety_node`, `web_page` | Distances all round |
| `/camera/image`, `/camera/depth`, `/camera/info` | Image, Image, CameraInfo | Depth camera | `find_owner`, `gestures` | Colour, distance, and how the lens sees |
| `/photo_camera/image` | Image | Photo camera | `photo_node` | Only read in PHOTO\_MODE |
| `/photo_camera/pan`, `/photo_camera/tilt` | Float64 | `photo_node` | Servos | Angles in radians |
| `/photo/status`, `/photo/saved` | String | `photo_node` | `web_page`, `decision_node`, `journey_log` | What it waits for, and the file’s name |
| `/gps/fix` | NavSatFix | GPS | `journey_log`, `web_page` | Only for the log |
| `/sonar/left`, `/sonar/front`, `/sonar/right` | Range | ESP32 | `safety_node`, `web_page` | Metres to the nearest echo |
| `/edge/front_left` and three more | Bool | ESP32 | `safety_node`, `web_page` | True: no floor there |
| `/bumper`, `/estop` | Bool | ESP32 | `safety_node`, `web_page` | True: pressed |
| `/imu` | Imu | ESP32 | `safety_node` | Which way is up |
| `/odom` | Odometry | ESP32 | Every program that remembers places | How far the wheels have carried it |
| `/battery`, `/board/status` | BatteryState, String | ESP32 | `decision_node`, `web_page` | Volts, and why the board holds the motors |
| `/beep` | UInt8 | `decision_node`, `photo_node` | ESP32 | How many beeps |
| /tf, /tf\_static, /joint\_states | TFMessage, JointState | robot\_state\_publisher, ESP32 | RViz, find\_owner, gestures | Where every part of the robot is |

`safety_node` also offers two services, `/stop` and `/reset_stop`. The page’s Stop and Reset buttons call them.

## What each program does

Each program is one file in the package’s `companion_robot` folder. The names in capitals below are settings at the top of that file.

### find\_owner: who the owner is, and where

YOLOv8n finds the people in the colour picture. For each person, the program takes the median distance of the body from the depth picture and works out a place on the floor. Where two people overlap in the picture, each body counts for one of them only. The owner is the person with the right shirt who is nearest to the owner’s last place.

YOLO needs time, and the robot moves on meanwhile. So the program always takes the newest picture and skips older ones. It also works with the place where the robot stood when the picture was taken. The robot turns at up to 0.8 radians a second, so a picture from 0.2 s ago would otherwise put an owner 2 m away about 0.3 m too far to the side.

At the start it learns the shirt from 10 pictures of whoever stands within 2 m, straight ahead. After that, a person counts as the owner only if two things are true:

- The shirt’s colours differ by less than `MAX_DIFFERENCE` (0.45, where 0 is the same and 1 is completely different).
- They moved no further than 0.5 m, plus 1.5 m for every second that they were out of sight.

The notes plan ByteTrack and Re-ID for this. Place and shirt do both jobs here without a second model.

### find\_legs: hold on at corners

The depth camera sees 69 degrees. When you walk round a corner, you leave its picture before the robot gets there, but the LiDAR still sees your legs. Your legs swing ahead of your body and behind it, so this program looks for two legs and takes the middle. It searches within 0.55 m of where you probably are, and leaves out the places where furniture stands.

A LiDAR can’t tell one person from another, so this program never chooses an owner. It holds on to the one that the camera found, for `HOLD` (20 s) at most, and only while they are more than 23 degrees to the side. Straight ahead, the camera must see them itself, unless they are nearer than 1.2 m. There it sees only a part of them, so the LiDAR helps when the camera has missed them for half a second.

### predict\_owner: where the owner is right now

A picture is about 0.1 s old when YOLO has finished with it. A Kalman filter learns how fast you walk and fills that gap. It goes on guessing for `KEEP` (0.8 s) after the last sighting, and then falls silent.

### follow\_node: walk after them

The robot remembers where you walked, one point every 10 cm, and steers for the point 0.6 m ahead on that trail. So it goes round a table the same way as you did. Its speed is half of the distance above 1.5 m, and never more than `MAX_LINEAR` (0.3 m/s).

If the LiDAR sees something on the trail, the program tries directions to both sides, 5 degrees at a time and up to 60. It looks for a small turn with plenty of room: 30 cm on each side of its middle, or 21 at least. The side that it already looks to counts as nearer, or it would dither in front of a wide thing.

It forgets the old trail whenever it stands near you with nothing in between, so you can turn round and walk back past it. It also forgets it after a wait, because someone may have carried it meanwhile. And when something holds it up for `STUCK` (2 s), it leaves the trail and turns to you, so that you can lead it round.

While it searches, it turns towards the side where you went. For a photo it backs away to 2.6 m, because at 1.5 m the photo camera can’t fit you in.

### decision\_node: what to do now

The drawing of the states above is this program. All its rules are in one function, `next_state()`, so they can be tested without a robot.

### gestures: read arm signals

| Signal, held for 1 s | Meaning |
| --- | --- |
| One arm out to the side | Stay. If the robot already waits: follow me |
| Both arms out | Take my photo |

Put your arms down between two signals. The program takes the depth picture in which find\_owner saw you. It looks for something at shoulder height beside your body, with nothing under it. A wall or a second person has something under it, so they don’t count.

The notes plan hand signs with MediaPipe on a laptop. At 2 m a hand is only about 12 pixels wide in this camera’s picture, and an arm is much easier to see. This way also needs no laptop.

### photo\_node: take the photo

1. The two servos point the photo camera at you.
2. YOLO finds you in the large picture, and the aim is corrected.
3. When you have stood still for 1 s, the robot beeps three times, once a second.
4. It saves the picture in `~/sathi_data/photos`.

If your head doesn’t fit and there is no room behind the robot, it beeps twice: step back. After 40 s without a photo it gives up.

### safety\_node: the first guard

| What it notices | What it does | Goes on by itself? |
| --- | --- | --- |
| Something nearer than 0.90 m in its path | Slows down, and stops at 0.40 m | Yes, when the way is free |
| Something low ahead or a little to the side, which the LiDAR looks over | The same | Yes, when the way is free |
| No room to turn: less than 3 cm round the body | Doesn’t turn | Yes |
| No speed command for 0.5 s | Stops | Yes |
| No good LiDAR or ultrasonic data for 1 s, or a LiDAR that sees nothing at all | Stops | Yes |
| Bumper, or no floor in front | Stops. It may only back away | No, only after a reset |
| No floor behind | Stops. It may only drive ahead | No, only after a reset |
| Red button, the page’s Stop, or a lean of more than 15 degrees | Stops | No, only after a reset |

A reset works only when the danger is gone.

### The ESP32: the second guard

The real board’s program isn’t written yet. `virtual_esp32` shows what it must do, 50 times a second:

- Stop when no command has come for 0.2 s. The wheels need about 0.2 s more to come to rest, so the robot stands within the 0.5 s of the group’s safety rule.
- Never brake harder than 1.5 m/s per second. Calculated from the model’s weight, the robot tips forward above 3.8.
- After a bump or an edge, allow only slow driving (0.1 m/s) away from it. This works even if the Jetson hangs.
- Hold the motors below 10.5 V, to protect the battery.
- Turn the sensors’ signals into the topics in the table above.

### journey\_log and web\_page

`journey_log` writes one GPX file for each run in `~/sathi_data/journeys`, and marks where each photo was taken. Most map programs open such a file. Indoors the GPS finds nothing, so there is no file.

`web_page` serves the monitoring page at http://localhost:6081. It shows the live picture, what the LiDAR and the other sensors see, the battery, the last changes and the last six photos. If one of the robot’s programs ends, the page names it. Its buttons are Follow, Stay, Photo, Stop and Reset. It has no password, so use it only on a network that you trust.

### Programs only for the simulation

| Program | Job |
| --- | --- |
| `virtual_esp32` | Stands in for the board, its sensors, the motors and the battery |
| `walker` | Makes a person walk and raise his arms, from a short script |
| `pretend_camera` | Gives the owner’s true place instead of YOLO, for tests that aren’t about seeing |
| `trials` | Runs the group’s tests, and writes down every run |

### The settings to change first

| Setting | Value | File | Change it when |
| --- | --- | --- | --- |
| `TARGET_DISTANCE` | 1.5 m | `follow_node.py` | It should walk nearer or further behind you |
| `MAX_LINEAR` | 0.3 m/s | `follow_node.py` | Every test passes on the real robot, and not before |
| `STUCK` | 2 s | `follow_node.py` | It should wait longer in front of something before it leaves your trail |
| `MAX_DIFFERENCE` | 0.45 | `find_owner.py` | It takes others for you (lower), or loses you when the light changes (higher) |
| `SHIRT`, `ARM_HEIGHT` | 1.10 to 1.35 m, 1.20 to 1.65 m | `find_owner.py`, `gestures.py` | The owner is much shorter or taller than the 1.78 m man |
| `HOLD` | 20 s | `find_legs.py` | It holds on to the wrong person at corners (lower) |
| `LOST_AFTER`, `SEARCH` | 1 s, 14 s | `decision_node.py` | It should wait or search longer |
| `STOP_GAP`, `SLOW_GAP` | 0.40 m, 0.90 m | `safety_node.py` | You raise the speed: then it needs more room |
| `VIEW` | 1.2 radians | `photo_node.py` | You have measured how wide the real webcam sees |

## Build it, run it, choose the options

One command starts the robot, the people and the place around them. Everything runs in the Docker sandbox on the Mac, with ROS 2 Jazzy and Gazebo Harmonic. The package’s README has the same commands beside the code.

### Copy and build

First copy the package into the sandbox, from a Mac terminal. The sandbox was started from the Rosa folder, so it can’t see this project’s folder by itself. Others in your group don’t need this step. They clone the project from GitHub into their own sandbox, and their workspace is \~/ros2\_ws.

```
cd ~/Documents/Sem5/Agents/SathiAI
COPYFILE_DISABLE=1 tar --exclude __pycache__ --no-xattrs -cf - companion_robot | docker exec -i ros2-docker-sandbox-ros-1 tar -C /home/ubuntu/sathi_ws/src -xf - --no-same-owner
```

Then build it in a terminal on the sandbox desktop, at <http://localhost:6080>. Every new terminal needs the last line again.

```
cd ~/sathi_ws
colcon build --symlink-install
source install/setup.bash
```

### Start and stop

```
ros2 launch companion_robot sim.launch.py
```

Two windows open. Gazebo shows the place and the people, and RViz shows what the robot sees and measures. The monitoring page is at <http://localhost:6081>. Ctrl+C in the terminal stops everything.

Options go behind the command, for example `place:=park owner:=tour`.

| Option | Without it | Other choices |
| --- | --- | --- |
| `place` | `home`: a living room | `park`: a path outdoors, with GPS and steps down |
| `owner` | `walk`: he walks round | `tour`: he also gives every arm signal and has his photo taken. `still`: he waits |
| `visitor` | `none` | `still` or `cross`: a second man in a green shirt, whom the robot must not follow |
| `camera` | `yolo`: the robot finds its owner in the picture | `pretend`: Gazebo tells it where he is |
| `mode` | `follow` | `drive`: you drive the robot |
| `start` | `true`: it follows as soon as it knows its owner | `false`: it waits for a signal |
| `battery` | `100` percent | Any number down to 0 |
| `gui`, `rviz`, `web` | `true` | `false` leaves that window or page out, which is faster |
| `folder` | `~/sathi_data` | Another place for photos and journeys |

### Things to try

Start the robot, open a second terminal, and type one of these.

| What happens | Command |
| --- | --- |
| You press the red button | `ros2 topic pub --once /sim/stop_button std_msgs/msg/Bool "{data: true}"` |
| You release it, and the robot stays still | The same with `false` |
| You allow it to drive again | `ros2 service call /reset_stop std_srvs/srv/Trigger` |
| You pull out the ESP32’s cable | `ros2 topic pub --once /sim/unplug std_msgs/msg/Bool "{data: true}"` |
| You ask for a photo | `ros2 topic pub --once /robot/command std_msgs/msg/String "{data: photo}"` |
| The owner does what you write | `ros2 topic pub --once /sim/owner/script std_msgs/msg/String "{data: '3,0 face both wait:12'}"` |
| You move the joints by hand, without a simulation | `ros2 launch companion_robot show.launch.py` |

An owner’s script is a line of words. `5,0` walks to that place, `face` turns to the robot, `wait:5` waits 5 seconds. `left`, `right` and `both` hold his arms out for 2 seconds.

To drive the robot yourself, start it with `mode:=drive owner:=still`. Then hold `i` to go, `,` to go back, and `j` or `l` to turn, in this program:

```
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.3 -r cmd_vel:=/cmd_vel_raw
```

### Where it saves things

The folder `~/sathi_data` in the sandbox holds `photos`, `journeys` (GPX files) and `trials` (one table for each test). A failed run gets a second table, which says ten times a second where everyone was and what the robot did. This copies all of it to the Mac:

```
docker cp ros2-docker-sandbox-ros-1:/home/ubuntu/sathi_data .
```

## The tests and their results

The full round has 238 runs. It still has to run with the newest version, and its results will stand here.

### What the numbers mean

Seconds are simulated seconds, because the simulation ran slower than a real clock. In five tests (red button, lost connection, edges, bumper, lifted) the test program drives. In all the others the robot finds its owner with its own camera.

The man in the simulation walks at 0.22 to 0.28 m/s and never waits, although the robot beeps “wait for me”. A real person walks faster, but would wait.

So a simpler and faster simulation of the same programs tried an owner who walks at 0.5 to 1 m/s and waits at each beep. In 173 of 180 walks, the robot never lost sight of him for a whole second. The other seven were all on the smallest loop, round the table, where it would have stopped to look for him.

The camera had one more check, with 1,618 pictures of the visitor walking past the owner. Wherever the program placed the owner, he was within 40 cm of that place, and in half of the pictures within 2 cm.

### Repeat a test

Each test starts its own simulation, so nothing else has to run:

```
ros2 run companion_robot trials following
```

| Add this | Then |
| --- | --- |
| Nothing, not even the test’s name | It lists all the tests |
| `--runs 4` | It does only four runs |
| `--first 7` | It begins with the seventh |
| `--look-time 0.4` | It pretends that YOLO needs 0.4 s for each picture |

Every run becomes a line in a table, with the date, place, light, speed, result and reason. Keep the same columns for the real robot, and your report can compare both. The tables of the full round will be in the package, in `docs/trials_2026-12-28`.

There are also 87 small tests, which check the rules inside the programs in a few seconds and without a simulation:

```
cd ~/sathi_ws && colcon test --packages-select companion_robot && colcon test-result --verbose
```

### Faults that the tests found

These faults were found and corrected in the simulation, before a real part could break. Your notes ask for the failures too, so keep this table for the report.

| What went wrong | Test | What changed |
| --- | --- | --- |
| After the cable was pulled out, the wheels turned for up to 0.82 s | Lost connection | The ESP32 waits 0.2 s for a command, not 0.5 s |
| After a short hang of the computer, safety\_node heard nothing any more, and the robot stood still until it was started again. Later, 17 of about 45 pauses caused this on purpose | Following | The programs’ messages go through the computer’s own network now, not through shared memory |
| At a slant of 30 degrees, a wheel went 2 cm over the edge of a step | Edges | The front edge sensors sit further outwards, also in the 3D design |
| It touched a low box that stood between two ultrasonic beams | Obstacles | The outer sensors point 10 degrees outward, not 40, also in the 3D design. The robot now stops for them from 0.40 m, not 0.14 m |
| It stayed in front of a low box, although its owner had walked round to the free side | Extra check | After 2 s it leaves the old trail and turns to them |
| It turned left and right in front of a wide bench, and didn’t get past | Extra check | It keeps to one side, and starts to go round earlier |
| The robot lost its owner at a corner after 10 m | Following | The LiDAR holds on to their legs, and the robot walks along their trail |
| It turned round on an old trail and lost its owner, in 1 of 3 walks | Following | It starts a new trail whenever it’s near them |
| It took the visitor for its owner, in 5 of 13 runs | Wrong person | A body in the picture belongs to one person only, and the shirt must match better |
| It stopped in front of every box | Obstacles | It goes round those that the LiDAR sees |
| The owner didn’t fit into the photo | Arm signals | The robot backs away first |
| When YOLO was slow, it missed arm signals and took no photo | Arm signals | Both programs now need fewer pictures a second |
| The camera missed an owner who passed nearer than about 1 m, and the robot beeped as if he were lost | Following | The LiDAR helps there too |

## Moving to the real robot

The ten programs can move as they are. What’s missing is the layer between them and the real parts, which Gazebo and `virtual_esp32` replace today.

### What still has to be written

| Piece | Its job | Where to start |
| --- | --- | --- |
| ESP32 program | Read the sensors, keep each wheel at its speed, and stop the motors on its own | The rules and numbers in `virtual_esp32.py`. `motor_command()` and `ramp()` can be copied almost line by line |
| Link node, in Python | Carry messages between the USB cable and the topics. For RViz, it also sends /odom as a transform from odom to base\_footprint | The topics marked ESP32 in the table above |
| Launch file | Start `robot.launch.py`, the link node and four drivers | The next table |
| A sense wire behind the red button | Tell the software that the motors have no power. Without it, they could start again when someone releases the button | The wires table below |

### The drivers

All four exist for ROS 2, so nobody has to write them. The settings come from the versions in the sandbox. They haven’t run with your parts yet.

| Part | Package | Settings | Rename its topics |
| --- | --- | --- | --- |
| LiDAR | `rplidar_ros` | `serial_port`, `serial_baudrate` (depends on the model), `frame_id` to `laser_frame` | `/scan` keeps its name |
| Depth camera | `realsense2_camera` | `align_depth.enable:=true` and `enable_sync:=true`: both are off without this. A small picture, such as 424 x 240 | In `/camera/camera`: `color/image_raw` to `/camera/image`, `aligned_depth_to_color/image_raw` to `/camera/depth`, `color/camera_info` to `/camera/info` |
| Photo camera | `v4l2_camera` | `image_size` to 1280 x 720 | `/image_raw` to `/photo_camera/image` |
| GPS | `nmea_navsat_driver` | `port`, and `baud` to 9600. Its own file says 4800, but the [data sheet](https://content.u-blox.com/sites/default/files/products/documents/NEO-6_DataSheet_%28GPS.G6-HW-09005%29.pdf) of the Neo-6 says 9600 | `/fix` to `/gps/fix` |

Check two things in RViz before anything drives:

- Stand in front of the robot, a little to its left. The LiDAR’s points of you must appear ahead and to the left. The programs take the angle 0 as straight ahead, so turn the LiDAR round if you appear behind.
- The depth camera’s driver uses its own frame names. Join them with one `static_transform_publisher` from `camera_frame` to `camera_link`. Without it, `find_owner` doesn’t know where the camera is, and says so.

### The ESP32’s wires

Take care with left and right. The 3D design names them as you see them when you stand in front of the robot. ROS and this table mean the robot’s own left and right, which is the other way round.

| GPIO | Wire | Topic |
| --- | --- | --- |
| 27 and 33 | Left motor driver, RPWM and LPWM | `/cmd_vel` |
| 25 and 26 | Right motor driver, RPWM and LPWM | `/cmd_vel` |
| 32 | All four EN pins. 10 kΩ to ground keeps the motors off until the program runs |  |
| 36 and 39 | Left encoder, A and B | `/odom` |
| 34 and 35 | Right encoder, A and B | `/odom` |
| 16 | Trigger of all three ultrasonic sensors |  |
| 23, 19 and 18 | Echo of the left, middle and right one, each through its two resistors | `/sonar/left`, `/sonar/front`, `/sonar/right` |
| 17 | Both bumper switches | `/bumper` |
| 4 and 13 | Edge sensors, front left and front right | `/edge/front_left`, `/edge/front_right` |
| 14 and 5 | Edge sensors, rear left and rear right | `/edge/rear_left`, `/edge/rear_right` |
| 12 and 15 | Servos, pan and tilt | `/photo_camera/pan`, `/photo_camera/tilt` |

Look at the metal can on your ESP32 before you solder. [Espressif](https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-reference/peripherals/gpio.html) warns that GPIO 16 and 17 usually belong to extra memory inside the module. If the can says WROVER, these two wires need other pins.

GPIO 12 must not be high while the board starts, or [it may not boot](https://docs.espressif.com/projects/esptool/en/latest/esp32/advanced-topics/boot-mode-selection.html). If the board only starts without the pan servo, this is why.

The gyro, the buzzer, the battery voltage and the red button have no pins in the design yet, and too few are free. This proposal moves the servos to make room. Nobody has tried it.

| Part | Pin | Why there |
| --- | --- | --- |
| Gyro module | 21 (SDA) and 22 (SCL) | Both are free |
| Both servos | A small servo board (PCA9685) on the same two wires | It frees 12 and 15 |
| Buzzer | 12, through a transistor | Its input stays low while the board starts |
| Battery voltage | 15, through 33 kΩ and 10 kΩ | 12.6 V becomes 2.9 V. This pin can measure only while the ESP32’s Wi-Fi is off |
| Red button | 2, through the same two resistors, from the wire behind the button | High means that the motors have power |

### Messages on the USB cable

The notes start with simple text, and so does this proposal: one line for each message, with a checksum behind the star. A line with a wrong checksum is thrown away.

| Example | From | How often | Meaning |
| --- | --- | --- | --- |
| `V,0.300,-0.250*7F` | Jetson | 20 times a second | Speed ahead in m/s, turning in rad/s |
| `S,0.10,-0.05*7A` | Jetson | On a change | Pan and tilt, in radians |
| `B,3*5D` | Jetson | On a change | Beep three times |
| `O,15230,15411*4A` | ESP32 | 30 times a second | Encoder counts, left and right, since the start. So a lost line does no harm |
| `R,-1,0.52,1.20*66` | ESP32 | 10 times a second | Ultrasonic left, middle and right, in metres. -1: no echo, which becomes infinity in ROS |
| `E,0,0,0,1*44` | ESP32 | 20 times a second, and at once on a change | Edges: front left, front right, rear left, rear right |
| `T,0,0*54` | ESP32 | The same | Bumper, red button |
| `G,0.12,-0.05,9.79,0.00,0.01,0.02*68` | ESP32 | 20 times a second | Gyro module: pull in m/s², turning in rad/s |
| `P,11.62,ok*7E` | ESP32 | Twice a second | Battery volts, and why the board holds the motors |

The checksum is the XOR of all letters before the star, as in a GPS’s own lines. All the board’s lines together are under 2,000 bytes a second, and a cable at 115,200 baud carries 11,520.

### The order of work

| Step | Do this | Go on when |
| --- | --- | --- |
| 1 | Measure the real parts, and compare them with the 3D design | Everything fits, or the design is changed |
| 2 | Build and wire it by the steps in the design | Its check before the first power is done |
| 3 | Write the ESP32 program one part at a time, on a table: a motor with its encoder, one sensor, then the next | Each part works alone |
| 4 | Lift the wheels. Pull out the cable 10 times, press the red button 20 times, push the bumper, and hold each edge sensor over nothing | The wheels stopped every time, within 0.5 s |
| 5 | Build the package on the TX2, run its unit tests, and count the pictures per second with ros2 topic hz /owner/pose | They pass there too, and it finds you in 2.5 pictures a second or more |
| 6 | Start the drivers one by one, and look at them in RViz | You appear in the right place |
| 7 | Drive by hand with `mode:=drive`: 2 m straight on, then one full turn | `/odom` agrees with a tape measure |
| 8 | Start with `start:=false`, and stand at 1, 2 and 3 m | The distance is right within 20 cm |
| 9 | Follow indoors at half speed (`MAX_LINEAR` 0.15), with someone beside the red button | It holds on to you in 18 of 20 walks |
| 10 | Do all the tests of the notes, then raise the speed, and go outdoors last | The same tables are filled as in the simulation |

Switch on the ESP32’s watchdog timer in step 3. Its motor signals come from a separate part of the chip and go on if the program hangs. The watchdog restarts the board, and then the EN pins are low.

### Numbers to measure

| Number | Where it’s written |
| --- | --- |
| Wheel size, and the distance between the wheels | ESP32 program, and `urdf/companion.urdf` |
| Places of the LiDAR and the body’s edges | `common.py`, and `urdf/companion.urdf` |
| Place and tilt of the depth camera | `urdf/companion.urdf` |
| Place of the photo camera, and how wide it sees | `photo_node.py` |
| Places of the ultrasonic sensors | `safety_node.py`, `web/index.html` and `urdf/companion.urdf` |
| Hardest braking that keeps the tail on the floor | ESP32 program |
| Watts, standing and driving | Only to know how long a battery lasts |

### On the TX2

Check two versions first, inside the ROS container. The code uses no Python newer than 3.6, but it has only run on 3.12, with OpenCV 4.6.

```
python3 --version
python3 -c "import cv2; print(cv2.__version__)"
```

YOLO runs through OpenCV on the processor here, so this package needs no second container. Nobody has measured how fast that is on the TX2. The notes ask for 10 pictures a second. In the simulation, 2.5 were enough. If it’s too slow, only `find()` in `yolo.py` has to change: it takes a picture and returns boxes, so it could ask the notes’ GPU container instead.

Everything else on the TX2 stays as in the notes: the camera’s ROS package has to be built from source there, with RSUSB.

The programs send each other everything through the computer’s own network, as `config/fastdds.xml` says. The camera pictures need a larger buffer there than Linux usually allows. Without it, a third of them got lost in the sandbox. Set it once on the TX2 itself, not in its container:

```bash
echo 'net.core.rmem_max=4194304' | sudo tee /etc/sysctl.d/60-companion.conf
sudo sysctl --system
```

## What it can’t do, and what isn’t proven

Nothing here has run on the real parts yet. The first table lists limits of the design that the real robot will share. The others say what to fix, and what only a real test can show.

### Limits of the way it works

| Limit | What happens | What helps |
| --- | --- | --- |
| The LiDAR can’t tell people apart | Beside the picture, it can hold on to someone who walks close past you | Wait until the robot looks at you again |
| It knows you by your shirt and your place | Someone dressed like you would probably confuse it. This wasn’t tested | Wear a colour that nobody else has |
| Its heights fit a man of 1.78 m | A much shorter owner’s shirt and arms are looked for too high | Change SHIRT and ARM\_HEIGHT |
| It goes round only what the LiDAR sees, which is above 26 cm | In front of lower things it stops and waits, even when they stand up to about 10 cm beside its path | Walk round to the free side: after 2 s it turns to you. If it still waits, come back to its side and walk on from there |
| Behind something high, neither the camera nor the LiDAR sees you | It stops after 1 s, looks round for you, and gives up. It doesn’t walk on to the place where it last saw you | Step out in front of it and raise one arm |
| Of a table, the LiDAR sees only the legs | It may choose to drive under the top | The robot is 28 cm high, lower than most tables. Check yours |
| Things lower than 4 cm pass under the bumper | They can hit the edge sensors, which are 33 mm above the floor | Pick up cables and toys |
| Nothing looks at low things beside the tail | It can touch them while it turns | Keep the floor round it free |
| At a very slanting angle, it notices an edge late | Only millimetres are left at 15 degrees | Don’t walk along the edge of a step |
| On an empty field with nobody near, the LiDAR sees nothing within 12 m | The robot stops, because a broken LiDAR looks the same | Stay near it: your legs are enough |
| When a pulled-out cable is put back, it drives on by itself | Someone may still be holding it | Press the red button first |
| A program that crashes stays off | The robot stops, and the page names the program | Start everything again. A new find\_owner would take whoever stands in front as its owner |

### Faults in the design to fix before you build

| Fault | Why it matters | Possible fix |
| --- | --- | --- |
| Nothing cuts off the battery when it’s empty | The alarm only beeps. The Jetson goes on drawing current, and an empty LiPo can be damaged | A low-voltage cutoff module behind the fuse |
| The battery lies above screw heads, without a hard case | They could press into it | A plate between them, or a case |
| The ESP32 can’t know that the red button is pressed | When it’s released, the motors get power again. Today only the software would keep them still | The sense wire from the wires table |
| The bumper bar stops 0.4 mm short of its switches | A bump would go unnoticed | Move the switches forward, as its steps say |
| The red button sits outside the wheels’ support | A hard push could tip the robot | Move it inwards, or test it with a hand under the edge |
| One wire triggers all three ultrasonic sensors | They may hear each other | Give each its own pin if the values jump, and let them take turns. The tests allow for that: they use only 5 measurements a second |
| Nothing notices a motor that is stuck | It gets hot | Stop it in the ESP32 program when the encoder stands still |
| Fingers fit between the wheels and the body | Children will try | Covers over the wheels |

### Not proven yet

| Question | What is known | How to find out |
| --- | --- | --- |
| Is the TX2 fast enough for YOLO? | It must finish a picture in 0.4 s. At that speed the simulated robot followed for 20 m. At 0.7 s it fell behind and lost its owner after 13 m | ros2 topic hz /owner/pose must show 2.5 or more |
| Does everything run on ROS 2 Humble? | It was built and tested on Jazzy only | Build it on the TX2, and run its unit tests |
| Does it see real people as well as drawn ones? | YOLO learned from real photos, but the two men here are simple drawings in even daylight | Walk in front of the camera indoors, in the sun and in the shade |
| Does it keep an owner who sits down, bends over or carries something big? | Only standing and walking were tested | Try each of them, with someone beside the red button |
| How long does the battery last? | About 2 hours of driving, from two estimates in watts | Measure the current, standing and driving |
| Are the decks and brackets strong enough? | The one check in the design, lifting it by the edge, is an estimated pass. The bumper and the parts that you press on by hand weren’t checked | Have someone with experience look at the design before you cut the wood |
| Do real wheels do what they’re told? | Virtual ones do, exactly | Step 7 of the order of work |

## For the report: licences, sources and files

The YOLO model is the one part with a strict licence. Name it in the report, and read its licence before you share the code or show the robot’s page to the public.

Claude wrote this code and this guide with you. Check what your module says about AI tools, and state it in the report.

### Licences

| What | Licence |
| --- | --- |
| The companion\_robot package | Apache-2.0. Others may use and change it if they keep the licence text |
| YOLOv8n, by Ultralytics | [AGPL-3.0, or a paid licence for commercial products](https://github.com/ultralytics/ultralytics) |
| ROS 2 and its packages, Gazebo | Apache-2.0 or BSD, depending on the package |
| OpenCV and NumPy | Apache-2.0 and BSD |

### Versions

Everything here was measured with ROS 2 Jazzy, Gazebo 8.15 (Harmonic), Python 3.12, OpenCV 4.6 and NumPy 1.26, on Ubuntu 24.04. The notes plan ROS 2 Humble on the TX2, so step 5 of the order of work builds and tests it again there.

### Sources

These pages were read on 28 December 2026.

| Source | Used for |
| --- | --- |
| Espressif, ESP-IDF Programming Guide: [GPIO and RTC GPIO](https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-reference/peripherals/gpio.html) | Which pins are free, and which can only listen |
| Espressif, esptool documentation: [Boot Mode Selection](https://docs.espressif.com/projects/esptool/en/latest/esp32/advanced-topics/boot-mode-selection.html) | GPIO 0, 2 and 12 while the board starts |
| RealSense, [README of realsense-ros](https://github.com/realsenseai/realsense-ros/blob/ros2-master/README.md) | The depth camera’s topics and settings |
| RealSense, [Depth Camera D435](https://www.realsenseai.com/products/stereo-depth-camera-d435/) | The best range of its depth, 0.3 to 3 m |
| Ultralytics, [README](https://github.com/ultralytics/ultralytics) | The licence of YOLOv8 |
| u-blox (2011), [NEO-6 u-blox 6 GPS Modules, Data Sheet](https://content.u-blox.com/sites/default/files/products/documents/NEO-6_DataSheet_%28GPS.G6-HW-09005%29.pdf), GPS.G6-HW-09005-E | Accuracy of 2.5 m, and 9600 baud |

The drivers’ settings come from the packages in the sandbox: rplidar\_ros 2.1.0, realsense2\_camera 4.59.1, v4l2\_camera 0.7.3 and nmea\_navsat\_driver 2.0.1. All sizes and weights come from the 3D design, and the rules and test targets from the group’s own notes.

### Files

The package is the folder [companion_robot](../companion_robot) of this repository:

| Folder | What is in it |
| --- | --- |
| companion\_robot | The programs, one file each. common.py holds what several of them share |
| launch | sim.launch.py for everything, robot.launch.py for the robot’s own programs, show.launch.py for moving the joints by hand |
| urdf, meshes | The robot: shapes, weights, joints, and where each sensor sits |
| worlds, models | The living room, the park, the drawn man and the YOLO model |
| config | bridge.yaml lists the topics that pass between Gazebo and ROS. fastdds.xml says how the programs send their messages. The other two say what RViz shows |
| web | The monitoring page |
| test | The unit tests |
| README.md | The short version of this guide |
