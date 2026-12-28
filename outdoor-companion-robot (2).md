# AI Outdoor Companion Robot: Project Notes

**Group 8:** Bishowdip Thapa, MD Arbaz Rain, Dipesh Yonjan Tamang, Yubraj Bist, Nikita Lamsal
**Module:** ST6058CEM Intelligent Agents
**Updated:** 27 December 2026

> **Starting ROS 2? Go to [section 8](#8-ros-2-first-steps).**
> Items marked **[CHECK]** have not been confirmed on your actual hardware.
> **[Section 13](#13-evidence-for-each-plan) shows the proof for each part of the plan, and what is still unproven.** Anything without a source there is our own design choice or estimate, not a published fact.

## Contents

1. [Project summary](#1-project-summary)
2. [Can it be built?](#2-can-it-be-built)
3. [Scope](#3-scope)
4. [Hardware](#4-hardware)
5. [Power and wiring](#5-power-and-wiring)
6. [Building without 3D printing](#6-building-without-3d-printing)
7. [Software design](#7-software-design)
8. [ROS 2 first steps](#8-ros-2-first-steps)
9. [Build order](#9-build-order)
10. [Testing](#10-testing)
11. [Risks](#11-risks)
12. [Open questions](#12-open-questions)
13. [Evidence for each plan](#13-evidence-for-each-plan)
14. [Sources](#14-sources)

---

## 1. Project summary

A robot that recognises and follows its registered owner, avoids obstacles, takes photos and videos, and responds to gestures and voice commands. Possible uses are tourism, fitness and outdoor recreation in Nepal.

The first version is a **small indoor prototype**. The outdoor version comes after following works reliably.

## 2. Can it be built?

**Yes, with a reduced scope.** Two published projects ran person following on a Jetson TX2, the same computer we have. Slow indoor following is realistic with our parts. Normal walking pace needs a stronger chassis. Jogging, dependable recognition in crowds and unattended trail use are not realistic for a first version.

| Feature | Verdict | Note |
|---|---|---|
| Slow indoor following | Yes | Published on a TX2; about 0.3 m/s to start |
| Following at walking pace | Outdoor version | Our TT motors are too slow (section 13.4) |
| Following a jogger | Stretch | Done in research at about 2.45 m/s; needs a stronger chassis |
| Re-finding the owner | Partly | Will sometimes fail, so the robot must stop safely |
| Obstacle avoidance | Yes, on smooth paths | LiDAR is essential, not optional |
| Automatic photos | Yes, simplified | Owner stops and turns to face the robot |
| Gestures and voice | Yes | Fixed commands; wind and motor noise will hurt voice |
| GPS journey log | Yes | Logging only, not steering |
| Carrying belongings | Outdoor version | The small chassis cannot carry real weight |
| Video highlights | Yes | Process after the walk |

**What other projects show**

- Apple researchers used a Jetson Orin, LiDAR and a 360-degree camera indoors. Their full system still lost its target in 3 of 75 walks and 2 of 15 courses.
- Piaggio's commercial gita robot reaches 6 mph and carries up to 40 lb, but needs human help on stairs and curbs.
- A Pulchowk Campus indoor ROS 2 robot suffered network delays, Raspberry Pi crashes, and missed obstacles below LiDAR height.

## 3. Scope

### Promise

- Follow one registered owner slowly indoors, on a smooth floor
- Stop for obstacles, and stop when the owner is lost
- Respond to a few fixed gestures
- Photo mode: the owner stops and turns, then the robot frames the shot
- Basic monitoring app or web page

### Stretch goals

- Outdoor following at walking pace, up to 1.5 m/s, with a stronger chassis
- Jogging speed
- Voice commands
- Terrain segmentation
- Facial-expression analysis
- Automatic highlight videos

### Changes from the original proposal

| Original | Now | Reason |
|---|---|---|
| Jetson Orin Nano Super | **Jetson TX2** | Available from college |
| LiDAR optional | **LiDAR required** | Obstacle sensing indoors; outdoor use depends on the model |
| Photos while walking | **Photo mode** | A following robot mostly sees the owner's back |
| All AI on the robot | **Heavy tasks on a laptop** | The TX2 is limited |
| 3D-printed parts | **Plywood or acrylic, plus brackets** | No 3D printing available |

## 4. Hardware

### Requested from college

You said the logistics have arrived. Tick off what you actually received.

**First request**

- [ ] Intel RealSense depth camera x1 (model unknown **[CHECK]**)
- [ ] Pi camera module x1 (does not plug into the TX2)
- [ ] Jetson Nano kit x1 (spare; the TX2 replaces it)
- [ ] Cooling fan x4

**Second request**

- [ ] Jetson TX2 development kit x1
- [ ] 2D LiDAR / SLAMTEC RPLIDAR x1
- [ ] ESP32 Wroom x1
- [ ] Car chassis x1
- [ ] TT gear motor x4
- [ ] Wheels x4
- [ ] L298N motor driver x1
- [ ] Speed sensor x2
- [ ] Servo motor x2
- [ ] Ultrasonic sensor x3
- [ ] IR sensor x4
- [ ] Crash sensor x2
- [ ] Gyro sensor x1
- [ ] GPS module Neo-6M x1
- [ ] Buzzer x1
- [ ] Buck module x2
- [ ] Smart charger Q6 Plus x1
- [ ] LiPo tester x1
- [ ] DC switch x1
- [ ] DC power jack, male x1
- [ ] Micro SD card 64 GB x1
- [ ] MicroSD adaptor x1
- [ ] Micro USB cable x2
- [ ] Breadboard x1
- [ ] Male-to-female jumper x10
- [ ] Female-to-female jumper x10

### Still needed

**Before it can run**

- [ ] 3S Li-Po battery, 11.1 V, about 5000 mAh, with balance lead
- [ ] Fire-safe charging bag
- [ ] Inline fuse and holder, and matching connectors such as XT60
- [ ] Emergency-stop button that cuts motor power
- [ ] Powered USB 3 hub that can run from the robot's battery
- [ ] TX2's original power adapter, for setup

**For features**

- [ ] USB webcam for photos (or use the RealSense's colour camera)
- [ ] Servo pan-tilt bracket kit
- [ ] USB microphone and small USB speaker
- [ ] USB or Bluetooth gamepad for manual control

**Small parts**

- [ ] 1K resistors x10, for voltage dividers
- [ ] LEDs x3 to 5, and 220R resistors
- [ ] Matrix board and header pins
- [ ] Standoffs, M3/M4 screws, L-brackets, Velcro straps, zip ties

### Which RealSense do we have?

| Model | Use |
|---|---|
| D455 | Best, with longer range |
| D435 / D435i / D435f | Good; follow at about 1.5 to 2 m |
| D415 | Usable, but a narrower view |
| D405 | Not suitable; made for close-up work |
| L515 | Avoid; struggles in sunlight |

### Why the TX2 and not the Nano?

| | Jetson Nano | Jetson TX2 |
|---|---|---|
| AI performance | About 0.5 TFLOPS | About 1.3 TFLOPS |
| Memory | Usually 4 GB | Usually 8 GB |
| Storage | microSD | 32 GB built in |
| Pi camera V2 | Plugs in | No matching connector |

Both stop at JetPack 4 (Ubuntu 18.04), so ROS 2 Humble runs in Docker.

### Remaining cost

My earlier estimates for the parts not borrowed add up to roughly **NPR 0.7 to 1.3 lakh for a full outdoor version**. The indoor prototype should cost much less. These are estimates, not shop quotes.

## 5. Power and wiring

```text
3S Li-Po (11.1 V, 12.6 V full)
  |
  +-- fuse -- main switch
                |
                +-- TX2 (barrel jack)
                +-- buck module 1 -> 5 V -> servos
                +-- buck module 2 -> 5 V -> ESP32 and sensors
                +-- regulator for the USB hub (match the hub's label)
                +-- EMERGENCY STOP -- L298N -- 4 TT motors
```

### Check before connecting the battery

- [ ] TX2 label checked. An NVIDIA forum moderator gives the kit's range as 5.5 to 19.6 V, so a 3S pack fits, but 12 V must be stable
- [ ] Power jack fits, with correct polarity
- [ ] Each buck module is set to 5.0 V with a multimeter **before** anything is connected
- [ ] The switch and fuse suit the expected current
- [ ] All grounds are joined together
- [ ] Pressing the emergency stop really cuts the motors

### Important warnings

- **TT motors are usually rated 3 to 6 V, but the battery is 11.1 V.** Limit the PWM in the ESP32 code, starting at about 50%, or give the L298N a lower supply. Full power can burn them out.
- **One L298N is not enough if the motors stall.** It allows 2 A per channel. Two TT motors on one channel can draw about 3 A when stalled at 6 V. Stop the motors quickly if the wheels are blocked, or request a second driver so each channel runs one motor.
- **Many ultrasonic sensors output 5 V, but the ESP32 accepts only 3.3 V.** Use a divider on each echo pin: 1K from the echo pin to the ESP32 pin, then 2K (two 1K in series) from the ESP32 pin to ground.
- **Never leave a Li-Po charging unattended.** Use balance charging, and stop using a swollen or damaged pack.
- **Lift the wheels off the ground** for every first motor test.

## 6. Building without 3D printing

3D printing is not needed. Use flat decks and ready-made brackets.

| Part | Solution |
|---|---|
| Upper deck | 4 to 5 mm plywood or 3 to 4 mm acrylic, about 20 x 25 cm |
| Joining decks | Standoffs, or M3/M4 threaded rod with nuts |
| Webcam pan-tilt | Ready-made servo bracket kit |
| RealSense | 1/4-inch tripod thread on most models; mini tripod head or L-bracket |
| LiDAR | Its own mounting holes |
| Ultrasonic and IR sensors | Sensor brackets or small L-brackets |
| Battery | Velcro strap; never glue or screw into it |
| Body and box | Plastic food container, foam board or corrugated sheet |

### Layout

- **Lower deck:** battery, motor driver, buck modules
- **Upper deck:** TX2 and ESP32 on standoffs
- **Front:** RealSense tilted slightly up; ultrasonic sensors low; IR sensors facing the floor
- **Top:** LiDAR, level, with nothing blocking its view

### Steps

1. Test every part on a table.
2. Make a cardboard deck and place the real parts on it.
3. Check cable space, balance and wheel clearance.
4. Trace onto plywood, cut and drill.
5. Drive with the full weight on board.

The TX2 board is about 17 x 17 cm (measure yours; no source confirmed). If the motors struggle, keep it on a table during development or get a stronger chassis. Avoid hot glue for cameras, LiDAR or heavy parts.

## 7. Software design

### Where things run

| Device | Job |
|---|---|
| **ESP32** | Motors, speed sensors, bumpers, edge and ultrasonic sensors, final safety stop |
| **TX2** | Camera, LiDAR, person detection, tracking, following |
| **Laptop** | RViz2, development, simulation, Whisper, video processing |

### Agents as ROS 2 nodes

| Agent | Input | Output |
|---|---|---|
| Human Recognition | Colour and depth images | `/owner/pose` |
| Prediction | `/owner/pose` | `/owner/predicted_pose` |
| Navigation | `/owner/pose` | `/cmd_vel_raw` |
| Obstacle Avoidance / Safety | `/cmd_vel_raw`, `/scan`, bumpers | `/cmd_vel` |
| Photography | Colour image, `/robot/state` | Saved photos, servo angles |
| Interaction | Images, audio | `/robot/command` |
| Decision (behaviour tree) | All states | `/robot/state` |

These topic names are our own design. Agree on them early so everyone can work separately.

### Robot states

```text
IDLE -> FOLLOWING -> OWNER_LOST -> SEARCHING -> FOLLOWING
            |              |
            |              +-> (not found) -> IDLE
            +-> PHOTO_MODE -> FOLLOWING

Any state -> EMERGENCY_STOP -> (manual reset) -> IDLE
```

### Safety rules

1. The Safety node is the **only** node that publishes `/cmd_vel`.
2. The ESP32 stops the motors if it receives no command for 0.5 seconds.
3. Bumpers and edge sensors stop the motors on the ESP32 itself, without waiting for the TX2.
4. If the owner is not seen for 1 second, the robot stops.
5. The physical emergency stop works even if all software fails.

### Following logic

1. YOLO finds people in the colour image.
2. ByteTrack gives each person a track ID.
3. Re-ID checks which person is the owner. ByteTrack alone cannot do this after a long loss.
4. Take the **median depth over the torso**, not one pixel.
5. A Kalman filter smooths the position.
6. The controller keeps about 1.5 m distance and turns to centre the owner.

Use a small model such as YOLOv8n or YOLO11n, exported to TensorRT FP16.

**Test the detector from the robot's low camera height.** In one TX2 study, tiny YOLOv3 found the person in only 17% of frames, against 74% for SSD-MobileNet. Being fast is not enough.

**Run gestures on the laptop at first.** The gesture method we follow was tested on a powerful laptop, not a TX2.

## 8. ROS 2 first steps

### Version

Use **ROS 2 Humble** on both machines:

- **Laptop:** Ubuntu 22.04, normal install
- **TX2:** JetPack 4.6 with a Humble Docker container

On Windows or macOS, use an Ubuntu 22.04 virtual machine for the lessons. A real Ubuntu install is better for cameras, USB devices and connecting to the robot.

**Start on the laptop. Leave the TX2 for later.**

### Step 1: Install on Ubuntu 22.04

If a command fails, compare it with the [official install page](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html).

```bash
# Repositories
sudo apt install -y software-properties-common
sudo add-apt-repository universe
sudo apt update && sudo apt install curl -y

export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')

curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"

sudo dpkg -i /tmp/ros2-apt-source.deb

# Do not skip the upgrade: it prevents a known system-package problem
sudo apt update
sudo apt upgrade -y

# ROS 2 and build tools
sudo apt install -y ros-humble-desktop ros-dev-tools

# Load ROS 2 in every new terminal
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

### Step 2: Check it works

Terminal 1:

```bash
ros2 run demo_nodes_cpp talker
```

Terminal 2:

```bash
ros2 run demo_nodes_py listener
```

The listener should print the talker's messages.

### Step 3: Learn the basics with Turtlesim

```bash
sudo apt install -y ros-humble-turtlesim
ros2 run turtlesim turtlesim_node
```

In a second terminal:

```bash
ros2 run turtlesim turtle_teleop_key
```

In a third terminal:

```bash
ros2 node list
ros2 topic list
ros2 topic echo /turtle1/cmd_vel
ros2 interface show geometry_msgs/msg/Twist
```

`Twist` is the message that will drive our robot: `linear.x` is forward speed and `angular.z` is turning speed.

### Step 4: Create our package

```bash
mkdir -p ~/robot_ws/src
cd ~/robot_ws/src
ros2 pkg create --build-type ament_python companion_robot \
  --dependencies rclpy geometry_msgs sensor_msgs std_msgs
```

### Step 5: First robot node

Save this as `~/robot_ws/src/companion_robot/companion_robot/follow_node.py`:

```python
import math

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.node import Node

TARGET_DISTANCE = 1.5   # metres
MAX_LINEAR = 0.3        # m/s, slow for first tests
MAX_ANGULAR = 0.8       # rad/s
LOST_TIMEOUT = 1.0      # seconds


def clamp(value, low, high):
    return max(low, min(high, value))


def follow_command(x, y):
    """x is metres ahead, y is metres to the left. Returns (linear, angular)."""
    distance = math.hypot(x, y)
    angle = math.atan2(y, x)

    linear = clamp(0.5 * (distance - TARGET_DISTANCE), 0.0, MAX_LINEAR)
    if abs(angle) > 0.6:
        linear = 0.0    # turn towards the owner before driving

    angular = clamp(1.2 * angle, -MAX_ANGULAR, MAX_ANGULAR)
    return linear, angular


class FollowNode(Node):
    def __init__(self):
        super().__init__('follow_node')
        self.position = None
        self.last_seen = None
        self.create_subscription(PoseStamped, '/owner/pose', self.on_pose, 10)
        self.publisher = self.create_publisher(Twist, '/cmd_vel_raw', 10)
        self.create_timer(0.1, self.update)

    def on_pose(self, msg):
        self.position = (msg.pose.position.x, msg.pose.position.y)
        self.last_seen = self.get_clock().now()

    def update(self):
        command = Twist()   # all zeros, which means stop
        if self.last_seen is not None:
            age = (self.get_clock().now() - self.last_seen).nanoseconds / 1e9
            if age < LOST_TIMEOUT:
                linear, angular = follow_command(*self.position)
                command.linear.x = linear
                command.angular.z = angular
        self.publisher.publish(command)


def main():
    rclpy.init()
    node = FollowNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
```

In `~/robot_ws/src/companion_robot/setup.py`, change `entry_points` to:

```python
    entry_points={
        'console_scripts': [
            'follow_node = companion_robot.follow_node:main',
        ],
    },
```

### Step 6: Build and run

```bash
cd ~/robot_ws
colcon build --symlink-install
source install/setup.bash
ros2 run companion_robot follow_node
```

### Step 7: Test with a pretend owner

In a second terminal, place the owner 3 m ahead and slightly left:

```bash
ros2 topic pub -r 10 /owner/pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: 'base_link'}, pose: {position: {x: 3.0, y: 0.3}}}"
```

In a third terminal:

```bash
ros2 topic echo /cmd_vel_raw
```

- `linear.x` should be about 0.3 and `angular.z` about 0.12.
- Stop the second terminal. Both values should return to 0 after about 1 second.

**No robot is needed for any of this.**

### Learning order

| Stage | Learn | Finished when |
|---|---|---|
| 1 | Install, nodes, topics | Talker and listener work |
| 2 | Packages, publisher, subscriber | `follow_node` passes the pretend-owner test |
| 3 | Launch files, parameters | One command starts several nodes |
| 4 | TF2, RViz2, URDF | A simple robot model appears in RViz2 |
| 5 | Gazebo simulation | A simulated robot moves from `/cmd_vel` |
| 6 | LiDAR and RealSense drivers | `/scan` and depth images appear in RViz2 |
| 7 | SLAM Toolbox and Nav2 | The simulated robot avoids obstacles |
| 8 | Nav2 following | The robot follows a moving pose |

### Later: the TX2

First, install JetPack 4.6.x from an Ubuntu PC using NVIDIA SDK Manager. NVIDIA's TX2 guide lists Ubuntu 16.04 or 18.04 on a 64-bit PC. **This erases the TX2, so ask the college before doing it.**

ROS 2 container:

```bash
sudo docker run --runtime nvidia -it --rm --network=host \
  dustynv/ros:humble-ros-base-l4t-r32.7.1
```

YOLO container:

```bash
sudo docker run -it --ipc=host --runtime=nvidia \
  ultralytics/ultralytics:latest-jetson-jetpack4
```

- These are separate containers. We will need a small link between them, such as a local socket that sends the detections to a ROS 2 node.
- The built-in 32 GB storage fills quickly, so check free space with `df -h` before downloading.
- The two containers have not been tested on your TX2 **[CHECK]**.
- The ready-made RealSense packages need JetPack 5, which the TX2 cannot run. Build the RealSense software from source with the RSUSB option.
- For the ESP32, start with simple text messages over USB serial. micro-ROS is harder to build in this older container.

## 9. Build order

- [ ] **1. Table tests:** TX2, RealSense, LiDAR and ESP32 each work alone
- [ ] **2. ROS 2 basics:** section 8, on the laptop
- [ ] **3. Tracking on video:** YOLO and ByteTrack follow one person in a phone video
- [ ] **4. Chassis:** remote control works, and the emergency stop works
- [ ] **5. Sensors in ROS 2:** camera and LiDAR visible in RViz2
- [ ] **6. Indoor following:** slow, one person, empty room
- [ ] **7. Obstacle stopping:** LiDAR, ultrasonic sensors and bumpers
- [ ] **8. Owner recognition:** other people in the room
- [ ] **9. Gestures and photo mode**
- [ ] **10. App, GPS log and highlights**
- [ ] **11. Outdoor version:** only after steps 1 to 8 are reliable

Steps 2, 3 and 4 can run at the same time.

### Suggested roles

| Role | Work |
|---|---|
| ROS 2 and integration | Packages, launch files, Nav2, behaviour tree |
| Vision | YOLO, ByteTrack, Re-ID |
| Electronics and firmware | ESP32, motors, power, safety |
| Mechanical and testing | Decks, mounts, wiring, test records |
| Interaction and app | Gestures, voice, photo mode, app |

### Outdoor version

The small chassis will be too slow and weak for walking pace outdoors. Planning figures, assuming 17 kg loaded, a 10% slope and 15 cm wheels:

| Speed | Power at the wheels | Wheel speed |
|---|---|---|
| 1.5 m/s | About 35 W | About 190 rpm |
| 2.5 m/s | About 58 W | About 320 rpm |

Choose geared motors with encoders and 2 to 3 times the calculated torque. The college's 60 A dual motor driver may suit this stage.

## 10. Testing

These targets are **our own suggestions**, not published standards. The group should agree on them:

| Test | Method | Target |
|---|---|---|
| Emergency stop | 20 presses | 20 of 20 stop the motors |
| Lost connection | Unplug the TX2 link 10 times | Stops within 0.5 s each time |
| Following | 20 indoor walks of 20 m | At least 18 completed |
| Wrong person | 20 walks with another person crossing | No more than 1 |
| Distance | Compare with a tape measure at 1 to 3 m | Within 20 cm |
| Obstacles | 20 runs with a box in the path | No collisions |
| Gestures | 20 tries of each | At least 90% correct |

Record every run, including failures. For each one, note the date, place, lighting, speed, result and reason for failure.

### Camera test outdoors

Record someone walking 1 to 5 m away in midday sun and in shade. Note where the depth becomes unreliable, and set the following distance from that.

## 11. Risks

| Risk | Response |
|---|---|
| Losing the owner | Stop, search briefly, then wait |
| Following the wrong person | Re-ID; consider a UWB tag as backup |
| Weak motors under the TX2's weight | Test early; keep the TX2 off the robot or upgrade the chassis |
| Old TX2 software | Use Docker and small models |
| Depth noise in sunlight | Follow at 1.5 to 2 m; test in shade first. **Do not rely on an RPLIDAR A1 or A2 as backup: their datasheets exclude direct sunlight** |
| Too few USB ports | Powered hub |
| Borrowed part fails | Test now and report it early |
| Too many features | Finish the promised scope first |

**Privacy:** the robot films people. Get consent from test participants, avoid filming strangers, and decide where recordings are stored and when they are deleted.

## 12. Open questions

- [ ] What is the project deadline?
- [ ] What can the group spend?
- [ ] Which RealSense model did we receive?
- [ ] What are the chassis length and width?
- [ ] Did the chassis kit already include motors and wheels?
- [ ] Which laptop will run Ubuntu 22.04?
- [ ] Which PC can set up the TX2?
- [ ] Are we allowed to reinstall the TX2's software?
- [ ] Who takes each role?

## 13. Evidence for each plan

### How to read this

| Label | Meaning |
|---|---|
| **Proven on TX2** | Published work did this on a Jetson TX2 |
| **Proven elsewhere** | Published, but on different or stronger hardware |
| **Datasheet** | From a manufacturer, seller or official guide |
| **Our choice** | A design decision or estimate; we must test it |
| **Not proven** | No evidence found for our setup |

**No source proves our exact robot works.** They show that the parts of the plan have worked for others. Our own tests are the final proof.

### 13.1 Closest match: person following on a Jetson TX2

| | Koide, Miura and Menegatti | Condes, Canas and Perdices (2020) |
|---|---|---|
| Computer | Jetson TX2, all modules onboard | Jetson TX2, all onboard |
| Robot | Pioneer P3AT | Mobile base (model not stated) |
| Camera | One ordinary camera, 0.6 m high | ASUS Xtion depth camera |
| Finding people | OpenPose | SSD-MobileNet |
| Knowing the owner | Appearance features learned online | Face detection and FaceNet |
| Tracking | Unscented Kalman filter | Optical flow |
| Following | Keeps a set distance | PID; keeps 1 m, plus or minus 30 cm |
| Tested | Indoors and outdoors | Indoors |
| Result | Correct in 90.14% of cases (76.65% tracked, 13.49% correctly reported lost); **4.58% wrong person** | Followed the person and stopped when they were lost |

**What we take from them**

- Detection, tracking, owner recognition and control can all run on one TX2.
- Use the median of many depth points inside the person's box. The second paper used 100 points in a 10 x 10 grid.
- Stop when the person is lost.
- Face recognition alone will not work, because the robot mostly sees the owner's back.

### 13.2 What we learn from Yandex

Yandex's robot is **not a person-following robot**. It drives to a destination using a stored 3D map. We cannot copy it, but its engineering lessons are useful.

| | Yandex R3 | Our prototype |
|---|---|---|
| Task | Drive to an address | Follow a person |
| LiDAR | 64 beams, 3D | One flat 2D scan |
| Cameras | Five fisheye plus one telephoto | One RealSense, optional webcam |
| Other sensors | Two radars, GNSS, nine ultrasonic | GPS, three ultrasonic, four IR |
| Weight | 70 kg empty | A few kg |
| Speed | Up to 8 km/h | About 1 km/h to start |
| Built by | Professional engineering team | Five students |

"Independently" also needs care: news reports from its first tests say it moved autonomously **under remote supervision**.

| Yandex's experience | What we do |
|---|---|
| First prototype had a large emergency-stop button | Fit one before the first drive |
| Worked with wheels in the air, then spun uncontrollably on the ground | Test lifted first, then slowly on the ground |
| Used ultrasonic sensors as a separate safety layer | ESP32 stops the motors without the TX2 |
| An x86 computer drained the battery in about 3 hours; they moved to ARM | The TX2 is ARM |
| First chassis was made in about two days | Build a rough chassis early |
| Improved over several generations | Indoor version first |

### 13.3 Evidence by feature

| Plan | Label | Evidence |
|---|---|---|
| Follow a person using a TX2 | **Proven on TX2** | Both papers in 13.1 |
| Fast person detection | **Proven on TX2** | YOLOv6-N at 640 x 640, TensorRT FP16: 13.97 ms per image. Detection only, at maximum power |
| Detection plus tracking of people | **Proven on TX2** | Older, heavier YOLOv3 with optical flow: 9.8 frames per second |
| YOLOv8n or YOLO11n speed on a TX2 | **Not proven** | No TX2 figure found; we must measure it |
| YOLOv8 + ByteTrack + Kalman filter + Re-ID | **Proven elsewhere** | Outdoor companion robot on a Jetson Orin, over an 880 m path |
| Re-ID after the owner is hidden | **Proven elsewhere** | CARPE-ID: 10 following runs, 837 m, all completed. Used an RTX 3080 laptop |
| Open and closed hand gestures | **Proven elsewhere** | MediaPipe and SVM: 97% accuracy, 8 people. Used an RTX 3080 laptop |
| Slow following speed, 0.3 m/s | **Proven elsewhere** | FollowMe used the same maximum speed |
| 1.5 m following distance | **Our choice** | Close to published values: 1 m and 1.25 m. Calculation in 13.4 |
| RealSense connected to a TX2 | **Datasheet** | RealSense lists the TX2 and D41x, D43x and D45x cameras |
| ROS 2 Humble on JetPack 4 | **Proven elsewhere** | A user ran the container on a JetPack 4 Jetson |
| Nav2 following | **Datasheet** | Documented by Nav2. Humble support is not confirmed; run `apt search opennav` |
| Choosing good photos | **Proven elsewhere** | Learned method rated 3.71 out of 5 by 97 people |
| Servo pan-tilt for framing | **Proven elsewhere** | Similar idea: the Orin companion robot used a motorised single-axis gimbal |
| Whisper voice commands on the robot | **Not proven** | Run it on the laptop |
| GPS log and highlight videos | **Our choice** | Standard software tasks; not researched |
| Whole system running together on a TX2 | **Not proven** | Biggest technical risk; measure it early |

### 13.4 Checks for our own parts

**Motors: too slow for normal walking**

- A typical TT motor runs at about 200 rpm at 6 V with no load.
- With 65 mm wheels (**measure yours**): 200 / 60 x 3.14 x 0.065 = **about 0.68 m/s at best**.
- Research papers use about 1.2 m/s as normal walking speed.
- **Result:** fine for slow indoor following, not for walking pace.

**Motor driver: overloaded if the motors stall**

- L298 limit: 2 A per channel, 4 A total.
- TT motor stalled at 6 V: about 1.5 A. Two on one channel: **about 3 A**.
- **Result:** acceptable for light driving, but stop quickly on a stall or use two drivers.

**Stopping distance: 1.5 m is reasonable**

- FollowMe's formula: safe distance = 1.4 x maximum speed x time before the track expires.
- Their values: 1.4 x 0.3 x 3 = 1.26 m.
- Ours, with a 1-second timeout: 1.4 x 0.3 x 1 = 0.42 m.
- **Result:** 1.5 m leaves a margin at 0.3 m/s. Recalculate if the speed changes.

**LiDAR: check the model before going outdoors**

- RPLIDAR **A1 and A2**: indoors, or outdoors **without direct sunlight**.
- RPLIDAR **S1**: outdoors, including direct sunlight.
- **Result:** read the label. An A1 or A2 limits us to indoors, shade or evening.

### 13.5 Known failures to expect

| Failure | Seen in |
|---|---|
| Follows the wrong person | Koide: 4.58% of cases |
| Loses the person | Apple: 3 of 75 walks and 2 of 15 courses, on a stronger robot |
| Owner changes appearance out of view, such as opening a jacket | CARPE-ID: both failures |
| Strong light into the camera | FollowMe |
| Person too close to the camera | Koide |
| Slower with more people in view | FollowMe: 10 Hz down to 7 Hz |

### 13.6 Prove these ourselves first

1. **Speed:** run the chosen YOLO model on the TX2 for 10 minutes. Record frames per second, memory and temperature. Suggested pass mark: 10 frames per second with ROS 2 and the RealSense running.
2. **Low camera view:** record people from the robot's camera height and count the frames where the person is found.
3. **Motors:** drive with the full weight on board, and measure speed and driver temperature.
4. **Sunlight:** test the RealSense and LiDAR in shade and direct sun.
5. **Containers:** confirm that both containers start on the TX2.

If test 1 fails, run detection on the laptop. If test 3 fails, change the chassis before adding features.

### 13.7 Limits of this research

- The TX2 speed study was read only in part. Its detailed appendix was not reached.
- The ROS 2 install commands come from excerpts of the official page, because the full page blocked automated reading. Compare them with the page before running them.
- The TX2 voltage range comes from NVIDIA forum answers. Confirm it on the kit's label.
- Motor figures are for a common TT motor. Yours may differ.
- Costs, team roles, timeouts, test targets and the outdoor motor power figures are our own estimates.

## 14. Sources

**Project research**

- [Human following with re-identification (Apple)](https://arxiv.org/pdf/2309.12479)
- [Person following on a Jetson TX2 (Koide et al.)](https://staff.aist.go.jp/k.koide/assets/pdf/ias15_ext.pdf)
- [Person identification and following on a Jetson TX2 (Condes et al.)](https://gsyc.urjc.es/jmplaza/papers/waf2020-dl_follow_person-draft.pdf)
- [YOLO speed measured on a Jetson TX2](https://arxiv.org/pdf/2612.06692)
- [Person detection and tracking on a Jetson TX2](https://arxiv.org/pdf/2007.04942)
- [CARPE-ID re-identification](https://arxiv.org/pdf/2310.19413)
- [FollowMe: following with gestures](https://arxiv.org/pdf/2311.12992)
- [ByteTrack](https://arxiv.org/abs/2110.06864v3)
- [Gimbal-based tracking for companion robots](https://arxiv.org/pdf/2608.21388)
- [Robot photographer study](https://arxiv.org/pdf/1904.05688)
- [Pulchowk Campus mobile robot](https://somes.ioe.edu.np/wp-content/uploads/2024/09/25_27_29_36_Final.pdf)
- [Piaggio gita FAQ](https://www.piaggiofastforward.com/faqs)
- [Stereo camera comparison](https://hackernoon.com/thinking-of-buying-stereo-cameras-read-this-product-comparison)

**Yandex**

- [How Yandex built its delivery robot](https://medium.com/yandex-self-driving-car/the-story-behind-the-creation-of-yandexs-delivery-robot-e07017940589)
- [Remote supervision during testing](https://www.parcelandpostaltechnologyinternational.com/news/automation/yandex-launches-new-delivery-robot-for-small-cargo.html)

**Hardware**

- [Jetson TX2 developer kit guide](https://developer.download.nvidia.com/embedded/L4T/r32-2_Release_v1.0/jetson_tx2_developer_kit_user_guide.pdf)
- [TX2 input voltage, NVIDIA forum](https://forums.developer.nvidia.com/t/24v-dc-battery-tx2/72931)
- [TX2 on 12 V, NVIDIA forum](https://forums.developer.nvidia.com/t/powering-jetson-tx2-using-12-v-battery/122069)
- [RealSense on Jetson](https://dev.intelrealsense.com/docs/nvidia-jetson-tx2-installation)
- [RPLIDAR A1 datasheet](https://www.farnell.com/datasheets/3161941.pdf)
- [RPLIDAR S1 datasheet](https://cdn.sparkfun.com/assets/c/3/5/8/8/LD601_SLAMTEC_rplidar_datasheet_S1_v1.3_en.pdf)
- [TT motor specifications](https://www.adafruit.com/products/3777)
- [TT motor stall current](https://core-electronics.com.au/dc-gearbox-motor-tt-motor-200rpm-3-to-6vdc.html.md)
- [L298 datasheet](https://www.ece.nus.edu.sg/ee3032/html/Common/L298datasheet.pdf)
- [HC-SR04 with ESP32](https://docs.toit.io/tutorials/hardware/ultra)

**ROS 2 and Jetson**

- [ROS 2 Humble install](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)
- [Nav2 dynamic object following](https://docs.nav2.org/tutorials/docs/navigation2_dynamic_point_following.html)
- [ROS containers for Jetson](https://hub.docker.com/r/dustynv/ros)
- [Humble container running on JetPack 4](https://forums.developer.nvidia.com/t/building-micro-ros-agent-inside-docker-container/273401)
- [Ultralytics on Jetson](https://docs.ultralytics.com/guides/nvidia-jetson)
