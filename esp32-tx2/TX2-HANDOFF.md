# Taking over the work on the TX2

For bishowdip, and for anyone else who goes on from here. Updated: 28 December 2026.

The ESP32's program and the TX2's programs are written, and they work together on a normal computer.
**On the real TX2, the install, the lidar, the camera and all programs run** (28 December 2026), so far with a pretend ESP32.
The real ESP32 runs its program too, tested alone on a laptop: the blue light answers to `go`, and both crash sensors work.
It has not been connected to the TX2 yet. The other sensors and the motors aren't tested.

- [SURU.md](SURU.md): the same steps for a beginner, in Roman Nepali
- [README.md](README.md): the ESP32, its pins, and the messages on the cable
- [TOPICS.md](TOPICS.md): every ROS 2 topic, unit and safety rule

## Who does what

| | bishowdip | Arbaz |
| --- | --- | --- |
| Works on | The TX2: install, lidar, map, driving, order pages | The ESP32, wiring, sensors, frame and measurements |
| Folders | `esp32-tx2/tx2/` | `esp32-tx2/esp32/`, `esp32-tx2/tests/`, `wiring-guide/`, `wiring-3d/` |

**What each needs from the other, in this order:**

| | bishowdip | Arbaz | Done when |
| --- | --- | --- | --- |
| 1 | Runs `./robot.sh install` | Loads the ESP32's program from a laptop, with all parts still off | `Yes, it runs.` appears, and the blue light answers to `go` |
| 2 | Runs `./robot.sh esp32` | Brings that ESP32 with its USB cable | `motors: ok` appears on the TX2 |
| 3 | Gets the lidar running | Wires the sensors and the box one at a time, and says which `HAVE_...` are now 1 | The TX2 shows each sensor |
| 4 | Writes the sizes into `~/sathi/robot.yaml` | Measures the frame, the wheels and the lidar's place, and writes the wheel numbers into `config.h` | No guess is left in either file |
| 5 | Watches `/odom` and `./robot.sh log` | Connects motors and encoders, with the wheels off the ground | Both wheels turn the right way, and the USB cable test stops them |
| 6 | Draws the map and starts an order | Walks beside the robot and can cut the battery | One order without people around |

Steps 1, 3 and 4 can go on at the same time. Nobody has to wait for the motors before step 5.

**Agree with each other before you change one of these**, because the other one's work breaks without it:

| What | Where it is | Change together |
| --- | --- | --- |
| Messages on the USB cable | `README.md` | `sathi_esp32.ino`, `tx2/sathi_link.py`, `tests/` |
| ROS topics, units and safety rules | `TOPICS.md` | `tx2/link_node.py` and the simulation's programs |
| ESP32 pins | `config.h` | `wiring-guide/`, `wiring-3d/` |
| Speed and power limits | `config.h`, `rules.h`, `robot.yaml` | Both sides |
| `drive_node`, `safety_node`, `place_node`, `delivery_node`, `web_node`, `common.py` | `simulation/delivery_robot/` | The simulation and the real robot both use them. Try the change in Gazebo |

**Both in the branch `arbaz`, without overwriting each other:**

1. Before you begin, and again before you push: `git pull --rebase`. Commit your own changes first.
2. Stay in your own folders. For a file of the other one, write to them first.
3. Make small commits, and push the same day: `git push origin arbaz`. If Git refuses, pull again. Never use `--force`.
4. If Git reports a conflict, look at it together. `git rebase --abort` takes you back to before the pull.
5. After each push, write in one line to the other: what changed, and what they must do, for example "load the ESP32 again".
6. The TX2 and the ESP32 must have programs from the same commit. After a change of the cable messages, load both.

## The TX2 as it is now

| | |
| --- | --- |
| System | L4T R32.3.1 (JetPack 4.3), Ubuntu 18.04.3 |
| Docker | 18.09.7, already installed |
| Main disk | 28 GB, 16 GB free after the install |
| Lidar | RPLIDAR C1, firmware 1.02. It reports good health |
| Camera | The one on the TX2's own board (OV5693). By its lens data, it sees about 68 degrees wide |

- **Don't run `sudo apt upgrade`, and don't accept Ubuntu's offer to go to 20.04.** Both can break NVIDIA's system. `sudo apt update` and installing single packages are fine.
- **Don't reflash it, and don't update Docker.** By our plan neither is needed. A reflash would erase everything on it.
- ROS 2 Humble needs Ubuntu 22.04, so it runs in a container. The old Docker answers some newer system calls wrongly, so `robot.sh` starts containers with `seccomp=unconfined`. `docker build` can't do that. That's why there is no Dockerfile: `robot.sh install` runs a container and saves it with `docker commit`.

## Start here: no motors, no battery

1. Get the code. The branch is `bishowdip`, not `main`:

```
sudo apt update
sudo apt install git curl
git clone -b bishowdip https://github.com/bishowdip/SathiAi.git
cd SathiAi/esp32-tx2/tx2
```

2. Install once. It needs internet and 8 GB free, takes about 15 minutes, and leaves an image of about 2 GB:

```
./robot.sh install
```

`Yes, it runs.` appears near the beginning: the Ubuntu 22.04 container runs on this old kernel.

`robot.sh` asks for the TX2's password, unless your user is in the group `docker`. Ours is. So keep the password of `sathi` secret: whoever has it controls the whole TX2.

3. Load the ESP32's program from a laptop ([README, step 1](README.md#step-1-esp32-alone-on-your-laptop)). Then plug the ESP32 into the TX2 and try the cable:

```
./robot.sh esp32
```

You should see `motors: ok`. Hold **w**: the blue light on the ESP32 goes on. Let go: it goes off. **q** ends it.

## All commands

| Command | What it does |
| --- | --- |
| `./robot.sh install` | Builds the Docker image `sathi-robot:1`. Once |
| `./robot.sh esp32` | Tries the ESP32 with the keyboard |
| `./robot.sh lidar` | Tries the lidar alone. Shows its picture in the browser |
| `./robot.sh camera` | Tries the camera. The browser shows its live picture, with a box around each person |
| `./robot.sh map` | You drive by hand. It draws the map and remembers the doors |
| `./robot.sh start` | Drives orders. Prints the links of the order page and the shop page (port 6081) |
| `./robot.sh stop` | Stops everything |
| `./robot.sh log` | Shows what it does |
| `./robot.sh autostart on` | From then on, `start` runs by itself when the TX2 is switched on. `off` ends that |

With autostart, switch the TX2 on only at the robot's home spot, looking the usual way: it believes that it is there.
It waits about 10 minutes for the ESP32. After a crash it does not start again by itself. Its messages and links are in `~/sathi/autostart.txt`.

After `git pull`, stop and start again. The code is read fresh at each start. Only a change in `install_inside.sh` needs a new `install`.

## What each file in `tx2/` does

| File | What it does |
| --- | --- |
| `robot.sh` | The commands above. Runs on the TX2 itself and starts the container |
| `install_inside.sh` | Runs once in the container: installs the ROS packages, and builds the RPLIDAR C1 driver at a fixed version |
| `inside.sh` | Runs in the container at each start: builds `simulation/delivery_robot`, finds the ports, starts the launch file |
| `find_ports.py` | Finds out which USB port is the ESP32 and which is the lidar |
| `lidar_view.py`, `lidar.html` | The lidar's picture in the browser, to test it alone |
| `camera.py` | Takes the camera's pictures and keeps only the newest one. Without ROS |
| `camera_node.py` | The simulation's `people_node`, with these pictures. Says where people stand (`/people`) |
| `camera_view.py`, `camera.html` | The camera's picture in the browser, to test it |
| `test_lidar_view.py`, `test_camera.py` | Small tests. They need no hardware and no ROS |
| `robot.launch.py` | Starts all ROS programs, for mapping or for driving |
| `sathi_link.py` | The cable to the ESP32, without ROS. Alone it is the keyboard test |
| `link_node.py` | Carries the messages between the cable and the ROS topics, and works out `/odom` |
| `teach.py` | Driving by keyboard while the map is drawn. Saves the map, the doors and the paths |
| `fastdds.xml` | Keeps the ROS messages inside the TX2, so nobody in the Wi-Fi can send `/cmd_vel` |
| `config/robot.yaml` | The first copy of the robot's sizes. After `install` the one that counts is `~/sathi/robot.yaml` |

The programs that decide are shared with the simulation, in `simulation/delivery_robot/delivery_robot/`:
`place_node`, `drive_node` (with `movers.py`), `safety_node`, `people_node`, `delivery_node` and `web_node`. A change there changes both, so try it in Gazebo too.
They know that they are on the real robot when `SATHI_CONFIG` is set.

## How the TX2 talks to the ESP32

One USB cable, 115200 baud, one line for each message, with a checksum: `V,0.300,-0.250*7F`.
The [README](README.md#messages-on-the-cable) lists all messages.

```
drive_node -> /cmd_vel_raw -> safety_node -> /cmd_vel -> link_node -> USB -> ESP32 -> motors
```

- Only `safety_node` may publish `/cmd_vel`, and only `link_node` may open the ESP32's port.
- The speed must come again and again, 20 times a second. After 0.2 s of silence the ESP32 stops the motors by itself.
- After a stop, the ESP32 waits for one speed of 0 before it drives again.
- The ESP32 sends the sensors, the metres that each wheel has rolled, the lid and the lock, and why it holds the motors (`/board/status`).
- `safety_node` needs the lidar **and** all three ultrasonic sensors. Without one of them it doesn't drive.
- `delivery_node` takes an order only when the ESP32 reports the box, so `HAVE_BOX` must be 1.

## How the camera finds people

```
NVIDIA's camera program (on the TX2 itself) -> camera_node (in the container) -> /people -> drive_node, web_node
```

- NVIDIA's program needs the TX2's own libraries, so it runs outside the container. `robot.sh` starts it, and restarts it when it fails. The pictures go through port 6082, which only the TX2 itself can reach.
- YOLO looks at 3 pictures a second, on the normal processor. The lidar then says how far away each person is. It leaves out everyone farther than 5 m.
- For someone who walks near its way the robot waits, up to about 2 m ahead. Round someone who stands there for 4 seconds, it drives with a wide berth.
- The camera looks only ahead. So the lidar watches too, all round: whatever walks counts as a person (`movers.py`).
- **No picture is saved.** `./robot.sh camera` shows the live picture to everyone who has the whole link, and makes a new link each time. `./robot.sh start` shows no picture at all.
- The camera is on only while one of our programs takes its pictures. After `./robot.sh stop` it is off within a second.
- **If the camera fails, the robot drives on without it.** The log then says `no picture from the camera`. The lidar and the ultrasonic sensors still stop it.
- Don't end `gst-launch-1.0` with `kill`. NVIDIA's camera service then crashes, and the camera is away for about 70 seconds. After that, everything goes on by itself. We tried it. Ubuntu may ask to send a report about this crash. Say no, because it can hold a piece of a picture.

## Settings to fill in

**All sizes are guesses from photos. Measure them before the robot drives.**

| Where | Setting | Now |
| --- | --- | --- |
| `~/sathi/robot.yaml` on the TX2 | `rear_x`, `front_x`, `bumper_front`, `half_width` | Guesses |
| | `laser_x`, `laser_yaw`: where the lidar stands, and which way it looks | Guesses |
| | `camera_x`: where the camera sits. It must look straight ahead | A guess |
| | `camera_upside_down`: `true` if its picture stands on its head | `false` |
| | `stop_gap`, `slow_gap`: stops and slows down in front of things | 0.5 m, 1.5 m |
| `esp32/sathi_esp32/config.h` | `WHEEL_DIAMETER`, `WHEELS_APART` | 0.26 m, 0.60 m, guesses |
| | `COUNTS_PER_TURN`: encoder pulses in one turn of the wheel, times 4 | 4000, a guess |
| | `FULL_SPEED`: speed at full power | 0.50 m/s, a guess |
| | `HAVE_...` and `MOTORS`: which parts are wired | All off |

`~/sathi` also holds the map, the doors and the shop's key. Don't put that folder on GitHub.

## Safety limits for the motors

- At most **0.3 m/s** for the robot and for each wheel. Power at most **30 %** with the Cytron driver. Don't raise them to cure a wheel that doesn't turn: look for the cause.
- First motor test with the **wheels off the ground**. Pull the USB cable while they turn: they must stop.
- Don't put the battery on the frame's old cables before the driver is chosen and that test is done.
- There is **no red emergency button yet**. Someone walks beside the robot and can cut the motors' battery at once.
- It never drives backwards, because it has no sensor behind it. Leave `MAY_DRIVE_BACK` at `false`.
- Every sensor that is still `0` in `config.h` protects nothing.
- **Don't rely on the camera.** It looks only ahead, it can miss someone, and it has not been tried on the driving robot. Keep strangers and children away, stay indoors, and don't cross roads.

## What is tested

| Tested | Not tested |
| --- | --- |
| The ESP32's program compiles, and passes 40 tests on a pretend board. On the real one, the blue light and both crash sensors work | The real ESP32 with the TX2, the other sensors, encoders and motors. The infrared sensors stayed dark in a first try, and the cause isn't known |
| On the TX2: `robot.sh` install, lidar, camera, start and stop, and the programs behind map. With the real lidar and camera, and a pretend ESP32 | `robot.sh` map and start with the real ESP32 |
| The camera finds a person in the room. On the way there, the robot said `waiting for a person`. Without the camera, the same order drove towards them. The wheels were pretend ones | People who walk in front of the driving robot. How often it misses someone |
| On the TX2: all small tests, 66 of 66 | |
| `autostart`: on, off, no map, no ESP32, `stop`. cron started the programs in 15 seconds, with a pretend ESP32 | Switching the TX2 off and on |
| With the real lidar in a quiet room, `movers.py` saw nobody walk in 231 turns. That is right | People who walk past the real lidar |
| The TX2's programs with a pretend robot: one map, then a delivery to each of two doors, and back home | A real corridor |
| The TX2 is fast enough while the robot stands: a quarter busy while it draws a map, 70 % busy with all programs of `start` and the camera. The longest gap between two speed commands was then 60 ms, and the ESP32 allows 200 ms | The same while it drives |
| It stopped for a closed way, a stuck wheel, an open lid, the crash sensor, a silent lidar and a killed program | Stopping distances with the real weight |
| The RPLIDAR C1: 10 turns a second, 720 beams. Its motor stops at `./robot.sh stop` | The lidar on the moving robot |

These were single tries. To run the 40 tests on Linux: `pip install pytest pyserial`, then `pytest esp32-tx2/tests`.

## Open problems

**The 5 cm fault: the cause is found and repaired, and 17 orders in Gazebo went well.**
In Gazebo, the robot was once still moving with a person 5 cm away (commit 3ac1eee), and once it gave up with "Every way is blocked".
Both can be repeated on the [quick street](../simulation/README.md#many-tries-without-gazebo), and there the causes are:

| What went wrong | Repair |
| --- | --- |
| Going round the crate, the robot looks to the right. The man walks in from the left, outside the camera's view. The lidar saw his legs, but no program asked it | Whatever walks counts as a person (`movers.py`) |
| He stands behind the crate. The camera sees him over it, and the lidar's beam ends at the crate. So the robot took the crate for a person | His distance must fit his size in the picture (`people_node.py`) |
| The robot wanted a lane on the other side of the crate, and turned beside the man | The choice of the lane begins where the robot really is |
| No lane was free for the whole 2.4 m, so it gave up | It takes the longest one, and looks again on the way |
| It passed things at 5 cm with full speed | The nearer, the slower |

The quick street with the old and the new programs. The camera misses people there on purpose:

| | Old | New |
| --- | --- | --- |
| The simulation's man, 100 orders: under 10 cm while the robot moved | 20 orders, and it touched him | 0. The nearest was 52 cm |
| Delivered, and home again without help | 92 | 99 |
| A man who walks where he likes, 40 orders: under 10 cm | 7 orders, and it touched him | 1 order, 9 cm |
| Delivered, and home again without help | 26 | 40 |

**Still open:**

- Gazebo: of the planned 20 orders, 17 set off, and all were delivered and came home. The nearest to the person was 53 cm, and 63 cm in the 3 orders without the camera's search for people. It never got stuck beside the crate. The numbers are in [PROGRESS.md](../PROGRESS.md).
- The other 3 stopped before the drive, with "the parcel is not in the box". `trials.py` now waits up to 15 seconds for the parcel, but no test order has run with that yet. So 3 orders are still to do.
- The man in Gazebo always walks the same way. Other ways are tried only on the quick street.
- A man who walks close in front of the robot and stops there is still a hard case. It came under 30 cm in 16 of those 40 orders, about as often as before.
- The robot must not drive by itself near people before this is checked with the real robot too.

## What is left to do on the TX2

In this order. The first three need no motors:

1. Done: `install`.
2. Try the ESP32 with `./robot.sh esp32`, first alone, then with one sensor after the other.
3. Done: the lidar's picture with `./robot.sh lidar`, without the ESP32. Next, plug both in: `./robot.sh map` must start without a port error. The TX2 has only one normal USB port, so this needs the USB hub. `./robot.sh log` shows what the lidar's driver says.
4. Measure the robot, and fill in the settings above. Fix the camera so that it looks straight ahead. Then stand 1, 2, 3 and 4 m in front of it: does `./robot.sh camera` show the right metres, and how often does it miss you? This also works on the desk.
5. Motors and encoders, with the wheels off the ground. Then slowly by hand on the floor.
6. Draw the map of a real corridor.
7. One order without people around, with someone beside the robot.
8. When all of this works: `./robot.sh autostart on`, then switch the TX2 off and on.

Still missing in the programs: battery volts, red button and buzzer.

## Before you push

Try the change, and update your line in [PROGRESS.md](../PROGRESS.md) in the same commit.
This repository is public: no passwords, no shop key, and no photos of people.
