# ESP32 program and TX2 link

The ESP32 reads the sensors and drives the motors. The Jetson TX2 tells it how fast to go, over a USB cable.
The ESP32 has the last word: it stops the motors by itself when the TX2 goes silent, a crash sensor is pressed or a wheel is stuck.

**On the real ESP32, only the blue light and the two crash sensors are tested.** The program and its link pass 40 tests on a pretend board.
The TX2's programs run on the real TX2, with the real lidar and camera: [what is tested there](TX2-HANDOFF.md#what-is-tested).
With a pretend robot in a pretend corridor, the TX2's programs drew the map and delivered an order. See "What is tested" below.

**Taking over the work on the TX2?** Read [TX2-HANDOFF.md](TX2-HANDOFF.md): the files, the settings, what is tested and what is left to do.

**On the TX2, begin with [SURU.md](SURU.md)** (in Nepali): install, connect the ESP32, draw the map, drive orders.

| File | What it is |
| --- | --- |
| `esp32/sathi_esp32/` | The ESP32's program. You change only `config.h` |
| `tx2/sathi_link.py` | The TX2's side of the cable, with a test screen. Needs no ROS |
| `tx2/link_node.py` | The same for ROS 2 |
| `tx2/robot.sh` | One command for the real robot: install, draw the map, drive orders, stop |
| `tx2/config/robot.yaml` | The real robot's sizes. Measure them |
| `tx2/robot.launch.py`, `teach.py`, `find_ports.py`, `inside.sh`, `install_inside.sh`, `fastdds.xml` | Used by `robot.sh`. It also uses the programs in `simulation/delivery_robot` |
| `TOPICS.md` | All ROS 2 topics, units and safety rules. The simulation uses them too |
| `tests/` | Tests on a pretend board |

## Step 1. ESP32 alone, on your laptop

You need only the ESP32 and its USB cable. Connect no motors and no sensors.

1. Install the Arduino IDE. In **Boards Manager**, install **esp32 by Espressif Systems**, version 3 or newer.
2. Download this repository. Open `esp32/sathi_esp32/sathi_esp32.ino`.
3. Plug in the ESP32. Choose the board **DOIT ESP32 DEVKIT V1** and its port.
4. Press **Upload** (the arrow). If it stops at "Connecting...", hold the **BOOT** button on the ESP32 until it goes on.
5. Open the **Serial Monitor**. Set it to **115200 baud** and **New Line**.
6. Type `test` and press Enter. You see: `motors: off (no command)`
7. Type `go` and press Enter.

**It works if** the blue light on the ESP32 is on for about 2 seconds and then goes off by itself.
The light means "now the motors would turn".

If no port appears in step 3, try another USB cable first. Some cables only charge.
If there is still none, Windows needs the driver for the board's USB chip (CP210x or CH340).

## Step 2. Connect the ESP32 to the TX2

1. Close the Serial Monitor. Plug the ESP32 into the TX2's USB port.
2. Copy the `tx2` folder to the TX2. Open a terminal in it and run:

```
sudo apt install python3-serial
sudo usermod -aG dialout $USER
```

3. Restart the TX2 once. Then run this in the same folder:

```
python3 sathi_link.py
```

4. You see `motors: ok`. Hold the **w** key: the blue light goes on. Let go: it goes off.
5. Hold **w** and press **Ctrl+C**. The light must go off within half a second.

If it finds no ESP32, run `ls /dev/ttyUSB*` and give it the name: `python3 sathi_link.py --port /dev/ttyUSB0`

## Step 3. Add one sensor at a time

Wire and test each part first, with the [wiring guide](../wiring-guide/README.md) (in Nepali).
Change wires only while the USB cable is out. Then change that part's `0` to `1` in `config.h`, upload again, and type `test`.

| Part | In `config.h` | ESP32 pins | Try this |
| --- | --- | --- | --- |
| 2 crash sensors | `HAVE_BUMPER` | Both signals to 17 | Press one: `bumper: PRESSED` |
| 4 infrared sensors | `HAVE_EDGES` | Front left 4, front right 13, rear left 14, rear right 5 | Hold one past the table's edge: `NO FLOOR` |
| 3 ultrasonic sensors | `HAVE_SONARS` | All Trig to 16. Echo left 23, front 19, right 18 | Hold your hand 20 cm away: about `20 cm` |
| Motion sensor | `HAVE_GYRO` | SDA 21, SCL 22 | Flat on the table, the third number is about 9.8 |
| Box: lock servo and lid switch | `HAVE_BOX` | Servo signal 15. Lid switch between 12 and GND | Type `open`, open the lid, type `lock`: still `NOT LOCKED`. Close the lid: `locked` |

- **Pin 16 is printed as RX2 on the board, and pin 17 as TX2.** This TX2 is only a pin name. It has nothing to do with the Jetson TX2.
- **Each Echo wire needs its three 1K resistors.** 5 V can break the ESP32.
- If "pressed" and "free" are swapped, change `BUMPER_PRESSED` in `config.h`. For the floor, change `EDGE_NO_FLOOR`.
- **The lid switch** must be a bare lever switch that is pressed while the lid is closed. Use its COM and NO contacts. Don't use a crash sensor board here: it could keep the ESP32 from starting.
- The motors stay off until the lid is closed and the lock is shut. A loose lid wire counts as an open lid.
- When you switch a group on, wire all of its sensors. A missing one counts as danger, and the motors stay off.

## Step 4. Motors, later

The driver for the real robot is probably a Cytron MDDS30, but that isn't final. The program can use two kinds. Set `MOTORS` in `config.h`:

| Driver | Setting | Left motor | Right motor | Enable |
| --- | --- | --- | --- | --- |
| None | `MOTORS_NONE` | | | |
| L298N (tests) or BTS7960 | `MOTORS_TWO_PWM` | 27 and 33 | 25 and 26 | 32 to ENA and ENB, jumpers off |
| Cytron MDDS30 or MDD10A | `MOTORS_PWM_DIR` | PWM 27, DIR 33 | PWM 25, DIR 26 | none |

- Keep the wheels off the ground for the first tests. Press a crash sensor and pull the USB cable: the wheels must stop.
- Switch on the crash sensors and infrared sensors before it drives on the floor, and the box before it carries a parcel. A sensor that is still `0` protects nothing.
- If a wheel only hums, raise `MIN_POWER` in small steps: 0.10, 0.20, up to 0.40. The word `go` asks for a slow speed, which is only 0.20 power at first.
- If it still hums at 0.40, stop and switch the motor power off. Check the wires and the battery.
- `MAX_POWER` is the upper limit: 0.30 with a Cytron driver, because the real frame is heavy, and otherwise 0.50. It doesn't help a wheel that hums.
- The robot never drives backwards, because it has no crash sensor at its back. `MAY_DRIVE_BACK` in `config.h` changes that.
- **MDDS30 only:** set its switches 1 to 6 to **on, off, on, on, off, on** (PWM and DIR, each motor for itself). Its AN1 gets the left PWM (27), AN2 the right PWM (25), IN1 the left DIR (33), IN2 the right DIR (26). Join its GND with the ESP32's GND. It has no protection against swapped battery wires. Check all this with its manual before you switch it on.

## Step 5. Encoders

They count how far the back wheels have rolled. Without them, the robot can't drive by itself.

| Encoder | A | B |
| --- | --- | --- |
| Left wheel | 36 (printed VP) | 39 (printed VN) |
| Right wheel | 34 | 35 |

- Each of these four wires needs its own 10K resistor to **3V3**. The ESP32 has none inside for these pins. Never 5 V.
- Measure and change in `config.h`: `WHEEL_DIAMETER`, `WHEELS_APART` and `COUNTS_PER_TURN` (the pulses in one turn of the wheel, times 4). The present numbers are guesses from photos.
- Change `HAVE_ENCODERS` to `1`, upload, and type `test`. Turn each wheel by hand, one turn ahead. Its number must grow by about 0.82 m, or by 3.14 times your diameter.
- If it falls instead, change `LEFT_ENCODER_BACKWARDS` or `RIGHT_ENCODER_BACKWARDS` to `true`.
- From then on, the ESP32 keeps both wheels at the right speed. It stops both when one gets power but doesn't turn for half a second.
- Brushless hoverboard motors need a new part in `motors.h`.

## What is tested

| Tested without hardware | Only a real test can show |
| --- | --- |
| It compiles for DOIT ESP32 DEVKIT V1 with esp32 version 3.3.13, for all three motor settings | Every wire, sensor and motor |
| The compiled program without parts starts in Espressif's ESP32 emulator and talks to `sathi_link.py` | Whether "pressed" and "no floor" are the right way round |
| 40 tests on a pretend board: driving, silence, bumper, edges, ultrasonic, lid and lock, damaged messages, encoders, stuck wheel, 0.3 m/s for each wheel | How long the real wheels take to stop. All sizes and powers |
| `sathi_link.py` runs on Python 3.6, which JetPack 4 has | The USB cable on your TX2 |
| `link_node.py` carries the topics in ROS 2 Humble on a normal computer | ROS 2 Humble on your TX2 |
| Docker 18.09.7, the version on the TX2, downloads the ROS 2 Humble image | Whether that image runs on the TX2 |
| `robot.sh` installs everything and starts, maps and stops, on a normal computer. The packages also exist for the TX2's processor | How long the install takes on the TX2, and whether it is fast enough |
| A pretend robot with friction and slipping wheels, in a corridor 2.45 m wide: the map, then orders to two doors and back home | Your corridor, floor, doors and Wi-Fi |
| There it stopped for a closed way, a stuck wheel, an open lid, the crash sensor, a silent lidar and a killed program | The same with the real weight |
| The lidar's driver compiles | The lidar itself |

Still missing: battery volts, red button and buzzer.
The lock has no feedback wire, and a lid switch that is stuck at "closed" can't be noticed.
While `HAVE_ENCODERS` is `0`, the ESP32 doesn't know the real speed, and can't notice a stuck wheel.

## Not decided yet

The first prototype uses the servo as its lock, because you already have it.

| Open question | What the program would need |
| --- | --- |
| Motors and driver for the real robot | A setting in `config.h`, or a new part in `motors.h` for brushless motors |
| A 12 V electric lock instead of the servo | Such a lock may get power for at most 5 seconds. So: a short timed pulse, and an input that feels if the lock is shut. **Don't connect it to this program as it is.** Pin 15 also suits it badly, because it can be high while the ESP32 starts |

## ROS 2 on the TX2

`robot.sh` does all of it, and [SURU.md](SURU.md) explains it step by step. What it does:

- ROS 2 Humble needs Ubuntu 22.04, but the TX2 has 18.04. So it runs in a Docker container. The TX2's own system stays as it is: no new Docker, no reflash.
- Docker 18.09.7 blocks some newer system calls the wrong way, and then programs of Ubuntu 22.04 can't start threads. `robot.sh` switches this filter off with `seccomp=unconfined`. So the container is less shut off from the TX2 than usual.
- `docker build` can't switch it off. So `robot.sh install` runs a container and saves it with `docker commit`.
- The programs talk only inside the TX2. Nobody in the Wi-Fi can send `/cmd_vel`.
- The order page is open to everyone in the Wi-Fi, and the shop's page needs its key. Both use HTTP without encryption, so use only your own Wi-Fi.
- The robot's sizes, the map and the shop's key are in `~/sathi` on the TX2.

| Program | On the real robot |
| --- | --- |
| `link_node.py`, `sllidar_node` | Instead of Gazebo: sensors, `/odom`, motors, lidar |
| `slam_toolbox`, `teach.py` | Only while you draw the map |
| `map_server`, `amcl`, `place_node`, `drive_node`, `safety_node`, `delivery_node`, `web_node` | The same as in the simulation |
| `camera_node.py` | Instead of `people_node`: the same, with the TX2's own camera |

To run only the link: `python3 link_node.py --ros-args -p port:=/dev/ttyUSB0`

## Messages on the cable

One line for each message, at 115200 baud. Behind the star is a checksum: the XOR of all letters before it.
This is the format from the group's old guide. `L` and `H` are new, `O` has metres instead of counts, and `-1` means "not wired" in `E`, `T`, `P` and `L`.

| Example | From | Meaning |
| --- | --- | --- |
| `V,0.300,-0.250*7F` | TX2 | Speed ahead in m/s, turning in rad/s |
| `L,1` | TX2 | Open the box. 0: lock it when the lid is closed |
| `E,0,0,0,1` | ESP32 | No floor: front left, front right, rear left, rear right |
| `T,0,-1` | ESP32 | Bumper, red button |
| `R,-1.00,0.52,-2.00` | ESP32 | Ultrasonic left, front, right in metres. -1: nothing there. -2: no answer |
| `G,0.12,-0.05,9.79,0.000,0.010,0.020` | ESP32 | Pull in m/s², turning in rad/s |
| `P,-1,ok` | ESP32 | Battery volts, and why the motors are held |
| `L,0` | ESP32 | The box. 0: lid closed and lock shut. 1: not surely shut |
| `O,1.2034,1.1987,0.600` | ESP32 | Metres rolled since the start: left, right. Then the metres between the wheels |
| `H,1,1` | ESP32 | "I have just started": version, and the chip's reset reason |
