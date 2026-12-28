# ROS 2 topics between the TX2 and the ESP32

The simulation and the real robot use the same names, types and units. So the driving programs
cannot tell which of the two they are talking to.

On the real robot, `tx2/link_node.py` carries these topics over the USB cable.
In Gazebo, a "virtual ESP32" must do the same job. The old one,
[virtual_esp32.py](https://github.com/bishowdip/SathiAi/blob/25e19a4/companion_robot/companion_robot/virtual_esp32.py),
is a good start. The names come from the group's old programs, except the two `/box` topics, which are new.

Units: metres, seconds, radians. x is ahead, y is to the robot's own left, z is up.

## To the ESP32

| Topic | Type | Meaning |
| --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/Twist` | `linear.x` in m/s (+ is ahead), `angular.z` in rad/s (+ is left). Send it 20 times a second, also when it is 0 |
| `/box/unlock` | `std_msgs/Bool` | true: open the lock. false: lock it as soon as the lid is closed. Send it once, then watch `/box/unlocked` |

## From the ESP32

| Topic | Type | How often | Meaning |
| --- | --- | --- | --- |
| `/sonar/left`, `/sonar/front`, `/sonar/right` | `sensor_msgs/Range` | 10 Hz | Metres to the nearest thing, 0.02 to 4.0. `inf`: nothing there. Frames `sonar_left`, `sonar_front`, `sonar_right` |
| `/edge/front_left`, `/edge/front_right`, `/edge/rear_left`, `/edge/rear_right` | `std_msgs/Bool` | 20 Hz | true: no floor under this corner |
| `/bumper` | `std_msgs/Bool` | 20 Hz | true: a crash sensor is pressed |
| `/imu` | `sensor_msgs/Imu` | 20 Hz | Pull in m/s² (about +9.8 on z when level), turning in rad/s. No orientation. Frame `imu_link` |
| `/box/unlocked` | `std_msgs/Bool` | 2 Hz, and at once on a change | false only when the lid switch says "closed" **and** the lock is shut. Otherwise true |
| `/board/status` | `std_msgs/String` | 2 Hz, and at once on a change | `ok`, or why the motors are held |

A sensor that is not wired or does not answer sends **nothing**. Silence means "I don't know", not "all is well".

The real lid has no motor: the customer closes it by hand. A lid motor, as in the simulation, must have closed
the lid before the switch can say so. The lock has no feedback wire, so "shut" means that the servo had 0.5 s to move.

A robot without a wired box (`HAVE_BOX` is 0) sends no `/box/unlocked`. A delivery program must not drive then.

## Not from the real board yet

| Topic | Type | Why it is missing |
| --- | --- | --- |
| `/odom` | `nav_msgs/Odometry` | The motors have no encoders yet. The simulation should give it, because Nav2 needs it |
| `/battery` | `sensor_msgs/BatteryState` | No battery and no wire to measure it |
| `/estop` | `std_msgs/Bool` | No red button yet |
| `/beep` | `std_msgs/UInt8` | The buzzer needs a transistor |
| `/scan` | `sensor_msgs/LaserScan` | The lidar has its own USB cable and its own driver. Frame `laser_frame` |

## Rules that the ESP32 keeps by itself

| It happens | The ESP32 does |
| --- | --- |
| No `/cmd_vel` for 0.2 s | Slows down to 0 (at most 0.2 s more) and holds. Status: `no command` |
| Crash sensor pressed | Cuts the motors at once. Only straight back, at most 0.1 m/s. Status: `bumper` |
| No floor in front | The same. Status: `front edge` |
| No floor behind | Cuts the motors. Only straight ahead, at most 0.1 m/s. Status: `rear edge` |
| Something nearer than 0.15 m, or an ultrasonic sensor that does not answer | Only straight back, at most 0.1 m/s. Status: `too close` or `sonar silent` |
| The box is not surely shut | Holds the motors at 0. Status: `box open` |
| Asked to lock | Waits until the lid has been closed for 0.3 s, shuts the lock, waits 0.5 s more, and only then frees the motors |
| The lid opens while the box is locked | Cuts the motors at once. It needs a new `/box/unlock` false after the lid is closed |
| Asked to unlock while it drives | Refuses. The lock stays shut |

After `no command`, `bumper`, `front edge` or `rear edge`, the ESP32 stays careful until the danger is gone
**and** one `/cmd_vel` with speed 0 has come. Until then the status can be `waiting for speed 0`. So the robot never starts again by surprise.
This rule is new. The old virtual ESP32 does not have it.

Limits: 0.3 m/s ahead and back, 1.0 rad/s turning. Speeding up 0.5 m/s², braking 1.5 m/s².
Turning: 2.0 rad/s² up, 4.0 rad/s² down.
