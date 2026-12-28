// The only file that you need to change.
//
// Everything starts switched off, so the program runs on a bare ESP32 with
// only its USB cable. When you have wired and tested a part, change its 0 to 1.
#pragma once

// ---- Which parts are wired? 0 = no, 1 = yes ----
#define HAVE_BUMPER 0       // the 2 crash sensors
#define HAVE_EDGES  0       // the 4 infrared sensors, looking down at the floor
#define HAVE_SONARS 0       // the 3 ultrasonic sensors
#define HAVE_GYRO   0       // the small blue motion sensor
#define HAVE_ENCODERS 0     // the 2 encoders that count the turns of the back wheels
#define HAVE_BOX    0       // the parcel box: the servo that locks it, AND the switch at its lid

// ---- Which motor driver? ----
#define MOTORS_NONE     0   // no motors. The blue light on the board shows when they would turn
#define MOTORS_TWO_PWM  1   // L298N or BTS7960: two signal wires for each motor, and an enable wire
#define MOTORS_PWM_DIR  2   // Cytron MDDS30 or MDD10A: one speed wire and one direction wire for each motor
#define MOTORS MOTORS_NONE

// ---- Pins: the numbers printed on the ESP32 as D27, D33 and so on ----
// Pin 16 is printed as RX2 and pin 17 as TX2. That TX2 is not the Jetson.
// They are the same as in the group's table tests.
//                               TWO_PWM            PWM_DIR
const int LEFT_A = 27;      //   left IN1           left PWM
const int LEFT_B = 33;      //   left IN2           left DIR
const int RIGHT_A = 25;     //   right IN3          right PWM
const int RIGHT_B = 26;     //   right IN4          right DIR
const int MOTOR_ENABLE = 32;  // ENA and ENB       not used
// 10 kilo-ohm from pin 32 to GND keeps the motors off while the ESP32 starts.
// With PWM_DIR, put one on each PWM wire instead: pins 27 and 25.

const int BUMPER_PIN = 17;                  // both crash sensors share this pin
const int EDGE_PINS[4] = {4, 13, 14, 5};    // front left, front right, rear left, rear right
const int SONAR_TRIGGER = 16;               // goes to all three ultrasonic sensors
const int SONAR_ECHO[3] = {23, 19, 18};     // left, front, right. Each one through its resistors!
const int GYRO_SDA = 21, GYRO_SCL = 22;
const int LOCK_PIN = 15;                    // the servo's signal wire
const int LID_PIN = 12;                     // the lid switch. Its other wire goes to GND
// Use a bare switch at the lid, not a crash sensor board: its resistor could keep
// pin 12 high, and then the ESP32 may not start.
const int LEFT_ENCODER_A = 36, LEFT_ENCODER_B = 39;     // printed as VP and VN
const int RIGHT_ENCODER_A = 34, RIGHT_ENCODER_B = 35;
// Each of these four needs its own 10 kilo-ohm resistor to 3V3. Never to 5 V.
const int LIGHT_PIN = 2;                    // the blue light on the board

// ---- Numbers to measure on the real robot ----
// GUESS = seen in the photos only. Measure it!
const float WHEEL_DIAMETER = 0.26;  // GUESS: metres, height of a back wheel
const float WHEELS_APART = 0.60;    // GUESS: metres between the middles of the two back wheels
const float COUNTS_PER_TURN = 4000; // encoder pulses in one turn of the WHEEL, times 4
const float FULL_SPEED = 0.50;      // GUESS: m/s when a motor gets full power
const float MIN_POWER = 0.00;       // the smallest power that turns a wheel, 0 to 0.40
#if MOTORS == MOTORS_PWM_DIR
const float MAX_POWER = 0.30;       // the heavy frame: the least that still moves it, 0 to 1
#else
const float MAX_POWER = 0.50;       // never more than this, 0 to 1. Protects small motors
#endif
const int STUCK_TIME = 500;         // ms: a wheel that gets power but doesn't turn is stuck
const bool MAY_DRIVE_BACK = false;  // true only when it has a bumper and sensors at the back
const bool LEFT_BACKWARDS = false;  // true if this wheel turns the wrong way
const bool RIGHT_BACKWARDS = false;
const bool LEFT_ENCODER_BACKWARDS = false;    // true if it counts down when the wheel rolls ahead
const bool RIGHT_ENCODER_BACKWARDS = false;
const int LOCKED_PULSE = 1000;      // microseconds: where the servo locks the box
const int OPEN_PULSE = 2000;        // microseconds: where the servo opens it

// ---- What the sensors say ----
const int BUMPER_PRESSED = LOW;     // change to HIGH if "pressed" and "free" are swapped
const int EDGE_NO_FLOOR = HIGH;     // change to LOW if "floor" and "NO FLOOR" are swapped
// The lid switch must be pressed (joined to GND) while the lid is closed. Then a
// loose wire counts as an open lid. So there is nothing to swap here.
