// The rules of the ESP32: what it understands, and when it stops the motors.
//
// Nothing here touches a pin, so these rules can also be tested on a computer.
// They follow virtual_esp32.py from the group's simulation.
#pragma once
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

const float PERIOD = 0.02;              // seconds between two motor commands
const uint32_t COMMAND_TIMEOUT = 200;   // ms without a command before the motors stop
const float TOP_SPEED = 0.3;            // m/s. From here it stops in 0.2 s
const float TOP_TURN = 1.0;             // rad/s
const float SLOW = 0.1;                 // m/s, to move away from a danger
const float SPEED_UP = 0.5, BRAKE = 1.5;            // m/s per second
const float TURN_UP = 2.0, TURN_BRAKE = 4.0;        // rad/s per second
const uint32_t LID_TIME = 300;          // ms that the lid must stay closed before the lock shuts
const uint32_t LOCK_TIME = 500;         // ms that the lock needs to shut
const float TOO_CLOSE = 0.15;           // metres, for the ultrasonic sensors

// What an ultrasonic sensor can say instead of a distance
const float NOTHING_THERE = -1;         // it heard no echo
const float NO_ANSWER = -2;             // it does not work, or a wire is loose

// Reasons to hold the motors
enum Hold : uint8_t {
  NO_COMMAND = 1, BUMPER = 2, FRONT_EDGE = 4, REAR_EDGE = 8,
  NEAR = 16, SONAR_SILENT = 32, BOX_OPEN = 64
};
// These stay until the danger is gone AND a speed of 0 has come
const uint8_t STAYS = NO_COMMAND | BUMPER | FRONT_EDGE | REAR_EDGE;
const uint8_t NOT_AHEAD = BUMPER | FRONT_EDGE | NEAR | SONAR_SILENT;

inline float limit(float value, float low, float high) {
  return value < low ? low : value > high ? high : value;
}

// Where the lock is. UNSURE: the board has just started and hasn't moved it yet
enum Lock : uint8_t { UNSURE, OPEN, SHUT };

struct Motion {
  float forward;    // m/s, + is ahead
  float turning;    // rad/s, + is to the left
};

// The speeds that the motors may have, for these reasons to hold
inline Motion allowed(Motion wanted, uint8_t holds) {
  if (holds & (NO_COMMAND | BOX_OPEN)) return {0, 0};
  if (holds) {
    float fastest = (holds & NOT_AHEAD) ? 0 : SLOW;
    float slowest = (holds & REAR_EDGE) ? 0 : -SLOW;
    return {limit(wanted.forward, slowest, fastest), 0};
  }
  return {limit(wanted.forward, -TOP_SPEED, TOP_SPEED),
          limit(wanted.turning, -TOP_TURN, TOP_TURN)};
}

// The next speed on the way to the wanted one, without a jerk
inline float ramp(float speed, float wanted, float up, float brake) {
  bool slower = fabsf(wanted) < fabsf(speed) || wanted * speed < 0;
  float step = (slower ? brake : up) * PERIOD;
  return speed + limit(wanted - speed, -step, step);
}

// The next speed when there is danger: braking happens at once
inline float cut(float speed, float wanted) {
  if (wanted * speed <= 0) return 0;
  return fabsf(wanted) < fabsf(speed) ? wanted : speed;
}

// -1 to 1 for the motor driver, from a wheel's speed in m/s
inline float wheelPower(float speed, float fullSpeed, float minPower, float maxPower) {
  if (fabsf(speed) < 0.001f) return 0;
  float power = minPower + (1 - minPower) * fabsf(speed) / fullSpeed;
  return copysignf(limit(power, 0, maxPower), speed);
}

// Remembers what is wrong, and decides how fast the robot may go
class Guard {
 public:
  void command(Motion speed, uint32_t now) {
    wanted_ = speed;
    commandTime_ = now;
    heard_ = true;
    if (speed.forward == 0 && speed.turning == 0) stays_ &= dangers(now);
  }

  // Tell it what the sensors feel: true = danger
  void sense(uint8_t danger, bool on) {
    sensed_ = on ? sensed_ | danger : sensed_ & ~danger;
    if (on) stays_ |= danger & STAYS;
  }

  // This robot has a box. It counts as open until lid() has found it shut
  void addBox() {
    hasBox_ = shutIt_ = true;
    sensed_ |= BOX_OPEN;
  }

  // Someone asks to open or to lock the box. It refuses to open while the robot
  // moves. Locking waits for the lid, and the motors wait for the lock
  void box(bool open, uint32_t now) {
    if (!hasBox_ || (open && !mayOpen(now))) return;
    if (!open && !boxOpen()) return;                // it is locked already
    shutIt_ = !open;
    if (open) {
      lock_ = OPEN;
      sensed_ |= BOX_OPEN;
    }
  }

  // Tell it again and again what the lid switch feels
  void lid(bool closed, uint32_t now) {
    if (!closed) {
      // Open although it was locked: forced, or a loose wire. Someone must look
      if (!boxOpen()) shutIt_ = false;
      sensed_ |= BOX_OPEN;
      lidClosed_ = false;
      return;
    }
    if (!lidClosed_) {
      lidClosed_ = true;
      lidTime_ = now;
    }
    if (!shutIt_ || !boxOpen() || now - lidTime_ < LID_TIME) return;
    if (lock_ != SHUT) {
      lock_ = SHUT;
      lockTime_ = now;
    }
    if (now - lidTime_ >= LID_TIME + LOCK_TIME && now - lockTime_ >= LOCK_TIME)
      sensed_ &= ~BOX_OPEN;
  }
  bool boxOpen() const { return sensed_ & BOX_OPEN; }   // false: lid and lock are shut
  bool lidClosed() const { return lidClosed_; }
  Lock lock() const { return lock_; }

  // Call this every PERIOD. Returns the speed for the motors
  Motion update(uint32_t now) {
    uint8_t active = dangers(now);
    stays_ |= active & STAYS;
    uint8_t holds = active | stays_;
    Motion goal = allowed(wanted_, holds);
    if (holds & ~NO_COMMAND) {
      motion_.forward = cut(motion_.forward, goal.forward);
      motion_.turning = cut(motion_.turning, goal.turning);
    }
    motion_.forward = ramp(motion_.forward, goal.forward, SPEED_UP, BRAKE);
    motion_.turning = ramp(motion_.turning, goal.turning, TURN_UP, TURN_BRAKE);
    return motion_;
  }

  bool moving() const { return motion_.forward != 0 || motion_.turning != 0; }

  // "ok", or all reasons to hold the motors
  void status(uint32_t now, char* text, size_t size) const {
    static const char* const NAMES[] = {"no command", "bumper", "front edge", "rear edge",
                                        "too close", "sonar silent", "box open"};
    uint8_t active = dangers(now);
    uint8_t holds = active | stays_;
    text[0] = 0;
    for (int i = 0; i < 7; i++) {
      if (!(holds & (1 << i))) continue;
      const char* name = NAMES[i];
      if (i == 0 && !(active & NO_COMMAND)) name = "waiting for speed 0";
      size_t used = strlen(text);
      snprintf(text + used, size - used, "%s%s", used ? " + " : "", name);
    }
    if (!text[0]) snprintf(text, size, "ok");
  }

 private:
  uint8_t dangers(uint32_t now) const {
    bool silent = !heard_ || now - commandTime_ > COMMAND_TIMEOUT;
    return sensed_ | (silent ? NO_COMMAND : 0);
  }
  bool mayOpen(uint32_t now) const {
    if (moving()) return false;
    bool asksToDrive = wanted_.forward != 0 || wanted_.turning != 0;
    return (dangers(now) & NO_COMMAND) || !asksToDrive;
  }

  Motion wanted_ = {0, 0}, motion_ = {0, 0};
  uint32_t commandTime_ = 0;
  bool heard_ = false;
  uint8_t sensed_ = 0;
  uint8_t stays_ = NO_COMMAND;
  bool hasBox_ = false, shutIt_ = false, lidClosed_ = false;
  Lock lock_ = UNSURE;
  uint32_t lidTime_ = 0, lockTime_ = 0;
};

// ---- Messages on the USB cable: "V,0.300,-0.250*7F" ----

// XOR of all letters, as in the lines of a GPS
inline uint8_t checksum(const char* text) {
  uint8_t sum = 0;
  while (*text) sum ^= (uint8_t)*text++;
  return sum;
}

// Cut off the checksum. Returns false if it is missing or wrong
inline bool checkLine(char* line) {
  char* star = strrchr(line, '*');
  if (!star || strlen(star) != 3) return false;
  char* end;
  long sum = strtol(star + 1, &end, 16);
  if (*end) return false;
  *star = 0;
  return sum == checksum(line);
}

// Read the numbers behind the first comma. Returns false if anything is strange
inline bool readNumbers(const char* text, float* numbers, int count) {
  for (int i = 0; i < count; i++) {
    if (*text++ != ',') return false;
    char* end;
    numbers[i] = strtof(text, &end);
    if (end == text || !isfinite(numbers[i])) return false;
    text = end;
  }
  return *text == 0;
}
