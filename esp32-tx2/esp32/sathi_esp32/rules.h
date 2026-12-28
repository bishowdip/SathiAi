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
const float TOP_SPEED = 0.3;            // m/s, for the robot and for each wheel. From here it stops in 0.2 s
const float TOO_FAST_SPEED = 0.42;      // m/s: a wheel that really turns this fast is out of control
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
enum Hold : uint16_t {
  NO_COMMAND = 1, BUMPER = 2, FRONT_EDGE = 4, REAR_EDGE = 8,
  NEAR = 16, SONAR_SILENT = 32, BOX_OPEN = 64,
  WHEELS_STUCK = 128, TOO_FAST = 256
};
// These stay until the danger is gone AND a speed of 0 has come
const uint16_t STAYS = NO_COMMAND | BUMPER | FRONT_EDGE | REAR_EDGE | WHEELS_STUCK | TOO_FAST;
const uint16_t STAND_STILL = NO_COMMAND | BOX_OPEN | WHEELS_STUCK | TOO_FAST;
const uint16_t NOT_AHEAD = BUMPER | FRONT_EDGE | NEAR | SONAR_SILENT;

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
inline Motion allowed(Motion wanted, uint16_t holds) {
  if (holds & STAND_STILL) return {0, 0};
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

struct Wheels {
  float left, right;    // m/s
};

// The speed of each wheel. If one would be faster than TOP_SPEED, both get slower,
// so the robot still drives the same curve
inline Wheels wheelSpeeds(Motion motion, float wheelsApart) {
  float side = motion.turning * wheelsApart / 2;
  float fastest = fabsf(motion.forward) + fabsf(side);
  float part = fastest > TOP_SPEED ? TOP_SPEED / fastest : 1;
  return {(motion.forward - side) * part, (motion.forward + side) * part};
}

// Measures one wheel, keeps it at its speed, and notices when it is stuck
class Wheel {
 public:
  // Call this every PERIOD with the metres that the encoder has counted
  void measure(float metres) {
    speed_ = (metres - old_[at_]) / (PERIOD * STEPS);
    if (steps_ < STEPS) {               // not enough to know a speed yet
      steps_++;
      speed_ = 0;
    }
    old_[at_] = metres;
    at_ = (at_ + 1) % STEPS;
  }
  float speed() const { return speed_; }

  // The power for this wheel: a first guess, corrected by what the encoder says
  float power(float wanted, float guess, float maxPower) {
    // What it learned at one speed also fits a slower one, in proportion. Not the other direction
    if (wanted * last_ <= 0) extra_ = 0;
    else if (fabsf(wanted) < fabsf(last_)) extra_ *= wanted / last_;
    last_ = wanted;
    if (wanted == 0) return 0;
    float missing = wanted - speed_;
    float more = 3 * missing;           // power per second
    if (!turns(wanted)) more = copysignf(1, wanted);    // a heavy robot needs a push to begin
    extra_ = limit(extra_ + more * PERIOD, -maxPower, maxPower);
    float power = guess + 0.5f * missing + extra_;
    return wanted > 0 ? limit(power, 0, maxPower) : limit(power, -maxPower, 0);
  }

  // True after it should have turned for this long, but didn't, or turned the wrong way
  bool stuck(float wanted, uint32_t now, uint32_t time) {
    if (fabsf(wanted) < 0.03f || turns(wanted)) since_ = now;
    return now - since_ >= time;
  }

 private:
  bool turns(float wanted) const { return wanted > 0 ? speed_ > 0.01f : speed_ < -0.01f; }

  static const int STEPS = 5;           // 0.1 s
  float old_[STEPS] = {}, speed_ = 0, extra_ = 0, last_ = 0;
  int at_ = 0, steps_ = 0;
  uint32_t since_ = 0;
};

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
  void sense(uint16_t danger, bool on) {
    sensed_ = on ? sensed_ | danger : sensed_ & ~danger;
    if (on) stays_ |= danger & STAYS;
  }

  // This robot has nothing at its back that could feel a danger
  void neverBack() { mayBack_ = false; }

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
    uint16_t active = dangers(now);
    stays_ |= active & STAYS;
    uint16_t holds = active | stays_;
    Motion goal = allowed(wanted_, holds);
    if (!mayBack_ && goal.forward < 0) goal.forward = 0;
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
                                        "too close", "sonar silent", "box open", "wheels stuck",
                                        "too fast"};
    uint16_t active = dangers(now);
    uint16_t holds = active | stays_;
    text[0] = 0;
    for (int i = 0; i < 9; i++) {
      if (!(holds & (1 << i))) continue;
      const char* name = NAMES[i];
      if (i == 0 && !(active & NO_COMMAND)) name = "waiting for speed 0";
      size_t used = strlen(text);
      snprintf(text + used, size - used, "%s%s", used ? " + " : "", name);
    }
    if (!text[0]) snprintf(text, size, "ok");
  }

 private:
  uint16_t dangers(uint32_t now) const {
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
  uint16_t sensed_ = 0;
  uint16_t stays_ = NO_COMMAND;
  bool mayBack_ = true;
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
