// The motor driver. To use another one, only this file and config.h change.
//
// setMotors(left, right) takes the power of each wheel, from -1 (full speed
// back) over 0 (off) to 1 (full speed ahead).
#pragma once
#include <Arduino.h>
#include "config.h"

const int PWM_STEPS = 1023;         // 10 bits

#if MOTORS == MOTORS_TWO_PWM
const int PWM_FREQUENCY = 1000;     // Hz. The L298N is too slow for much more

inline void startMotors() {
  pinMode(MOTOR_ENABLE, OUTPUT);
  digitalWrite(MOTOR_ENABLE, LOW);
  for (int pin : {LEFT_A, LEFT_B, RIGHT_A, RIGHT_B}) {
    ledcAttach(pin, PWM_FREQUENCY, 10);
    ledcWrite(pin, 0);
  }
}

inline void setOne(int pinA, int pinB, float power) {
  int steps = (int)(fabsf(power) * PWM_STEPS);
  // First switch one side off, then the other one on: never both together
  ledcWrite(power > 0 ? pinB : pinA, 0);
  ledcWrite(power > 0 ? pinA : pinB, steps);
}

inline void driveMotors(float left, float right) {
  setOne(LEFT_A, LEFT_B, left);
  setOne(RIGHT_A, RIGHT_B, right);
  digitalWrite(MOTOR_ENABLE, left != 0 || right != 0);
}

#elif MOTORS == MOTORS_PWM_DIR
const int PWM_FREQUENCY = 16000;    // Hz, too high to hear. The Cytron boards allow up to 20000

inline void startMotors() {
  for (int pin : {LEFT_A, RIGHT_A}) {
    ledcAttach(pin, PWM_FREQUENCY, 10);
    ledcWrite(pin, 0);
  }
  pinMode(LEFT_B, OUTPUT);
  pinMode(RIGHT_B, OUTPUT);
}

inline void setOne(int pwmPin, int directionPin, float power) {
  digitalWrite(directionPin, power < 0);
  ledcWrite(pwmPin, (int)(fabsf(power) * PWM_STEPS));
}

inline void driveMotors(float left, float right) {
  setOne(LEFT_A, LEFT_B, left);
  setOne(RIGHT_A, RIGHT_B, right);
}

#else
inline void startMotors() {}
inline void driveMotors(float, float) {}
#endif

inline void setMotors(float left, float right) {
  driveMotors(LEFT_BACKWARDS ? -left : left, RIGHT_BACKWARDS ? -right : right);
  digitalWrite(LIGHT_PIN, left != 0 || right != 0);     // the blue light: "the wheels turn"
}
