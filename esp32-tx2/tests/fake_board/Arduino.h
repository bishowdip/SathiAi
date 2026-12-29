// A pretend ESP32, so that the real program can run on a Linux computer.
// Its serial port is a pseudo terminal. The first line printed is its name.
// Pins are set from the standard input: "pin 17 0", "sonar 1 0.30", "i2c 1", "enc 4000 3990"
#pragma once
#include <fcntl.h>
#include <initializer_list>
#include <math.h>
#include <pty.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#define ESP_ARDUINO_VERSION_MAJOR 3
#define ARDUINO_ISR_ATTR
#define PI 3.14159265358979
#define DEG_TO_RAD 0.017453292519943295
enum { LOW, HIGH };
enum { INPUT, OUTPUT, INPUT_PULLUP, INPUT_PULLDOWN };
enum { CHANGE = 3 };

inline int levels[40], duties[40];
inline double echoes[40];                       // metres. -1: no echo, -2: broken
inline void (*handlers[40])(void*);
inline void* arguments[40];
inline bool i2cWorks = false;

inline uint32_t micros() {
  timespec t;
  clock_gettime(CLOCK_MONOTONIC, &t);
  return (uint32_t)(t.tv_sec * 1000000ull + t.tv_nsec / 1000);
}
inline uint32_t millis() {
  timespec t;
  clock_gettime(CLOCK_MONOTONIC, &t);
  return (uint32_t)(t.tv_sec * 1000ull + t.tv_nsec / 1000000);
}
inline void delayMicroseconds(int us) { usleep(us); }
inline void pinMode(int pin, int mode) {
  if (mode == INPUT_PULLUP) levels[pin] = HIGH;
  if (mode == INPUT_PULLDOWN) levels[pin] = LOW;
}
inline int digitalRead(int pin) { return levels[pin]; }
inline void report(const char* what, int pin, int value) {
  printf("%u %s %d %d\n", millis(), what, pin, value);
  fflush(stdout);
}
inline void attachInterruptArg(int pin, void (*handler)(void*), void* argument, int) {
  handlers[pin] = handler;
  arguments[pin] = argument;
  echoes[pin] = -1;
}
struct Edge { uint32_t at; int pin, level; bool waiting; };
inline Edge pending[80];
inline void later(uint32_t us, int pin, int level) {
  for (Edge& edge : pending)
    if (!edge.waiting) { edge = {micros() + us, pin, level, true}; return; }
}
inline void digitalWrite(int pin, int level) {
  if (levels[pin] == level) return;
  levels[pin] = level;
  if (pin == 16 && level == LOW) {              // the trigger of the sonars
    for (int echo = 0; echo < 40; echo++) {
      if (!handlers[echo] || echoes[echo] == -2 || levels[echo]) continue;
      later(300, echo, HIGH);
      later(300 + (echoes[echo] < 0 ? 180000 : (uint32_t)(echoes[echo] / 0.0001715)), echo, LOW);
    }
  } else if (pin != 16) {
    report("pin", pin, level);
  }
}
inline bool ledcAttach(int, int, int) { return true; }
inline void ledcWrite(int pin, int duty) {
  if (duties[pin] == duty) return;
  duties[pin] = duty;
  report("pwm", pin, duty);
}
inline void enableLoopWDT() {}

struct FakeSerial {
  int port = -1;
  void setTxBufferSize(int) {}
  void begin(int) {
    int other;
    char name[100];
    openpty(&port, &other, name, nullptr, nullptr);
    termios raw;
    tcgetattr(other, &raw);
    cfmakeraw(&raw);
    tcsetattr(other, TCSANOW, &raw);
    fcntl(port, F_SETFL, O_NONBLOCK);
    ::printf("%s\n", name);     // not our own printf below
    fflush(stdout);
  }
  int next = -1;
  int available() {
    unsigned char c;
    if (next < 0 && ::read(port, &c, 1) == 1) next = c;
    return next >= 0;
  }
  int read() { int c = next; next = -1; return c; }
  void print(const char* text) { if (::write(port, text, strlen(text)) < 0) {} }
  void println(const char* text) { print(text); print("\n"); }
  void printf(const char* format, ...) {
    char text[300];
    va_list list;
    va_start(list, format);
    vsnprintf(text, sizeof text, format, list);
    va_end(list);
    print(text);
  }
};
inline FakeSerial Serial;
