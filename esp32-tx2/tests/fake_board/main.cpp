#include <Arduino.h>
inline void delay(int);
#include "sathi_esp32.ino"

inline void delay(int ms) {
  uint32_t end = millis() + ms;
  do {
    for (Edge& edge : pending) {
      if (!edge.waiting || (int32_t)(micros() - edge.at) < 0) continue;
      edge.waiting = false;
      levels[edge.pin] = edge.level;
      handlers[edge.pin](arguments[edge.pin]);
    }
    usleep(100);
  } while (millis() < end);
}

int main() {
  setup();
  fcntl(0, F_SETFL, O_NONBLOCK);
  char text[200];
  while (true) {
    loop();
    ssize_t size = ::read(0, text, sizeof text - 1);
    if (size == 0) return 0;                        // the test has ended
    if (size < 0) continue;
    text[size] = 0;
    for (char* line = strtok(text, "\n"); line; line = strtok(nullptr, "\n")) {
      int pin, level;
      double metres;
      if (sscanf(line, "pin %d %d", &pin, &level) == 2) levels[pin] = level;
      if (sscanf(line, "sonar %d %lf", &pin, &metres) == 2) echoes[pin] = metres;
      if (sscanf(line, "i2c %d", &level) == 1) i2cWorks = level;
      printf("%u did %s\n", millis(), line);
      fflush(stdout);
    }
  }
}
