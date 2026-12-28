// SathiAI delivery robot: the program of the ESP32.
//
// It reads the sensors, tells the Jetson TX2 about them over the USB cable,
// and drives the motors as the TX2 asks. It has the last word: when the TX2
// goes silent, or a sensor feels danger, it stops the motors by itself.
//
// Board in the Arduino IDE: DOIT ESP32 DEVKIT V1. Speed: 115200.
// Change only config.h. To try it by hand, open the Serial Monitor and send:
//   test    show everything in plain words
//   go      drive ahead slowly for 2 seconds
//   stop    stop now
//   open    unlock the box
//   lock    lock the box, as soon as its lid is closed
#include <Arduino.h>
#include <Wire.h>
#include <esp_system.h>
#include <esp_task_wdt.h>
#include "config.h"
#include "encoders.h"
#include "motors.h"
#include "rules.h"

#if ESP_ARDUINO_VERSION_MAJOR < 3
#error "Please update 'esp32 by Espressif' to version 3 or newer in the Boards Manager"
#endif

const float TEST_SPEED = 0.1;           // m/s, for the word "go"
const float GRAVITY = 9.80665;
const int GYRO_ADDRESS = 0x68;
const int EDGES = 4, SONARS = 3;

Guard guard;
bool testMode = false;                  // plain words instead of messages
uint32_t testUntil = 0;                 // drive for the word "go" until then
bool testDriving = false;

bool bumped = false;
bool noFloor[EDGES] = {};
float sonar[SONARS] = {NOTHING_THERE, NOTHING_THERE, NOTHING_THERE};
Wheel wheels[2];                        // left, right
bool gyroWorks = false;
float gyro[6] = {};                     // pull x, y, z in m/s2, turning x, y, z in rad/s

// True once every period. Keeps its own time for each place that uses it
struct Every {
  uint32_t period;
  uint32_t last = 0;
  explicit Every(uint32_t ms) : period(ms) {}
  bool now() {
    if (millis() - last < period) return false;
    last = millis();
    return true;
  }
};

// ---- Sending ----

void sendLine(const char* text) {
  if (!testMode) Serial.printf("%s*%02X\n", text, checksum(text));
}

void sendTouch() {
  char line[48];
  snprintf(line, sizeof line, "E,%d,%d,%d,%d",
           HAVE_EDGES ? noFloor[0] : -1, HAVE_EDGES ? noFloor[1] : -1,
           HAVE_EDGES ? noFloor[2] : -1, HAVE_EDGES ? noFloor[3] : -1);
  sendLine(line);
  // The second number is for the red button. It has no wire yet
  snprintf(line, sizeof line, "T,%d,-1", HAVE_BUMPER ? bumped : -1);
  sendLine(line);
}

void sendWheels() {
  char line[48];
  snprintf(line, sizeof line, "O,%.4f,%.4f,%.3f", wheelMetres(0), wheelMetres(1), WHEELS_APART);
  sendLine(line);
}

void sendStatus() {
  char reasons[120], line[140];
  guard.status(millis(), reasons, sizeof reasons);
  // The first number is for the battery's volts. It has no wire yet
  snprintf(line, sizeof line, "P,-1,%s", reasons);
  sendLine(line);
  snprintf(line, sizeof line, "L,%d", HAVE_BOX ? guard.boxOpen() : -1);
  sendLine(line);
}

void printPlainWords() {
  char reasons[120];
  guard.status(millis(), reasons, sizeof reasons);
  Serial.printf("motors: %s (%s)", guard.moving() ? "TURNING" : "off", reasons);
  if (HAVE_BUMPER) Serial.printf("  | bumper: %s", bumped ? "PRESSED" : "free");
  if (HAVE_EDGES) {
    const char* names[EDGES] = {"front left", "front right", "rear left", "rear right"};
    for (int i = 0; i < EDGES; i++)
      Serial.printf("  | %s: %s", names[i], noFloor[i] ? "NO FLOOR" : "floor");
  }
  if (HAVE_SONARS) {
    const char* names[SONARS] = {"left", "front", "right"};
    for (int i = 0; i < SONARS; i++) {
      if (sonar[i] == NO_ANSWER) Serial.printf("  | %s: NO ANSWER", names[i]);
      else if (sonar[i] < 0) Serial.printf("  | %s: nothing there", names[i]);
      else Serial.printf("  | %s: %.0f cm", names[i], sonar[i] * 100);
    }
  }
  if (HAVE_ENCODERS)
    Serial.printf("  | wheels rolled: %.2f m left, %.2f m right", wheelMetres(0), wheelMetres(1));
  if (HAVE_GYRO) {
    if (gyroWorks) Serial.printf("  | pull: %.1f %.1f %.1f", gyro[0], gyro[1], gyro[2]);
    else Serial.print("  | gyro: NO ANSWER");
  }
  if (HAVE_BOX) Serial.printf("  | lid: %s  | box: %s", guard.lidClosed() ? "closed" : "OPEN",
                              guard.boxOpen() ? "NOT LOCKED" : "locked");
  Serial.println("");
}

// ---- Receiving ----

void onLine(char* line) {
  uint32_t now = millis();
  if (checkLine(line)) {                // a message from the TX2
    testMode = testDriving = false;
    float n[2];
    if (line[0] == 'V' && readNumbers(line + 1, n, 2)) {
      guard.command({n[0], n[1]}, now);
    } else if (line[0] == 'L' && readNumbers(line + 1, n, 1)) {
      guard.box(n[0] == 1, now);
      sendStatus();
    }
    return;
  }
  // A word that someone typed
  if (!strcmp(line, "test")) {
    testMode = true;
    Serial.println("Test mode. You can send: go, stop, open, lock");
  }
  if (!testMode) return;
  if (!strcmp(line, "go")) {
    guard.command({0, 0}, now);         // as after every stop: first a 0
    testDriving = true;
    testUntil = now + 2000;
  } else if (!strcmp(line, "stop")) {
    testDriving = false;
    guard.command({0, 0}, now);
  } else if (!strcmp(line, "open")) {
    guard.box(true, now);
    if (!HAVE_BOX) Serial.println("HAVE_BOX is 0 in config.h");
    else if (!guard.boxOpen()) Serial.println("Not while it drives");
  } else if (!strcmp(line, "lock")) {
    guard.box(false, now);
  }
}

void readSerial() {
  static char line[64];
  static size_t length = 0;
  static bool tooLong = false;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      line[length] = 0;
      if (length && !tooLong) onLine(line);
      length = 0;
      tooLong = false;
    } else if (length < sizeof line - 1) {
      line[length++] = c;
    } else {
      tooLong = true;                   // not one of ours: throw it away
    }
  }
}

// ---- Sensors ----

// Bumper, edges and lid. Two equal readings in a row count, so a spark doesn't
void readTouch() {
  static bool lastBump = false, lastEdge[EDGES] = {}, lastLid = false;
  bool changed = false;
  if (HAVE_BUMPER) {
    bool on = digitalRead(BUMPER_PIN) == BUMPER_PRESSED;
    if (on == lastBump && on != bumped) {
      bumped = on;
      changed = true;
    }
    lastBump = on;
    guard.sense(BUMPER, bumped);
  }
  if (HAVE_EDGES) {
    for (int i = 0; i < EDGES; i++) {
      bool on = digitalRead(EDGE_PINS[i]) == EDGE_NO_FLOOR;
      if (on == lastEdge[i] && on != noFloor[i]) {
        noFloor[i] = on;
        changed = true;
      }
      lastEdge[i] = on;
    }
    guard.sense(FRONT_EDGE, noFloor[0] || noFloor[1]);
    guard.sense(REAR_EDGE, noFloor[2] || noFloor[3]);
  }
  if (HAVE_BOX) {
    bool closed = digitalRead(LID_PIN) == LOW;
    guard.lid(closed && lastLid, millis());     // one "open" is enough to count
    lastLid = closed;
  }
  if (changed) sendTouch();
}

// The echo pins call this at each change, so nobody has to wait for them
volatile uint32_t echoStart[SONARS], echoEnd[SONARS];
volatile bool echoBegan[SONARS], echoDone[SONARS];

void ARDUINO_ISR_ATTR onEcho(void* which) {
  int i = (int)(intptr_t)which;
  if (digitalRead(SONAR_ECHO[i])) {
    echoStart[i] = micros();
    echoBegan[i] = true;
  } else if (echoBegan[i]) {
    echoEnd[i] = micros();
    echoDone[i] = true;
  }
}

// Read the answers to the last ping, then send the next one. 10 times a second
void readSonars() {
  static bool asked = false;
  static int stuck[SONARS] = {};
  bool close = false, silent = false;
  for (int i = 0; asked && i < SONARS; i++) {
    bool high = digitalRead(SONAR_ECHO[i]);
    if (echoDone[i]) {
      float metres = (echoEnd[i] - echoStart[i]) * 0.0001715f;
      sonar[i] = metres < 4.0f ? metres : NOTHING_THERE;
      stuck[i] = 0;
    } else if (high && ++stuck[i] < 5) {
      sonar[i] = NOTHING_THERE;         // some modules wait long for an echo
    } else {
      sonar[i] = NO_ANSWER;             // never answered, or never stops
    }
    if (sonar[i] == NO_ANSWER) silent = true;
    else if (sonar[i] >= 0 && sonar[i] < TOO_CLOSE) close = true;
  }
  if (asked) {
    guard.sense(NEAR, close);
    guard.sense(SONAR_SILENT, silent);
    char line[48];
    snprintf(line, sizeof line, "R,%.2f,%.2f,%.2f", sonar[0], sonar[1], sonar[2]);
    sendLine(line);
  }
  for (int i = 0; i < SONARS; i++) {
    echoBegan[i] = digitalRead(SONAR_ECHO[i]);      // a long one may still go on
    echoDone[i] = false;
  }
  digitalWrite(SONAR_TRIGGER, HIGH);
  delayMicroseconds(10);
  digitalWrite(SONAR_TRIGGER, LOW);
  asked = true;
}

void startGyro() {
  Wire.beginTransmission(GYRO_ADDRESS);
  Wire.write(0x6B);                     // its power register
  Wire.write(0);                        // wake up
  gyroWorks = Wire.endTransmission() == 0;
}

void readGyro() {
  static Every retry(1000);
  if (!gyroWorks) {
    if (retry.now()) startGyro();
    return;
  }
  Wire.beginTransmission(GYRO_ADDRESS);
  Wire.write(0x3B);                     // the first of its 14 numbers
  gyroWorks = Wire.endTransmission(false) == 0 && Wire.requestFrom(GYRO_ADDRESS, 14) == 14;
  if (!gyroWorks) return;
  int16_t raw[7];                       // pull x y z, temperature, turning x y z
  for (int16_t& value : raw) {
    int high = Wire.read();
    value = (int16_t)(high << 8 | Wire.read());
  }
  for (int i = 0; i < 3; i++) {
    gyro[i] = raw[i] / 16384.0f * GRAVITY;
    gyro[i + 3] = raw[i + 4] / 131.0f * DEG_TO_RAD;
  }
  char line[80];
  snprintf(line, sizeof line, "G,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f",
           gyro[0], gyro[1], gyro[2], gyro[3], gyro[4], gyro[5]);
  sendLine(line);
}

// ---- Moving ----

// Stuck or much too fast: tell the guard. It stops the motors from the next step on
void watchWheels(Wheels wanted, uint32_t now) {
  static uint32_t stuckAt = 0, fastAt = 0;
  static bool wasStuck = false, wasFast = false;
  for (int i = 0; i < 2; i++) {
    wheels[i].measure(wheelMetres(i));
    if (wheels[i].stuck(i ? wanted.right : wanted.left, now, STUCK_TIME)) {
      wasStuck = true;
      stuckAt = now;
    }
    if (fabsf(wheels[i].speed()) > TOO_FAST_SPEED) {
      wasFast = true;
      fastAt = now;
    }
  }
  // Hold on to it for a second, so that the TX2 surely hears about it
  if (now - stuckAt > 1000) wasStuck = false;
  if (now - fastAt > 1000) wasFast = false;
  guard.sense(WHEELS_STUCK, wasStuck);
  guard.sense(TOO_FAST, wasFast);
}

void moveLock() {
  if (!HAVE_BOX || guard.lock() == UNSURE) return;      // no signal: the servo stays where it is
  int pulse = guard.lock() == OPEN ? OPEN_PULSE : LOCKED_PULSE;
  ledcWrite(LOCK_PIN, pulse * 16384L / 20000);          // 14 bits for 20000 microseconds
}

void drive() {
  uint32_t now = millis();
  if (testDriving) {
    if ((int32_t)(testUntil - now) > 0) guard.command({TEST_SPEED, 0}, now);
    else testDriving = false;           // no more commands: it stops by itself
  }
  Wheels speed = wheelSpeeds(guard.update(now), WHEELS_APART);
  float left = wheelPower(speed.left, FULL_SPEED, MIN_POWER, MAX_POWER);
  float right = wheelPower(speed.right, FULL_SPEED, MIN_POWER, MAX_POWER);
  if (HAVE_ENCODERS) {
    watchWheels(speed, now);
    left = wheels[0].power(speed.left, left, MAX_POWER);
    right = wheels[1].power(speed.right, right, MAX_POWER);
  }
  setMotors(left, right);
  moveLock();

  // Tell the TX2 at once when the reasons change
  static char last[120] = "";
  char reasons[120];
  guard.status(now, reasons, sizeof reasons);
  if (strcmp(reasons, last)) {
    strcpy(last, reasons);
    sendStatus();
  }
}

void setup() {
  pinMode(LIGHT_PIN, OUTPUT);
  startMotors();                        // first of all: motors off
  setMotors(0, 0);
  Serial.setTxBufferSize(1024);
  Serial.begin(115200);

  if (!MAY_DRIVE_BACK) guard.neverBack();
  if (HAVE_ENCODERS) startEncoders();
  if (HAVE_BUMPER) pinMode(BUMPER_PIN, INPUT_PULLUP);
  if (HAVE_EDGES)                       // a loose wire reads as "no floor"
    for (int pin : EDGE_PINS) pinMode(pin, INPUT_PULLUP);
  if (HAVE_SONARS) {
    pinMode(SONAR_TRIGGER, OUTPUT);
    for (int i = 0; i < SONARS; i++) {
      pinMode(SONAR_ECHO[i], INPUT_PULLDOWN);
      attachInterruptArg(SONAR_ECHO[i], onEcho, (void*)(intptr_t)i, CHANGE);
    }
  }
  if (HAVE_GYRO) {
    Wire.begin(GYRO_SDA, GYRO_SCL);
    Wire.setTimeOut(5);                 // ms: a loose wire must not stop everything
    startGyro();
  }
  if (HAVE_BOX) {
    pinMode(LID_PIN, INPUT_PULLUP);     // a loose wire reads as "open"
    ledcAttach(LOCK_PIN, 50, 14);
    guard.addBox();
  }

  // If this program ever hangs, restart the board after 1 second
  esp_task_wdt_config_t watchdog = {};
  watchdog.timeout_ms = 1000;
  watchdog.trigger_panic = true;
  esp_task_wdt_reconfigure(&watchdog);
  enableLoopWDT();

  char line[32];                        // "I have just started", and why
  snprintf(line, sizeof line, "H,1,%d", (int)esp_reset_reason());
  sendLine(line);
}

void loop() {
  static Every touch(5), motors(20), report(50), sonars(100), gyros(50), status(500), words(500);
  readSerial();
  if (touch.now()) readTouch();
  if (motors.now()) drive();
  if (report.now()) {
    sendTouch();
    if (HAVE_ENCODERS) sendWheels();
  }
  if (HAVE_SONARS && sonars.now()) readSonars();
  if (HAVE_GYRO && gyros.now()) readGyro();
  if (status.now()) sendStatus();
  if (testMode && words.now()) printPlainWords();
  delay(1);
}
