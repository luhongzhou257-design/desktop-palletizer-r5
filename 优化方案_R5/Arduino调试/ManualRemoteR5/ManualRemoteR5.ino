#include <Servo.h>
#include <string.h>

constexpr uint8_t axisCount = 3;
constexpr uint8_t pins[] = {9, 10, 11};
constexpr int gripUs = 600;
constexpr int releaseUs = 800;
constexpr int maxJogUs = 20;
constexpr int rampUs = 4;
constexpr unsigned long rampMs = 20;
constexpr unsigned long linkTimeoutMs = 700;
constexpr unsigned long testOutputMs = 1000;

enum Mode : uint8_t { Idle, Test, Work };
Mode mode = Idle;
Servo servos[axisCount];
int minimumUs[axisCount], maximumUs[axisCount], startUs[axisCount];
int outputUs[axisCount], targetUs[axisCount];
uint8_t outputMask = 0;
unsigned long lastPing = 0, testStart = 0, lastRamp = 0;
char line[68];
uint8_t length = 0;
bool badLine = false;

void stopOutputs() {
  for (uint8_t axis = 0; axis < axisCount; ++axis) {
    if (servos[axis].attached()) servos[axis].detach();
    digitalWrite(pins[axis], LOW);
    outputUs[axis] = targetUs[axis] = 0;
  }
  outputMask = 0;
  mode = Idle;
}

uint8_t busyMask() {
  uint8_t mask = 0;
  for (uint8_t axis = 0; axis < axisCount; ++axis) {
    if (outputUs[axis] != targetUs[axis]) mask |= 1 << axis;
  }
  return mask;
}

void printState(const char *acknowledgement) {
  if (acknowledgement) {
    Serial.print(F("ACK "));
    Serial.print(acknowledgement);
    Serial.print(' ');
  } else {
    Serial.print(F("STATE "));
  }
  Serial.print(static_cast<int>(mode));
  Serial.print(' ');
  Serial.print(outputMask);
  Serial.print(' ');
  Serial.print(busyMask());
  for (int target : targetUs) {
    Serial.print(' ');
    Serial.print(target);
  }
  Serial.println();
}

void checkTimeouts() {
  const unsigned long now = millis();
  if (mode == Idle) return;
  if (now - lastPing >= linkTimeoutMs) {
    stopOutputs();
    Serial.println(F("TIMEOUT LINK"));
    printState(nullptr);
  } else if (mode == Test && now - testStart >= testOutputMs) {
    stopOutputs();
    Serial.println(F("TIMEOUT TEST"));
    printState(nullptr);
  }
}

bool readNumber(const char *token, int &number) {
  if (token == nullptr) return false;
  const bool negative = *token == '-';
  if (negative) ++token;
  if (!*token) return false;
  int value = 0;
  uint8_t digits = 0;
  for (; *token; ++token) {
    if (*token < '0' || *token > '9' || ++digits > 4) return false;
    value = value * 10 + (*token - '0');
  }
  number = negative ? -value : value;
  return true;
}

bool readAxis(const char *token, uint8_t &axis) {
  if (!token || token[0] < '1' || token[0] > '3' || token[1] != '\0') return false;
  axis = token[0] - '1';
  return true;
}

bool readRange(uint8_t axis) {
  return readNumber(strtok(nullptr, " "), minimumUs[axis]) &&
         readNumber(strtok(nullptr, " "), startUs[axis]) &&
         readNumber(strtok(nullptr, " "), maximumUs[axis]) &&
         minimumUs[axis] >= MIN_PULSE_WIDTH && maximumUs[axis] <= MAX_PULSE_WIDTH &&
         minimumUs[axis] < maximumUs[axis] &&
         startUs[axis] >= minimumUs[axis] && startUs[axis] <= maximumUs[axis];
}

void armAxis(uint8_t axis, int pulse) {
  // Preload the channel before the first pulse. The mechanism must already be near this position.
  servos[axis].writeMicroseconds(pulse);
  servos[axis].attach(pins[axis]);
  outputUs[axis] = targetUs[axis] = pulse;
  outputMask |= 1 << axis;
}

bool beginWork() {
  if (mode != Idle) return false;
  for (uint8_t axis = 0; axis < axisCount; ++axis) {
    if (!readRange(axis)) return false;
  }
  if (strtok(nullptr, " ")) return false;
  mode = Work;
  lastPing = millis();
  return true;
}

bool handleCommand() {
  char *command = strtok(line, " ");
  if (!command) return true;
  if (strcmp(command, "WORK") == 0) {
    if (!beginWork()) return false;
    printState(command);
    return true;
  }
  const char *first = strtok(nullptr, " ");
  if (strcmp(command, "TEST") == 0) {
    uint8_t axis;
    if (mode != Idle || !readAxis(first, axis) || !readRange(axis) || strtok(nullptr, " ")) return false;
    mode = Test;
    lastPing = testStart = millis();
    armAxis(axis, startUs[axis]);
    printState(command);
    return true;
  }
  const char *second = strtok(nullptr, " ");
  if (strtok(nullptr, " ")) return false;
  if (!first) {
    if (strcmp(command, "HELLO") == 0) {
      Serial.println(F("R5REMOTE 1"));
      return true;
    }
    if (strcmp(command, "STOP") == 0) {
      stopOutputs();
    } else if (strcmp(command, "PING") == 0) {
      lastPing = millis();
      printState(nullptr);
      return true;
    } else {
      return false;
    }
  } else if (strcmp(command, "GRIP") == 0) {
    int pulse;
    if (mode != Work || second || !(outputMask & 4) || busyMask() || !readNumber(first, pulse) ||
        (pulse != gripUs && pulse != releaseUs) ||
        pulse < minimumUs[2] || pulse > maximumUs[2]) return false;
    targetUs[2] = pulse;
  } else {
    uint8_t axis;
    int value;
    if (!readAxis(first, axis)) return false;
    if (strcmp(command, "ARM") == 0) {
      if (mode != Work || second || (outputMask & (1 << axis)) || busyMask()) return false;
      armAxis(axis, startUs[axis]);
    } else if (strcmp(command, "JOG") == 0) {
      if (!(outputMask & (1 << axis)) || busyMask() || !readNumber(second, value) ||
          value == 0 || value < -maxJogUs || value > maxJogUs) return false;
      targetUs[axis] = constrain(targetUs[axis] + value, minimumUs[axis], maximumUs[axis]);
    } else {
      return false;
    }
  }
  printState(command);
  return true;
}

void readSerial() {
  for (uint8_t count = 0; count < 24 && Serial.available(); ++count) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\r' || c == '\n') {
      line[length] = '\0';
      if (badLine || !handleCommand()) Serial.println(F("ERR COMMAND"));
      length = 0;
      badLine = false;
    } else if (!badLine) {
      if (length >= sizeof(line) - 1 || c < ' ' || c > '~') {
        badLine = true;
      } else {
        line[length++] = c;
      }
    }
  }
}

void advanceMotion() {
  const unsigned long now = millis();
  if (now - lastRamp < rampMs) return;
  lastRamp = now;
  for (uint8_t axis = 0; axis < axisCount; ++axis) {
    const int delta = targetUs[axis] - outputUs[axis];
    if (!delta) continue;
    outputUs[axis] += constrain(delta, -rampUs, rampUs);
    servos[axis].writeMicroseconds(outputUs[axis]);
  }
}

void setup() {
  for (uint8_t pin : pins) {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
  }
  Serial.begin(115200);
}

void loop() {
  checkTimeouts();
  readSerial();
  advanceMotion();
}
