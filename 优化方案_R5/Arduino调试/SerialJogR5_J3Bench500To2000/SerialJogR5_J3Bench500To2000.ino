#include <Servo.h>
#include <string.h>
#include <util/atomic.h>

// With the arm disconnected, measure each axis before widening these limits.
// Only enable multiple axes after the Uno's USB supply has passed the load check.
constexpr bool allowMultipleAxes = false;
constexpr uint8_t axisCount = 3;
constexpr uint8_t pins[axisCount] = {9, 10, 11};
// Unloaded tests only. Replacement J3 with linkage disconnected. Do not use these limits on the assembly.
constexpr int j3MinimumUs = 500;
constexpr int minimumUs[axisCount] = {1400, 1400, j3MinimumUs};
constexpr int maximumUs[axisCount] = {1600, 1600, 2000};
constexpr uint8_t stepUs = 6;
constexpr unsigned long stepIntervalMs = 20;
// Unloaded bench tests only. Signal off does not disconnect servo power.
constexpr unsigned long maxOutputMs = 1000;
unsigned long armedAtMs = 0;

Servo servos[axisCount];
int currentUs[axisCount] = {};
int8_t movingAxis = -1;
int targetUs = 0;
unsigned long lastStepMs = 0;
bool paused = false;

void releaseOutputs() {
  movingAxis = -1;
  for (uint8_t i = 0; i < axisCount; ++i) {
    if (servos[i].attached()) servos[i].detach();
    // Detach can occur while the pulse is high.
    digitalWrite(pins[i], LOW);
    currentUs[i] = 0;
  }
}

void checkTimeout() {
  if (millis() - armedAtMs < maxOutputMs) return;
  for (uint8_t i = 0; i < axisCount; ++i) {
    if (servos[i].attached()) {
      releaseOutputs();
      Serial.println(F("TIMEOUT. PWM off. All axes unarmed."));
      return;
    }
  }
}

char line[36];
uint8_t length = 0;
bool invalidLine = false;

void printAxis(uint8_t axis) {
  Serial.print('J');
  Serial.print(axis + 1);
}

void printHelp() {
  Serial.println(F("ARM J1 1500 | J1 1520 | STATUS | STOP | RESUME | HELP"));
  Serial.println(F("Use J1, J2 or J3. Numbers are pulse widths in us."));
  Serial.print(F("Unloaded only. PWM off after ARM (ms): "));
  Serial.println(maxOutputMs);
}

void printStatus() {
  Serial.print(F("MODE "));
  Serial.print(allowMultipleAxes ? F("MULTI") : F("ONE"));
  Serial.print(paused ? F(" PAUSED") : F(" READY"));
  if (movingAxis >= 0) {
    Serial.print(F(" MOVING "));
    printAxis(movingAxis);
    Serial.print(F(" -> "));
    Serial.print(targetUs);
  }
  Serial.println();
  for (uint8_t i = 0; i < axisCount; ++i) {
    printAxis(i);
    Serial.print(' ');
    if (servos[i].attached()) {
      Serial.print(currentUs[i]);
      Serial.print(F(" us"));
    } else {
      Serial.print(F("unarmed"));
    }
    Serial.print(F("  range "));
    Serial.print(minimumUs[i]);
    Serial.print('-');
    Serial.println(maximumUs[i]);
  }
}

int8_t readAxis(const char *token) {
  if (token == nullptr || token[0] != 'J' ||
      token[1] < '1' || token[1] > '3' || token[2] != '\0') {
    return -1;
  }
  return token[1] - '1';
}

bool readPulse(const char *token, int &pulse) {
  if (token == nullptr || *token == '\0') {
    return false;
  }
  pulse = 0;
  for (; *token != '\0'; ++token) {
    if (*token < '0' || *token > '9' || pulse > 240) {
      return false;
    }
    pulse = pulse * 10 + (*token - '0');
  }
  return pulse >= j3MinimumUs && pulse <= MAX_PULSE_WIDTH;
}

bool anotherAxisIsArmed(uint8_t axis) {
  for (uint8_t i = 0; i < axisCount; ++i) {
    if (i != axis && servos[i].attached()) {
      return true;
    }
  }
  return false;
}

void processAxisCommand(bool arm, int8_t axis, const char *value) {
  int pulse;
  if (axis < 0 || !readPulse(value, pulse)) {
    Serial.println(F("ERR command. Type HELP"));
    return;
  }
  if (paused) {
    Serial.println(F("ERR paused. RESUME enables the next command"));
    return;
  }
  if (movingAxis >= 0) {
    Serial.println(F("ERR busy. Wait for DONE or send STOP"));
    return;
  }
  if (pulse < minimumUs[axis] || pulse > maximumUs[axis]) {
    Serial.println(F("ERR pulse outside configured range. Type STATUS"));
    return;
  }

  if (arm) {
    if (servos[axis].attached()) {
      Serial.println(F("ERR already armed. Use Jn followed by a pulse"));
      return;
    }
    if (!allowMultipleAxes && anotherAxisIsArmed(axis)) {
      Serial.println(F("ERR single-axis test mode"));
      return;
    }
    const int servoMinimumUs = min(minimumUs[axis], MIN_PULSE_WIDTH);
    armedAtMs = millis();
    // Load the requested width before the AVR timer can emit the first pulse.
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
      servos[axis].attach(pins[axis], servoMinimumUs, MAX_PULSE_WIDTH);
      servos[axis].writeMicroseconds(pulse);
    }
    currentUs[axis] = pulse;
    Serial.print(F("ARMED "));
    printAxis(axis);
    Serial.print(' ');
    Serial.println(pulse);
    return;
  }

  if (!servos[axis].attached()) {
    Serial.println(F("ERR arm this axis first"));
    return;
  }

  targetUs = pulse;
  movingAxis = axis;
  lastStepMs = millis();
  Serial.print(F("MOVE "));
  printAxis(axis);
  Serial.print(' ');
  Serial.println(targetUs);
}

void processLine() {
  char *command = strtok(line, " \t");
  if (command == nullptr) {
    return;
  }
  char *arg1 = strtok(nullptr, " \t");
  if (arg1 == nullptr) {
    if (strcmp(command, "HELP") == 0) {
      printHelp();
    } else if (strcmp(command, "STATUS") == 0) {
      printStatus();
    } else if (strcmp(command, "STOP") == 0) {
      releaseOutputs();
      paused = true;
      Serial.println(F("PAUSED. PWM off. All axes unarmed."));
    } else if (strcmp(command, "RESUME") == 0) {
      paused = false;
      Serial.println(F("READY. Send a new command"));
    } else {
      Serial.println(F("ERR command. Type HELP"));
    }
    return;
  }
  if (strcmp(command, "ARM") == 0) {
    const char *pulse = strtok(nullptr, " \t");
    if (strtok(nullptr, " \t") == nullptr) {
      processAxisCommand(true, readAxis(arg1), pulse);
      return;
    }
  } else if (strtok(nullptr, " \t") == nullptr) {
    processAxisCommand(false, readAxis(command), arg1);
    return;
  }
  Serial.println(F("ERR command. Type HELP"));
}

void readSerial() {
  while (Serial.available()) {
    checkTimeout();
    char c = static_cast<char>(Serial.read());
    if (c == '\n' || c == '\r') {
      if (invalidLine) {
        Serial.println(F("ERR invalid or long line"));
      } else if (length != 0) {
        line[length] = '\0';
        processLine();
      }
      length = 0;
      invalidLine = false;
    } else if (!invalidLine) {
      if (length >= sizeof(line) - 1 || (c != '\t' && (c < ' ' || c > '~'))) {
        invalidLine = true;
      } else {
        line[length++] = (c >= 'a' && c <= 'z') ? c - 'a' + 'A' : c;
      }
    }
  }
}

void advanceMotion() {
  const unsigned long now = millis();
  if (movingAxis < 0 || now - lastStepMs < stepIntervalMs) {
    return;
  }
  const uint8_t axis = movingAxis;
  lastStepMs = now;
  const int difference = targetUs - currentUs[axis];
  const int increment = constrain(difference, -static_cast<int>(stepUs), static_cast<int>(stepUs));
  currentUs[axis] += increment;
  servos[axis].writeMicroseconds(currentUs[axis]);
  if (currentUs[axis] == targetUs) {
    movingAxis = -1;
    Serial.print(F("DONE "));
    printAxis(axis);
    Serial.print(' ');
    Serial.println(currentUs[axis]);
  }
}

void setup() {
  for (const uint8_t pin : pins) {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
  }
  Serial.begin(115200);
  Serial.println(F("R5 serial jog. All axes unarmed."));
  printHelp();
}

void loop() {
  readSerial();
  checkTimeout();
  advanceMotion();
}


