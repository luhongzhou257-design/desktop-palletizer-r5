// R5 Uno R3 input check. Open Serial Monitor at 115200 baud.
constexpr unsigned long debounceMs = 30;
constexpr unsigned long reportIntervalMs = 1000;

struct SwitchInput {
  uint8_t pin;
  uint8_t rawLevel;
  uint8_t stableLevel;
  unsigned long lastChange;
};

SwitchInput startButton = {2, HIGH, HIGH, 0};
SwitchInput gripSwitch = {4, HIGH, HIGH, 0};
unsigned long lastReport = 0;

void initializeInput(SwitchInput &input, unsigned long now) {
  pinMode(input.pin, INPUT_PULLUP);
  input.rawLevel = digitalRead(input.pin);
  input.stableLevel = input.rawLevel;
  input.lastChange = now;
}

bool checkInput(SwitchInput &input, unsigned long now) {
  const uint8_t level = digitalRead(input.pin);
  if (level != input.rawLevel) {
    input.rawLevel = level;
    input.lastChange = now;
  }
  if (input.stableLevel != input.rawLevel && now - input.lastChange >= debounceMs) {
    input.stableLevel = input.rawLevel;
    return true;
  }
  return false;
}

void reportInputs() {
  Serial.print(F("D2 START: "));
  Serial.print(startButton.stableLevel == LOW
                   ? F("PRESSED (LOW)") : F("RELEASED (HIGH)"));
  Serial.print(F("   D4 GRIP: "));
  Serial.println(gripSwitch.stableLevel == LOW
                     ? F("PRESSED (LOW)") : F("RELEASED (HIGH)"));
}

void setup() {
  Serial.begin(115200);
  const unsigned long now = millis();
  initializeInput(startButton, now);
  initializeInput(gripSwitch, now);
  reportInputs();
  lastReport = now;
}

void loop() {
  const unsigned long now = millis();
  const bool startChanged = checkInput(startButton, now);
  const bool gripChanged = checkInput(gripSwitch, now);
  if (startChanged || gripChanged || now - lastReport >= reportIntervalMs) {
    reportInputs();
    lastReport = now;
  }
}

