// Test 6: which arm joint is on which pin?
//
// !!! Batteries ON (servos browns out USB power). Hands and objects away from the arm. !!!
//
// Nothing moves until you type "go" + Enter (serial monitor, 115200).
// Then, one servo at a time (GPIO 25, 26, 27, 33, 4):
//   1. move to the middle (90 degrees)
//   2. slow small wiggle: 90 -> 75 -> 105 -> 90
//   3. go limp (no more pulses) for 2 s, then the next servo
// Write down which joint moved for each pin. "stop" + Enter makes all servos limp.
// "servo 25" + Enter tests only that one servo (same middle + wiggle + limp).
//
// Servo pulses: 50 Hz, 500..2500 microseconds = 0..180 degrees (standard hobby servo).
// The ESP32 core's LEDC PWM does this; no extra library needed.

const int SERVO_PINS[] = {25, 26, 27, 33, 4};
const int SERVO_COUNT = 5;
const int MIDDLE = 90;
const int WIGGLE = 15;          // degrees each way
const int STEP_MS = 25;         // slow: 1 degree every 25 ms

bool stopRequested = false;

uint32_t angleToDuty(int angle) {
  // 14-bit duty at 50 Hz: one period = 20000 us = 16384 counts.
  int us = map(constrain(angle, 0, 180), 0, 180, 500, 2500);
  return (uint32_t)us * 16384UL / 20000UL;
}

void checkStop() {
  while (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd == "stop") stopRequested = true;
  }
}

void limp(int pin) {
  ledcDetach(pin);          // no pulses = servo stops holding
  pinMode(pin, OUTPUT);
  digitalWrite(pin, LOW);
}

// Move slowly from `from` to `to`. Returns false if "stop" was typed.
bool sweep(int pin, int from, int to) {
  int step = (to > from) ? 1 : -1;
  for (int a = from; a != to + step; a += step) {
    ledcWrite(pin, angleToDuty(a));
    delay(STEP_MS);
    checkStop();
    if (stopRequested) return false;
  }
  return true;
}

void testServo(int pin) {
  Serial.printf("  GPIO %d: to middle (90)... ", pin);
  ledcAttach(pin, 50, 14);
  ledcWrite(pin, angleToDuty(MIDDLE));   // first pulse: the servo jumps to 90 from wherever it was
  delay(1200);
  Serial.print("wiggle... ");
  bool ok = sweep(pin, MIDDLE, MIDDLE - WIGGLE) &&
            sweep(pin, MIDDLE - WIGGLE, MIDDLE + WIGGLE) &&
            sweep(pin, MIDDLE + WIGGLE, MIDDLE);
  delay(300);
  limp(pin);
  Serial.println(ok ? "limp" : "STOPPED, limp");
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(20);
  for (int i = 0; i < SERVO_COUNT; i++) limp(SERVO_PINS[i]);
  pinMode(21, OUTPUT); digitalWrite(21, LOW);   // lights off
  pinMode(22, OUTPUT); digitalWrite(22, LOW);
  delay(500);
  Serial.println("\nTest 6 (arm). Batteries ON, arm clear. Type go + Enter to start.");
}

void loop() {
  if (!Serial.available()) return;
  String cmd = Serial.readStringUntil('\n');
  cmd.trim();

  // "servo 25" = test only that one servo.
  if (cmd.startsWith("servo ")) {
    int pin = cmd.substring(6).toInt();
    bool known = false;
    for (int i = 0; i < SERVO_COUNT; i++) known = known || (SERVO_PINS[i] == pin);
    if (!known) {
      Serial.println("unknown servo pin; use 25, 26, 27, 33 or 4");
      return;
    }
    stopRequested = false;
    testServo(pin);
    Serial.println("Done.");
    return;
  }

  if (cmd != "go") {
    if (cmd == "stop") Serial.println("all servos limp");
    return;
  }
  stopRequested = false;
  Serial.println("=== Test 6: one servo at a time ===");
  for (int i = 0; i < SERVO_COUNT && !stopRequested; i++) {
    testServo(SERVO_PINS[i]);
    if (!stopRequested) delay(2000);
  }
  for (int i = 0; i < SERVO_COUNT; i++) limp(SERVO_PINS[i]);
  Serial.println(stopRequested ? "Stopped. All servos limp." : "Done. All servos limp. Type go to repeat.");
}
