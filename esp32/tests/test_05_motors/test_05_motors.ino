// Test 5: spin each wheel FORWARD by itself, one at a time, so you can check its direction.
//
// !!! Batteries in, ALL FOUR WHEELS OFF THE GROUND (robot on a box). !!!
//
// Order: front-left, front-right, rear-left, rear-right, 1 s each at 60 % speed.
// (At 30 % the TT motors only whine: they need roughly 40 %+ just to start turning.)
// Watch each wheel: its top should roll toward the FRONT of the robot.
// A wheel that spins backward: set its entry in WHEEL_INVERT in
// esp32/robot_body/config.h to true. A wheel that doesn't move or the WRONG wheel
// moves: write down which, the motor plugs (M1-M4) may be swapped.
//
// Starts 5 s after reset. Type r + Enter in the serial monitor (115200) to run again,
// or r 80 + Enter to run again at speed 80 (0..100).
// "w 4 80 3000" + Enter spins only motor M4 forward at speed 80 for 3 s.
// Uses the same packets as esp32/robot_body/motor_driver.cpp (ACEBOTT Car Shield V2).

const int MOTOR_UART_TX_PIN = 17;
const int MOTOR_UART_RX_PIN = 16;
int speed = 60;                  // 0..100 on the shield
const int SPIN_MS = 1000;
const bool AUTO_RUN = false;     // true = run all four wheels 5 s after reset

struct Wheel { const char* name; uint8_t motor; };
const Wheel WHEELS[] = {
  { "front-left  (M1)", 1 },
  { "front-right (M3)", 3 },
  { "rear-left   (M2)", 2 },
  { "rear-right  (M4)", 4 },
};

// The arm's servo pins (base, shoulder, upper arm, wrist, claw). This test doesn't move
// the arm, but left floating these wires pick up motor noise and the servos twitch.
const int ARM_PINS[] = {25, 26, 27, 33, 4};

// Forward for every wheel: motors 1/2 use direction 1, motors 3/4 (mirrored) use 2.
void setMotor(uint8_t motor, int value) {
  uint8_t dir = (motor == 1 || motor == 2) ? 1 : 2;
  uint8_t packet[5] = { motor, dir, (uint8_t)value, '\r', '\n' };
  Serial2.write(packet, sizeof(packet));
}

void stopAll() {
  for (uint8_t m = 1; m <= 4; m++) setMotor(m, 0);
}

void runTest() {
  Serial.printf("\n=== Test 5: one wheel at a time, forward, speed %d ===\n", speed);
  for (const Wheel& w : WHEELS) {
    Serial.printf("  spinning %s ... ", w.name);
    setMotor(w.motor, speed);
    delay(SPIN_MS);
    setMotor(w.motor, 0);
    Serial.println("stopped");
    delay(1500);
  }
  stopAll();
  Serial.println("Done. Did each named wheel spin, and roll forward? Type r + Enter to repeat.");
}

void setup() {
  Serial.begin(115200);
  Serial2.begin(9600, SERIAL_8N1, MOTOR_UART_RX_PIN, MOTOR_UART_TX_PIN);
  pinMode(21, OUTPUT); digitalWrite(21, LOW);   // lights off
  pinMode(22, OUTPUT); digitalWrite(22, LOW);
  for (int pin : ARM_PINS) { pinMode(pin, OUTPUT); digitalWrite(pin, LOW); }  // arm limp, no twitching
  stopAll();
  delay(1000);
  Serial.println(AUTO_RUN ? "\nTest 5 starts in 5 s. Wheels OFF THE GROUND!"
                          : "\nTest 5 ready: r = all wheels, w <motor> <speed> <ms> = one wheel.");
  delay(4000);
  if (AUTO_RUN) runTest();
}

void loop() {
  if (!Serial.available()) return;
  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  // "w 4 80 3000" = only motor M4, forward, speed 80, for 3000 ms.
  if (cmd.startsWith("w ")) {
    int motor = 0, value = 0, ms = 0;
    if (sscanf(cmd.c_str(), "w %d %d %d", &motor, &value, &ms) == 3 &&
        motor >= 1 && motor <= 4 && value >= 0 && value <= 100 && ms > 0 && ms <= 10000) {
      Serial.printf("  motor M%d forward, speed %d, %d ms ... ", motor, value, ms);
      setMotor(motor, value);
      delay(ms);
      setMotor(motor, 0);
      Serial.println("stopped");
    } else {
      Serial.println("use: w <motor 1-4> <speed 0-100> <ms up to 10000>");
    }
    Serial.println("Done.");
    return;
  }
  if (!cmd.startsWith("r")) return;
  if (cmd.length() > 1) speed = constrain(cmd.substring(1).toInt(), 0, 100);  // "r 80"
  runTest();
}
