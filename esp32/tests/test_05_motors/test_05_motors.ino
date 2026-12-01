// Test 5: spin each wheel FORWARD by itself, one at a time, so you can check its direction.
//
// !!! Batteries in, ALL FOUR WHEELS OFF THE GROUND (robot on a box). !!!
//
// Order: front-left, front-right, rear-left, rear-right, 1 s each at about 30 % speed.
// Watch each wheel: its top should roll toward the FRONT of the robot.
// A wheel that spins backward: set its entry in WHEEL_INVERT in
// esp32/robot_body/config.h to true. A wheel that doesn't move or the WRONG wheel
// moves: write down which, the motor plugs (M1-M4) may be swapped.
//
// Starts 5 s after reset. Type r + Enter in the serial monitor (115200) to run again.
// Uses the same packets as esp32/robot_body/motor_driver.cpp (ACEBOTT Car Shield V2).

const int MOTOR_UART_TX_PIN = 17;
const int MOTOR_UART_RX_PIN = 16;
const int SPEED = 30;            // 0..100 on the shield
const int SPIN_MS = 1000;

struct Wheel { const char* name; uint8_t motor; };
const Wheel WHEELS[] = {
  { "front-left  (M1)", 1 },
  { "front-right (M3)", 3 },
  { "rear-left   (M2)", 2 },
  { "rear-right  (M4)", 4 },
};

// Forward for every wheel: motors 1/2 use direction 1, motors 3/4 (mirrored) use 2.
void setMotor(uint8_t motor, int speed) {
  uint8_t dir = (motor == 1 || motor == 2) ? 1 : 2;
  uint8_t packet[5] = { motor, dir, (uint8_t)speed, '\r', '\n' };
  Serial2.write(packet, sizeof(packet));
}

void stopAll() {
  for (uint8_t m = 1; m <= 4; m++) setMotor(m, 0);
}

void runTest() {
  Serial.println("\n=== Test 5: one wheel at a time, forward ===");
  for (const Wheel& w : WHEELS) {
    Serial.printf("  spinning %s ... ", w.name);
    setMotor(w.motor, SPEED);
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
  stopAll();
  delay(1000);
  Serial.println("\nTest 5 starts in 5 s. Wheels OFF THE GROUND!");
  delay(4000);
  runTest();
}

void loop() {
  if (Serial.available() && Serial.read() == 'r') runTest();
}
