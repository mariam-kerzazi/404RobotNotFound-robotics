// config.h — settings for the robot body (ESP32 on the ACEBOTT car shield).
//
// Everything you might need to change lives here, except the motor driver
// pins, which live in motor_driver.cpp because they depend on how the
// shield drives the motors.
#pragma once

// ---------------------------------------------------------------------------
// Serial link to the Raspberry Pi (see docs/protocol.md)
// ---------------------------------------------------------------------------
#define FIRMWARE_VERSION "0.6.2"
#define SERIAL_BAUD      115200
#define MAX_LINE_LEN     64      // longest command line we accept

// If no MOVE arrives for this long, stop all motors. Safety: keep it short.
#define WATCHDOG_MS      300

// How often we send "DIST <cm>" to the Pi.
#define DIST_PERIOD_MS   100

// How often we repeat "PIR <state>" and "LOCK ..." so the Pi always knows them,
// even if it connected after the last change.
#define STATE_PERIOD_MS  1000

// ---------------------------------------------------------------------------
// Motors
// ---------------------------------------------------------------------------
// Highest PWM value we ever send to a motor (0..255). MOVE 1.0 maps to this.
// Start low; raise it once everything is tested.
#define MAX_PWM          200

// Lowest speed (0..100, the shield's scale) the motors get when they should move at all.
// Checked on the stand 2026-12-02: 30 only whines, 60 turns all four wheels.
// On the floor they need more push than in the air.
#define MOTOR_MIN_SPEED  45

// Wheel numbering used everywhere in this firmware.
enum Wheel { WHEEL_FL = 0, WHEEL_FR = 1, WHEEL_RL = 2, WHEEL_RR = 3, WHEEL_COUNT = 4 };

// If a wheel spins backward when it should go forward, set its entry to true.
// Order: front-left, front-right, rear-left, rear-right.
static const bool WHEEL_INVERT[WHEEL_COUNT] = { false, false, false, false };

// ---------------------------------------------------------------------------
// Pins — ACEBOTT ESP32 Car Shield V2 (QD001 V2 kit)
//
// Source: ACEBOTT's ACB_SmartCar_V2 Arduino library (TX_PIN 17 / RX_PIN 16),
// ultrasonic from ACEBOTT QD001 sample firmware (Ultrasonic.Init(13,14)) and
// the "Ultrasonic 5V 13 14 GND" label printed on the shield.
// Cross-checked against two independent QD001 projects.
// ---------------------------------------------------------------------------

// The V2 shield has its own motor-controller chip. The ESP32 talks to it over
// a second serial port (Serial2) at 9600 baud. See motor_driver.cpp.
#define MOTOR_UART_TX_PIN    17
#define MOTOR_UART_RX_PIN    16
#define MOTOR_UART_BAUD      9600

#define ULTRASONIC_TRIG_PIN  13
#define ULTRASONIC_ECHO_PIN  14

// ---------------------------------------------------------------------------
// PIR motion sensor and lights (team's wiring, 2026-11-26)
//
// GPIO 21/22 are the shield's I2C header. Test 1 (esp32/tests/test_01_i2c_scan)
// found no I2C devices and ACEBOTT's library doesn't use I2C, so we use them as
// plain outputs.
// ---------------------------------------------------------------------------
#define PIR_PIN              34      // HC-SR501 output (input-only pin)
#define STRIP_PIN            22      // XY-MOS MOSFET trigger -> light strip (UV stand-in)
#define LED_PIN              21      // ACEBOTT LED module on the arm: the "sanitize" light (ARMLIGHT)
#define LIGHT_PWM_FREQ_HZ    1000

// Robot arm servos (found with esp32/tests/test_06_arm, 2026-11-30).
#define ARM_BASE_PIN         25      // joint 0: turns the whole arm
#define ARM_SHOULDER_PIN     26      // joint 1: shoulder, the joint right above the base
#define ARM_UPPER_PIN        27      // joint 2: upper arm
#define ARM_WRIST_PIN        33      // joint 3: turns the claw (also opens it slightly)
#define ARM_CLAW_PIN         4       // joint 4: claw

// Order: base, shoulder, upper arm, wrist, claw.
// Start pose: where the arm is when it wakes up limp. A servo can't tell us, so the first move snaps
// every joint here at full speed. Every run ends in park, so it's park: keep it the same as 'park' in
// pi/arm_poses.yaml (it was all 90 until 2026-12-13, which threw a parked arm up and out).
static const float ARM_START[5]   = { 170, 70, 20, 90, 90 };
// Limits keep the servos off their hard end stops. Narrow them if a joint hits the robot.
// Shoulder: the new MG90S (2026-12-09) tips the arm BACK below 90 and FORWARD above 90.
// Below 60 the arm reaches the webcam and the ESP32's cables (user-tested, charged batteries).
static const int   ARM_MIN_DEG[5] = { 10, 60, 10, 10, 10 };
static const int   ARM_MAX_DEG[5] = { 170, 170, 170, 170, 170 };
// With the arm turned to the side (base at ARM_BASE_SIDE_DEG or more) there's room behind it, so
// the shoulder may lean back further, to ARM_SHOULDER_SIDE_MIN_DEG. arm.cpp keeps the order safe:
// base to the side FIRST, then the shoulder below 60; on the way out, shoulder up to 60 first.
// Tested on the robot 2026-12-12 at base 170: 50 is clear. Lower hasn't been tried.
#define ARM_BASE_SIDE_DEG          165
#define ARM_SHOULDER_SIDE_MIN_DEG  50
#define ARM_MAX_DEG_PER_S    60      // speed cap: no joint moves faster than this

#define PIR_WARMUP_MS        60000   // HC-SR501 needs about a minute after power-on
#define PIR_CLEAR_MS         30000   // no motion for this long = allowed to start again
#define PIR_BYPASS_MAX_MS    600000  // testing switch "PIRLOCK 0" turns itself off after 10 min
