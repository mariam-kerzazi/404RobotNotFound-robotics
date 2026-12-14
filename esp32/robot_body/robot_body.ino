// robot_body.ino — ESP32 firmware for the robot's body.
//
// Job: listen for commands from the Raspberry Pi over USB serial, drive the
// mecanum wheels, run the lights, and report the ultrasonic distance and the
// PIR motion sensor. The protocol is in docs/protocol.md.
//
// SAFETY:
// - Every MOVE only lasts WATCHDOG_MS (300 ms). If the Pi goes quiet,
//   crashes, or the cable falls out, the wheels stop on their own.
// - Both lights stand in for UV. If the PIR sees motion, the ESP32 itself stops
//   the wheels, turns both lights off and freezes the arm, and refuses
//   MOVE/LIGHT/ARMLIGHT/ARM/SERVO until there has been no motion for 30 s.
//   It also starts locked while the PIR warms up.
// - The arm always moves smoothly and below a speed cap (arm.cpp).
#include <Arduino.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include "config.h"
#include "motors.h"
#include "ultrasonic.h"
#include "lights.h"
#include "safety_lock.h"
#include "arm.h"

// --- incoming line buffer ---
static char lineBuf[MAX_LINE_LEN + 1];
static size_t lineLen = 0;
static bool lineTooLong = false;

// --- watchdog state ---
static unsigned long lastMoveMs = 0;
static bool motorsRunning = false;

// --- distance reporting ---
static unsigned long lastDistMs = 0;

// --- PIR / lock reporting ---
static unsigned long lastStateMs = 0;
static int lastPirSent = -2;   // -2 = nothing sent yet
static int lastLockSent = -1;
static bool lastBypassSent = false;

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

// Stop the wheels and forget the current MOVE.
static void safeStop() {
  motorsStop();
  motorsRunning = false;
}

// Read one number from a word like "0.30". Returns false if the word is not
// a valid number in -1.0..1.0. We are strict on purpose: if anything looks
// wrong, the robot stops.
static bool parseUnit(const char* word, float* out) {
  if (word == NULL) return false;
  char* end = NULL;
  float v = strtof(word, &end);
  if (end == word || *end != '\0') return false;  // not a number, or junk after it
  if (!isfinite(v)) return false;
  if (v < -1.0f || v > 1.0f) return false;
  *out = v;
  return true;
}

// ---------------------------------------------------------------------------
// Command handlers
// ---------------------------------------------------------------------------

// Read a whole number 0..255 from a word like "120". Strict, like parseUnit().
static bool parseLevel(const char* word, int* out) {
  if (word == NULL) return false;
  char* end = NULL;
  long v = strtol(word, &end, 10);
  if (end == word || *end != '\0') return false;
  if (v < 0 || v > 255) return false;
  *out = (int)v;
  return true;
}

// Answer a refused command with the reason for the lock.
static void replyLocked() {
  Serial.print("ERR locked ");
  Serial.println(safetyReasonName());
}

static void handleMove() {
  // strtok continues splitting the line handleLine() started on.
  float vx, vy, wz;
  bool ok = parseUnit(strtok(NULL, " "), &vx) &&
            parseUnit(strtok(NULL, " "), &vy) &&
            parseUnit(strtok(NULL, " "), &wz) &&
            strtok(NULL, " ") == NULL;  // no extra words allowed
  if (!ok) {
    safeStop();  // a confusing MOVE means STOP
    Serial.println("ERR bad_args MOVE");
    return;
  }
  if (safetyLocked()) {
    safeStop();
    replyLocked();
    return;
  }
  motorsDrive(vx, vy, wz);
  motorsRunning = true;
  lastMoveMs = millis();
  Serial.println("ACK MOVE");
}

// Read an angle 0..180 (decimals allowed).
static bool parseAngle(const char* word, float* out) {
  if (word == NULL) return false;
  char* end = NULL;
  float v = strtof(word, &end);
  if (end == word || *end != '\0' || !isfinite(v) || v < 0 || v > 180) return false;
  *out = v;
  return true;
}

// Optional move time in ms (0..20000). Missing word = 0 = "as fast as the speed cap allows".
static bool parseOptionalMs(const char* word, unsigned long* out) {
  *out = 0;
  if (word == NULL) return true;
  char* end = NULL;
  long v = strtol(word, &end, 10);
  if (end == word || *end != '\0' || v < 0 || v > 20000) return false;
  *out = (unsigned long)v;
  return true;
}

// LIGHT <level> = strip, ARMLIGHT <level> = arm light. "... 0" is always allowed.
static void handleLightCommand(const char* name, void (*set)(uint8_t)) {
  int level;
  bool ok = parseLevel(strtok(NULL, " "), &level) && strtok(NULL, " ") == NULL;
  if (!ok) {
    set(0);  // a confusing light command means that light off
    Serial.print("ERR bad_args ");
    Serial.println(name);
    return;
  }
  if (level > 0 && safetyLocked()) {
    set(0);
    replyLocked();
    return;
  }
  set((uint8_t)level);
  Serial.print("ACK ");
  Serial.println(name);
}

// ARM <base> <shoulder> <upper> <wrist> <claw> [ms]
static void handleArm() {
  float a[ARM_JOINTS];
  bool ok = true;
  for (int j = 0; j < ARM_JOINTS && ok; j++) ok = parseAngle(strtok(NULL, " "), &a[j]);
  unsigned long ms = 0;
  ok = ok && parseOptionalMs(strtok(NULL, " "), &ms) && strtok(NULL, " ") == NULL;
  if (!ok) {
    armFreeze();  // a confusing arm command means: hold still
    Serial.println("ERR bad_args ARM");
    return;
  }
  if (safetyLocked()) {
    armFreeze();
    replyLocked();
    return;
  }
  armMoveTo(a, ms);
  Serial.println("ACK ARM");
}

// SERVO <joint 0-4> <angle> [ms]
static void handleServo() {
  const char* jw = strtok(NULL, " ");
  char* end = NULL;
  long joint = jw ? strtol(jw, &end, 10) : -1;
  bool ok = jw && end != jw && *end == '\0' && joint >= 0 && joint < ARM_JOINTS;
  float angle = 0;
  unsigned long ms = 0;
  ok = ok && parseAngle(strtok(NULL, " "), &angle) &&
       parseOptionalMs(strtok(NULL, " "), &ms) && strtok(NULL, " ") == NULL;
  if (!ok) {
    armFreeze();
    Serial.println("ERR bad_args SERVO");
    return;
  }
  if (safetyLocked()) {
    armFreeze();
    replyLocked();
    return;
  }
  armMoveJoint((int)joint, angle, ms);
  Serial.println("ACK SERVO");
}

static void handleLine(char* line) {
  char* cmd = strtok(line, " ");
  if (cmd == NULL) return;  // empty line: ignore

  if (strcmp(cmd, "PING") == 0) {
    Serial.println("PONG");
  } else if (strcmp(cmd, "STOP") == 0) {
    safeStop();
    Serial.println("ACK STOP");
  } else if (strcmp(cmd, "MOVE") == 0) {
    handleMove();
  } else if (strcmp(cmd, "LIGHT") == 0) {
    handleLightCommand("LIGHT", stripSet);
  } else if (strcmp(cmd, "ARMLIGHT") == 0) {
    handleLightCommand("ARMLIGHT", armLightSet);
  } else if (strcmp(cmd, "ARM") == 0) {
    handleArm();
  } else if (strcmp(cmd, "SERVO") == 0) {
    handleServo();
  } else if (strcmp(cmd, "ARMSTOP") == 0) {
    armFreeze();
    Serial.println("ACK ARMSTOP");
  } else if (strcmp(cmd, "ARMLIMP") == 0) {
    armLimp();
    Serial.println("ACK ARMLIMP");
  } else if (strcmp(cmd, "PIRLOCK") == 0) {
    // FOR TESTING: "PIRLOCK 0" = PIR doesn't lock (back on by itself after 10 min), "PIRLOCK 1" = normal.
    const char* w = strtok(NULL, " ");
    if (w != NULL && strtok(NULL, " ") == NULL && (strcmp(w, "0") == 0 || strcmp(w, "1") == 0)) {
      safetySetBypass(w[0] == '0');
      Serial.println("ACK PIRLOCK");
    } else {
      Serial.println("ERR bad_args PIRLOCK");
    }
  } else {
    Serial.print("ERR unknown_cmd ");
    Serial.println(cmd);
  }
}

// ---------------------------------------------------------------------------
// The three jobs the loop does over and over
// ---------------------------------------------------------------------------

// 1. Collect characters into lines and handle each full line.
static void readSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;

    if (c == '\n') {
      if (lineTooLong) {
        Serial.println("ERR line_too_long");
      } else {
        lineBuf[lineLen] = '\0';
        handleLine(lineBuf);
      }
      lineLen = 0;
      lineTooLong = false;
    } else if (lineLen < MAX_LINE_LEN) {
      lineBuf[lineLen++] = c;
    } else {
      lineTooLong = true;  // keep reading until '\n', then reject the line
    }
  }
}

// 2. Stop the wheels if the Pi has not sent a MOVE recently.
static void checkWatchdog() {
  if (motorsRunning && (millis() - lastMoveMs > WATCHDOG_MS)) {
    safeStop();
    Serial.println("WDT");
  }
}

// 3. Send the ultrasonic distance every DIST_PERIOD_MS.
static void reportDistance() {
  if (millis() - lastDistMs < DIST_PERIOD_MS) return;
  lastDistMs = millis();
  Serial.print("DIST ");
  Serial.println(ultrasonicReadCm());
}

// 4. Watch the PIR. Motion = wheels stopped, lights off, arm frozen, right now.
// Any new lock does the same, also when the PIR lock is switched back on: the light
// bar stayed on then (2026-12-14).
static void checkSafety() {
  static bool wasLocked = true;      // locked from power-on (PIR warm-up), everything is off
  bool motion = safetyUpdate();
  bool locked = safetyLocked();
  bool justLocked = locked && !wasLocked;
  wasLocked = locked;
  if (motion || justLocked) {
    safeStop();
    lightsAllOff();
    armFreeze();
  }
}

// 5. Send "PIR <state>" and "LOCK ..." when they change, and every STATE_PERIOD_MS anyway.
static void reportState() {
  int pir = pirState();
  int lock = (int)safetyReason();
  bool bypass = safetyBypassed();
  bool changed = (pir != lastPirSent) || (lock != lastLockSent) || (bypass != lastBypassSent);
  if (!changed && millis() - lastStateMs < STATE_PERIOD_MS) return;
  lastStateMs = millis();
  lastPirSent = pir;
  lastLockSent = lock;
  lastBypassSent = bypass;

  Serial.print("PIR ");
  Serial.println(pir);
  if (safetyLocked()) {
    Serial.print("LOCK 1 ");
    Serial.println(safetyReasonName());
  } else {
    Serial.println("LOCK 0");
  }
  if (bypass) {
    Serial.print("PIRLOCK 0 ");                       // testing switch is on: say so every second
    Serial.println(safetyBypassLeftMs() / 1000);       // seconds until it turns itself back on
  } else {
    Serial.println("PIRLOCK 1");
  }
}

// 6. Step the arm's smooth motion; say "ARMDONE <angles>" when a move ends.
static void updateArm() {
  armUpdate();
  if (armJustFinished()) {
    Serial.print("ARMDONE");
    for (int j = 0; j < ARM_JOINTS; j++) {
      Serial.print(' ');
      Serial.print((int)lroundf(armAngle(j)));
    }
    Serial.println();
  }
}

// ---------------------------------------------------------------------------

void setup() {
  lightsBegin();  // first thing: lights off (GPIO 22 floats ON otherwise)
  motorsBegin();  // and the wheels stopped
  armBegin();     // and the arm limp until the first ARM/SERVO command
  ultrasonicBegin();
  safetyBegin();  // starts LOCKED while the PIR warms up
  Serial.begin(SERIAL_BAUD);
  Serial.println("READY robot_body " FIRMWARE_VERSION);
}

void loop() {
  readSerial();
  checkSafety();
  checkWatchdog();
  reportDistance();
  reportState();
  updateArm();
}
