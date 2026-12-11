#include <Arduino.h>
#include <math.h>
#include "config.h"
#include "arm.h"

static const uint8_t PINS[ARM_JOINTS] = {
  ARM_BASE_PIN, ARM_SHOULDER_PIN, ARM_UPPER_PIN, ARM_WRIST_PIN, ARM_CLAW_PIN };

static float nowDeg[ARM_JOINTS];
static float startDeg[ARM_JOINTS];
static float targetDeg[ARM_JOINTS];
static bool attached = false;
static bool moving = false;
static bool justFinished = false;
static unsigned long moveStartMs = 0;
static unsigned long moveDurationMs = 0;
static unsigned long lastStepMs = 0;

static float clampJoint(int j, float deg) {
  return constrain(deg, (float)ARM_MIN_DEG[j], (float)ARM_MAX_DEG[j]);
}

// Angle -> servo pulse: 500..2500 microseconds for 0..180 degrees, at 50 Hz with
// 14-bit resolution (16384 counts per 20 ms), so steps are about 0.2 degrees.
static void writeJoint(int j, float deg) {
  float us = 500.0f + deg * (2000.0f / 180.0f);
  ledcWrite(PINS[j], (uint32_t)(us * 16384.0f / 20000.0f));
}

static void attachAll() {
  for (int j = 0; j < ARM_JOINTS; j++) {
    nowDeg[j] = ARM_REST[j];        // best guess of where it is: the rest pose
    ledcAttach(PINS[j], 50, 14);
    writeJoint(j, nowDeg[j]);
  }
  attached = true;
}

void armBegin() {
  // Limp at boot: no pulses until the first move.
  for (int j = 0; j < ARM_JOINTS; j++) {
    pinMode(PINS[j], OUTPUT);
    digitalWrite(PINS[j], LOW);
    nowDeg[j] = targetDeg[j] = ARM_REST[j];
  }
}

void armMoveTo(const float targets[ARM_JOINTS], unsigned long durationMs) {
  if (!attached) attachAll();
  float biggest = 0;
  for (int j = 0; j < ARM_JOINTS; j++) {
    startDeg[j] = nowDeg[j];
    targetDeg[j] = clampJoint(j, targets[j]);
    biggest = max(biggest, fabsf(targetDeg[j] - startDeg[j]));
  }
  // Never faster than the speed cap. Easing peaks at about 1.6x the average speed,
  // so the minimum time is stretched to keep the peak under the cap too.
  unsigned long minMs = (unsigned long)(biggest / ARM_MAX_DEG_PER_S * 1000.0f * 1.6f);
  moveDurationMs = max(max(durationMs, minMs), 1UL);
  moveStartMs = millis();
  moving = true;
}

void armMoveJoint(int joint, float target, unsigned long durationMs) {
  if (joint < 0 || joint >= ARM_JOINTS) return;
  float targets[ARM_JOINTS];
  for (int j = 0; j < ARM_JOINTS; j++) targets[j] = moving ? nowDeg[j] : targetDeg[j];
  targets[joint] = target;
  armMoveTo(targets, durationMs);
}

void armUpdate() {
  if (!moving) return;
  unsigned long now = millis();
  if (now - lastStepMs < 20) return;   // servos only take a new position every 20 ms
  lastStepMs = now;

  float t = (float)(now - moveStartMs) / (float)moveDurationMs;
  if (t > 1.0f) t = 1.0f;
  float eased = 0.5f - 0.5f * cosf((float)M_PI * t);   // slow -> fast -> slow
  for (int j = 0; j < ARM_JOINTS; j++) {
    nowDeg[j] = startDeg[j] + (targetDeg[j] - startDeg[j]) * eased;
    writeJoint(j, nowDeg[j]);
  }
  if (t >= 1.0f) {
    moving = false;
    justFinished = true;
  }
}

void armFreeze() {
  if (!moving) return;
  for (int j = 0; j < ARM_JOINTS; j++) targetDeg[j] = nowDeg[j];
  moving = false;
  justFinished = true;
}

void armLimp() {
  armFreeze();
  if (!attached) return;
  for (int j = 0; j < ARM_JOINTS; j++) {
    ledcDetach(PINS[j]);
    pinMode(PINS[j], OUTPUT);
    digitalWrite(PINS[j], LOW);
  }
  attached = false;
}

bool armMoving() { return moving; }

bool armJustFinished() {
  bool f = justFinished;
  justFinished = false;
  return f;
}

float armAngle(int joint) {
  return (joint >= 0 && joint < ARM_JOINTS) ? nowDeg[joint] : 0;
}
