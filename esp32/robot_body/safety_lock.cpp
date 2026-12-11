#include <Arduino.h>
#include "config.h"
#include "safety_lock.h"

static LockReason reason = LOCK_WARMUP;
static bool warmedUp = false;
static int pir = -1;
static unsigned long bootMs = 0;
static unsigned long lastMotionMs = 0;

// Testing switch: PIR lock off. Always ON again after PIR_BYPASS_MAX_MS and after every reset.
static bool bypassed = false;
static unsigned long bypassStartMs = 0;

void safetyBegin() {
  pinMode(PIR_PIN, INPUT);   // GPIO 34 is input-only, no pull resistors; the PIR drives it
  bootMs = millis();
  lastMotionMs = bootMs;
  reason = LOCK_WARMUP;
  warmedUp = false;
  pir = -1;
  bypassed = false;
}

void safetySetBypass(bool off) {
  if (off) {
    bypassed = true;
    bypassStartMs = millis();
  } else if (bypassed) {
    bypassed = false;
    // Back on: the PIR gets a fresh 30 s of quiet before anything may start again.
    lastMotionMs = millis();
    if (warmedUp && reason == LOCK_NONE) reason = LOCK_PERSON;
  }
}

bool safetyBypassed() { return bypassed; }

unsigned long safetyBypassLeftMs() {
  if (!bypassed) return 0;
  unsigned long used = millis() - bypassStartMs;
  return used >= PIR_BYPASS_MAX_MS ? 0 : PIR_BYPASS_MAX_MS - used;
}

bool safetyUpdate() {
  unsigned long now = millis();

  if (bypassed && now - bypassStartMs >= PIR_BYPASS_MAX_MS) {
    safetySetBypass(false);   // the testing switch never stays off for long
  }

  if (!warmedUp) {
    if (now - bootMs >= PIR_WARMUP_MS) {
      warmedUp = true;
      lastMotionMs = now;   // the 30 s quiet time starts when warm-up ends
    }
  } else {
    pir = (digitalRead(PIR_PIN) == HIGH) ? 1 : 0;
  }

  if (bypassed) return false;          // still read and reported, but it locks nothing
  if (!warmedUp) return false;         // still warming up: stay locked

  if (pir == 1) {
    lastMotionMs = now;
    bool justLocked = (reason != LOCK_PERSON);
    reason = LOCK_PERSON;
    return justLocked;     // true once per detection: caller stops everything
  }

  if (reason != LOCK_NONE && now - lastMotionMs >= PIR_CLEAR_MS) {
    reason = LOCK_NONE;    // 30 s with no motion: allowed to start again
  }
  return false;
}

bool safetyLocked() { return !bypassed && reason != LOCK_NONE; }
LockReason safetyReason() { return bypassed ? LOCK_NONE : reason; }

const char* safetyReasonName() {
  switch (safetyReason()) {
    case LOCK_WARMUP: return "warmup";
    case LOCK_PERSON: return "person";
    default:          return "none";
  }
}

int pirState() { return pir; }
