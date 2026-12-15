#include <Arduino.h>
#include "config.h"
#include "lights.h"

static uint8_t strip = 0;
static uint8_t armLight = 0;

void lightsBegin() {
  // GPIO 22 is pulled up on the shield, so until we drive it the strip turns ON.
  // Drive both pins LOW straight away.
  pinMode(STRIP_PIN, OUTPUT); digitalWrite(STRIP_PIN, LOW);
  pinMode(LED_PIN, OUTPUT);   digitalWrite(LED_PIN, LOW);
  ledcAttach(STRIP_PIN, LIGHT_PWM_FREQ_HZ, 8);  // 8 bits = brightness 0..255
  ledcAttach(LED_PIN, LIGHT_PWM_FREQ_HZ, 8);
  lightsAllOff();
}

void stripSet(uint8_t level) {
  strip = level;
  ledcWrite(STRIP_PIN, level);
}

void armLightSet(uint8_t level) {
  armLight = level;
  ledcWrite(LED_PIN, level);
}

void lightsAllOff() {
  stripSet(0);
  armLightSet(0);
}

uint8_t stripLevel() { return strip; }
uint8_t armLightLevel() { return armLight; }
