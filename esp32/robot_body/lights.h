// lights.h — the two lights, both stand-ins for UV:
//   strip      light strip under the robot, on the XY-MOS MOSFET (GPIO 22)
//   arm light  ACEBOTT LED module on the arm (GPIO 21): "sanitizes" the item
// They are controlled separately. Both go off when the safety lock trips.
#pragma once
#include <stdint.h>

void lightsBegin();                 // call first in setup(): both OFF
void stripSet(uint8_t level);       // 0 = off, 255 = full brightness
void armLightSet(uint8_t level);    // 0 = off, 255 = full brightness
void lightsAllOff();
uint8_t stripLevel();
uint8_t armLightLevel();
