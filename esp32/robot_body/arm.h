// arm.h — the 5-servo arm, moved smoothly.
//
// Joints (index: name, pin from config.h):
//   0 base, 1 shoulder, 2 upper arm, 3 wrist, 4 claw
//
// Smooth motion:
// - Every move eases in and out (starts slow, speeds up, slows down before stopping).
// - In a pose move all joints start and finish together.
// - Speed is capped at ARM_MAX_DEG_PER_S, so even "go now" moves are gentle.
// - The shoulder may only lean back past its normal limit while the base is turned to the side
//   (see ARM_BASE_SIDE_DEG). A move that needs both is done in two parts, in the safe order,
//   with one ARMDONE at the end.
// - Servos stay limp (no pulses) until the first move. Their first pulse snaps
//   them to ARM_REST, because a servo can't tell us where it is. So park the arm
//   in the rest pose before switching off, and the start-up snap is tiny.
#pragma once
#include <stdint.h>

const int ARM_JOINTS = 5;

void armBegin();
// Start a smooth move of all joints. durationMs = 0 means "as fast as allowed".
// Angles outside a joint's limits are clamped.
void armMoveTo(const float targets[ARM_JOINTS], unsigned long durationMs);
// Move one joint; the others stay where they are.
void armMoveJoint(int joint, float target, unsigned long durationMs);
void armUpdate();           // call every loop: steps the motion; returns quickly
void armFreeze();           // stop moving, hold the current position
void armLimp();             // stop sending pulses: servos go limp (arm may sag)
bool armMoving();
bool armJustFinished();     // true once after each move ends (finished or frozen)
float armAngle(int joint);  // where we last told the joint to be
