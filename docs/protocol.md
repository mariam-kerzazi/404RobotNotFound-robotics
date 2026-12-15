# Pi ↔ ESP32 serial protocol (v1)

The Raspberry Pi 5 (brain) talks to the ESP32 (body) over **USB serial at 115200 baud**.

## Basics

- Plain ASCII text, **one message per line**, ending in `\n` (a `\r` before it is ignored).
- Words are separated by single spaces.
- A line is at most **64 characters**. Longer lines are thrown away and answered with `ERR line_too_long`.
- Numbers use a dot as the decimal point (`0.30`, not `0,30`).

## Pi → ESP32 (commands)

| Command | Meaning | Reply |
|---|---|---|
| `PING` | "Are you there?" | `PONG` |
| `MOVE vx vy wz` | Drive. Each value is a fraction of max speed, from `-1.00` to `1.00`. | `ACK MOVE` |
| `STOP` | Stop all wheels now. (Lights stay as they are.) | `ACK STOP` |
| `LIGHT level` | Light strip under the robot, `0`–`255` (`0` = off). Refused while locked, except `LIGHT 0`. | `ACK LIGHT` |
| `ARMLIGHT level` | The arm's "sanitize" light (LED module), `0`–`255`, separate from the strip. Refused while locked, except `ARMLIGHT 0`. | `ACK ARMLIGHT` |
| `ARM b s u w c [ms]` | Smoothly move all 5 joints (base, shoulder, upper arm, wrist, claw) to these angles (0–180). Optional `ms` = how long the move takes (0–20000); left out = as fast as the speed cap allows. Refused while locked. | `ACK ARM`, then `ARMDONE` when it's there |
| `SERVO joint angle [ms]` | Smoothly move one joint (`0` base … `4` claw); the others stay put. Refused while locked. | `ACK SERVO`, then `ARMDONE` |
| `ARMSTOP` | Freeze the arm where it is (it keeps holding). | `ACK ARMSTOP` (+ `ARMDONE` if it was moving) |
| `ARMLIMP` | Stop powering the servos; the arm goes limp and may sag. | `ACK ARMLIMP` |
| `PIRLOCK 0` / `PIRLOCK 1` | **Testing only.** `0` = the PIR no longer locks anything (it's still read and reported); `1` = normal. The ESP32 sets it back to `1` by itself after **10 minutes** and after every restart. Switching back on needs 30 s of quiet before anything may start. | `ACK PIRLOCK` |

### How the arm moves

- Every move eases in and out, and in an `ARM` move all joints start and finish together.
- No joint goes faster than `ARM_MAX_DEG_PER_S` (60°/s); a too-short `ms` is stretched.
- Each joint is kept inside its limits (`ARM_MIN_DEG` / `ARM_MAX_DEG` in `config.h`); angles outside are clamped.
- The shoulder may go below its normal 60, down to `ARM_SHOULDER_SIDE_MIN_DEG`, only while the base is turned
  to the side (`ARM_BASE_SIDE_DEG` or more). The ESP32 does such a move in two parts by itself: base first,
  then the shoulder; on the way out the shoulder comes up first. One `ARMDONE` at the end.
- The servos are limp from power-on until the first `ARM`/`SERVO`. A servo can't say where it is, so the
  first move starts from park (`ARM_START`): park the arm there before switching off and the
  start-up jump is tiny.

### MOVE directions (robot's point of view)

- `vx` > 0 → forward, < 0 → backward
- `vy` > 0 → strafe **left**, < 0 → strafe right
- `wz` > 0 → turn **counter-clockwise** (left), < 0 → clockwise (right)

Examples:

```
MOVE 0.30 0.00 0.00    forward at 30 %
MOVE 0.00 -0.30 0.00   strafe right at 30 %
MOVE 0.00 0.00 0.25    spin left on the spot
MOVE 0.00 0.00 0.00    hold still (same as STOP, but counts as a fresh MOVE)
```

## ESP32 → Pi (messages)

| Message | Meaning |
|---|---|
| `READY robot_body <version>` | Sent once after the ESP32 boots. |
| `PONG` | Reply to `PING`. |
| `ACK <command>` | The command was understood and done. |
| `ERR <code> [detail]` | Something was wrong. Codes: `bad_args`, `unknown_cmd`, `line_too_long`, `not_implemented`, `locked` (detail = `warmup` or `person`). |
| `DIST <cm>` | Ultrasonic distance in whole centimetres, sent about 10 times per second. `-1` means no echo (nothing in range, or a sensor problem). |
| `WDT` | The watchdog stopped the motors (see below). |
| `PIR <state>` | PIR motion sensor: `1` motion, `0` no motion, `-1` still warming up. Sent when it changes and once a second. |
| `LOCK 1 <reason>` / `LOCK 0` | The safety lock (see rule 4). Reason `warmup` or `person`. Sent when it changes and once a second. |
| `PIRLOCK 1` / `PIRLOCK 0 <s>` | Whether the PIR lock is on. While it's switched off for testing, `<s>` = seconds until it turns itself back on. Sent with `PIR`/`LOCK`. |
| `ARMDONE b s u w c` | An arm move ended (arrived, or frozen by `ARMSTOP` / the safety lock). The 5 joint angles where it is now. |

## Safety rules (the ESP32 enforces these by itself)

1. **Every MOVE lasts at most 300 ms.** If no new `MOVE` arrives within 300 ms, the ESP32 stops all
   motors and sends `WDT` once. So the Pi must repeat `MOVE` about 10 times per second for as long as it
   wants to keep driving.
   - `PING` does **not** keep the wheels turning. That's on purpose: if the Pi's decision code freezes
     but some other part still sends pings, the robot still stops.
2. **A bad MOVE means stop.** If a `MOVE` line is malformed or out of range, the ESP32 stops the
   motors *and* replies `ERR bad_args MOVE`.
3. **Boot = stopped.** The motors and lights are off at power-on and after every reset.
4. **Person nearby = everything off.** Both lights stand in for UV, which must never shine on a person.
   The PIR (HC-SR501 on GPIO 34) watches the robot's blind spot behind it.
   - When it sees motion, the ESP32 itself stops the wheels, turns **both** lights off, **freezes the
     arm** where it is, and sends `PIR 1` and `LOCK 1 person`. It doesn't wait for the Pi.
   - While locked, `MOVE`, `ARM`, `SERVO`, and `LIGHT` / `ARMLIGHT` above 0 are refused with
     `ERR locked <reason>`.
   - It unlocks after **30 s with no motion** (`LOCK 0`). Unlocking turns nothing back on and moves
     nothing: the Pi must send its commands again.
   - After boot the PIR needs 60 s to warm up, so the ESP32 starts locked (`LOCK 1 warmup`) and can
     unlock about 90 s after power-on.
   - Known limitation: the PIR can also fire while the robot itself is driving. For now we accept the
     extra stops.

## Notes for the Pi side

- Opening the serial port **may reset the ESP32** (the DTR line can do this; on our robot it usually
  doesn't). Wait for `READY` before sending commands. If `READY` never arrives, send `PING` and
  accept a `PONG` instead.
- If the ESP32 did restart (for example after the Pi lost power), the servos are limp and the first
  arm command snaps every joint to `ARM_START` (park) first: leave the arm folded in park, or hold it there, for that move.
- Treat the link as **dead** if nothing at all (not even `DIST`) has arrived for 500 ms.
