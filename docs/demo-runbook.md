# Demo-day runbook

How to run a cleaning demo safely. For team members who did not build the robot.

The parts:

- **Pi 5** (the brain): camera, AI HAT, IMU. It runs the robot program `robotd` as a systemd
  user service called `robot`. It starts at boot. **About a minute after power-on it starts cleaning by
  itself** (`monitor.auto_start` in `pi/config.yaml`). STOP in the panel cancels that.
- **ESP32** (the body): wheels, arm, ultrasonic sensor, light bar (UV stand-in), arm LED, PIR lock.
- **Laptop panel**: shows the robot's state and video. It has **Start cleaning** and **STOP**.

The golden rule: if anything looks wrong, press **STOP**.

---

## 1. The day before

1. **Charge the battery pack fully.** A weak pack browns out the Pi. It has died mid-session
   three times. The panel warns below 4.90 V ("Power LOW") and stops everything below 4.75 V
   ("CRITICAL").
2. **Update the code on the Pi.** Connect to the Pi (laptop hotspot on, see section 2), then:

   ```bash
   ssh pi@robot1.local
   cd ~/404RobotNotFound-robotics && git pull
   systemctl --user restart robot
   systemctl --user status robot      # should say "active (running)"
   ```

3. **Check the panel has the command token.** The file `panel/secrets/robot_tokens.yaml` must
   exist on the laptop. Without it, the panel says "Commands locked: no token for robot1" and
   **Start cleaning** stays greyed out. STOP works without a token.
4. **Do a full dry run** on the floor, exactly as in sections 2 to 4. Use the same bottle you
   will use on the day (see section 3).

---

## 2. Setup at the venue

1. **Turn on the laptop's Wi-Fi hotspot.** The Pi joins it by itself.
2. **Check the arm is in park** (folded) before you power on. See the warning below.
3. **Power the robot:** the ESP32 (car batteries) and the Pi (battery pack).
4. **Wait about 90 seconds.** The PIR sensor warms up after power-on. Until then the robot is
   locked ("Locked: warmup") and Start cleaning is greyed out. This is normal.
5. **Open the panel** on the laptop:

   ```powershell
   & $env:USERPROFILE\.venvs\robot404\Scripts\Activate.ps1
   python panel/panel.py
   ```

   It opens http://127.0.0.1:5050 in the browser.
6. **Mark the battery as full** if you just put in a charged pack (see section 4, "Battery").

> **Arm warning.** After the ESP32 restarts, the servos are limp. The first arm move snaps
> every joint to park at full speed. The mission's first move is "go to park", so this happens
> right after Start cleaning. **Fold the arm into park by hand** before that, and the jump is
> small. Hands clear: a limp arm that has sagged still jumps.

### What "good" looks like on the panel

| Where | Good |
|---|---|
| Robot card, badge | **Live** (camera card tag shows **LIVE**) |
| Robot card, ESP32 | **OK** with a ping time in ms |
| Power & Performance, Power level | **OK** (Pi input 4.90 V or more) |
| Power & Performance, alert | **No alerts** |
| Front camera | Live video; "Video · AI fps" shows two numbers, not "—" |
| Front camera, Heading | a number in degrees (the IMU answers) |
| Mission card | chip **Idle**; PIR **Quiet**; Lock **Not locked** |
| Mission card, buttons | **Start cleaning** is clickable |

If anything differs, see section 5.

---

## 3. Floor setup

1. **Use an open area** with walls or boxes around it. The ultrasonic sensor must be able to see
   the edges. The robot stops rows at walls.
2. **Keep soft things away:** bags, coats, curtains. The ultrasonic misses soft objects, so the
   robot can drive into them.
3. **Place bottles standing up, in the path of a row.** The robot only stops for an item it sees
   in its path while cleaning.
4. **Use the same bottle as in testing** (a clear 500 ml bottle). The camera guesses distance from
   the bottle's width in the picture. A much wider or narrower bottle reads closer or further.
5. **Give the bottle a good background.** The approach works best with something solid behind the
   bottle (a wall or box), or with open floor behind it.
6. **Distances:** the robot first stops about 19 cm from the bottle, then creeps straight in and
   stops about **7 cm** in front of it. The arm traces its U around the bottle, so keep other
   objects away from the bottle's sides.
7. **Keep the audience in front of or beside the robot, not close behind it.** The PIR watches
   behind the robot. Motion there locks the robot (see section 4).

---

## 4. Running it

### Start

1. Check the panel looks "good" (section 2).
2. Robot on the floor, area clear, arm in park. One person stands ready to hold the arm.
3. Click **Start cleaning** in the Mission card.

If the robot refuses, the reason shows under the buttons (for example "robot is locked",
"no IMU heading", "camera not working", "ESP32 not connected"). See section 5.

### What the robot does, phase by phase

1. **Park:** the arm goes to park (hold it if the ESP32 just restarted).
2. **Explore (cleaning rows):** light bar on. It drives in straight rows, like a lawnmower, and
   turns at walls. Panel: "Exploring".
3. **Approach:** it sees a new cup or bottle in its path. It remembers where it left the row,
   turns to the bottle, drives up in steps, and stops about 7 cm in front. Panel: "Approaching item".
4. **Sanitize:** light bar off. The arm lifts, reaches over the bottle cap, turns the arm LED on,
   and traces an upside-down U (down the left side, up, down the right side, up). Then the LED
   goes off, the arm folds into park, and the light bar comes back on. Panel: "Sanitizing".
5. **Return:** it drives back to where it left the row and goes on cleaning the same row.
6. Items it already sanitized (or gave up on) are driven around, not sanitized twice.

The mission ends by itself when the room is done, after 30 rows, or after 15 minutes. The
Mission card then shows "Ended" and the reason.

### Stopping

- **STOP** (top right, red; also in every dialog): stops the wheels and turns both lights off.
  It also ends a running mission. It always works, with or without a token.
- **End mission** (Mission card): does the same as STOP, for a running mission.
- STOP does **not** move the arm. If it stopped mid-sanitize, the arm stays where it is.
- If the panel says "STOP not delivered", click **Try again**. The ESP32 also stops the wheels
  by itself if the Pi goes quiet for 0.3 s.

### When a person walks up (PIR lock behind, webcam in front)

The PIR sensor watches behind the robot. When it sees motion, the ESP32 itself stops the
wheels, turns both lights off and freezes the arm. The panel shows "Locked: person".

- **During explore, approach or return:** the mission **pauses** ("Paused"). It goes on by
  itself after 30 s with no motion.
- **During sanitize:** the mission **ends** ("Ended · person") with the arm frozen where it is.
  Move the bottle away carefully, then start a new mission (it parks the arm first).
- **In front:** the PIR can't see there. During a mission the webcam's AI does the same job: someone
  closer than about 1.5 m (an estimate) stops the wheels, both lights and the arm, until nobody has been
  close for 30 s. The panel shows "Locked: person" too. "Locked: camera" = no new pictures.
- The front stop needs the Pi, the webcam and the AI. The **sides are not covered**. Keep spectators 2 m back.
- The PIR can also fire while the robot drives. That is a known limitation: an extra pause.

Do not turn the PIR off for a demo. "PIR off (test)" is for tests only.

### Battery

After you put in a charged pack, tell the Pi so it counts from full:

```bash
ssh pi@robot1.local
cd ~/404RobotNotFound-robotics/pi
python3 scripts/battery.py full
python3 scripts/battery.py status    # check
```

The panel's Battery row shows "? (not marked full)" until you do this. The % only appears after
the Pi has measured at least one full-to-dead run on a pack.

---

## 5. Troubleshooting

| Symptom | Likely cause | Fix |
|---|---|---|
| Panel shows **Offline**, video "Video offline" | Pi not on the hotspot, Pi off or still booting, or `robotd` not running | Check the hotspot is on. Wait 1 min after power-on. `ping robot1.local`. Then `ssh pi@robot1.local` and `systemctl --user status robot`; if stopped: `systemctl --user start robot` |
| Panel shows **Stale** | State messages arrive late (Wi-Fi link) | Move the laptop closer to the robot. If it goes Offline, see the row above |
| ESP32 "not answering" | ESP32 has no power, or its USB cable to the Pi is loose | Check the car batteries and the USB cable. `robotd` reconnects by itself every few seconds |
| "Locked: warmup" | PIR warm-up after power-on | Wait about 90 s after power-on |
| "Locked: person" that never clears | Motion behind the robot | Clear the area behind the robot. It unlocks after 30 s with no motion |
| Start cleaning greyed out, "Commands locked: no token" | No token file on this laptop | Copy `panel/secrets/robot_tokens.yaml` from the laptop that has it |
| "no IMU heading", Heading shows "—" | The IMU stopped answering (loose wires) | Press the 4 IMU jumper wires firmly onto Pi pins 1, 3, 5 and 6. If Heading still shows "—", run `systemctl --user restart robot` (the IMU is only searched for at start) |
| "camera not working", fps shows "—" | Webcam unplugged or the camera/AI HAT didn't start | Check the webcam's USB cable. Then `systemctl --user restart robot`. Its messages: `journalctl --user -u robot -f` |
| Power LOW / CRITICAL, or "Throttled: undervoltage now" | Weak battery pack | Swap in a charged pack. On CRITICAL the robot stops and turns the lights off by itself |
| **Pi reboots or dies** mid-run | Battery pack too weak (brown-out) | Charge or swap the pack. After it died: `python3 scripts/battery.py died`, then `full` after a charged pack. Park the arm before powering on again |
| Robot drives past a bottle | Bottle not in the row's path, lying down, or the AI was not sure enough | Stand the bottle up in the path of a row |
| Robot **stops short** of the bottle | The ultrasonic missed the bottle (nothing solid behind it), or a different-size bottle | Put a wall or box behind the bottle, or open floor. Use the tested 500 ml bottle |
| **Claw hits the bottle** during the U | Robot stopped too close or off-centre, or the webcam was bumped | Press STOP. Check the webcam is not bent or moved. If it moved, the camera numbers in `pi/config.yaml` (approach section) must be measured again: ask the person who built it |
| Robot drives into a bag or coat | The ultrasonic misses soft objects | Remove soft objects from the area |
| A test script fails: serial port busy, or camera busy | `robotd` holds the ESP32 serial port and the camera | `systemctl --user stop robot`, run the script, then `systemctl --user start robot` |
| Arm jumps hard on the first move | The ESP32 restarted: the first move snaps all joints to park | Fold the arm into park by hand before the first move. Park the arm before power-off |

Useful commands on the Pi:

```bash
systemctl --user status robot      # is robotd running?
systemctl --user restart robot     # restart it (idle again afterwards)
journalctl --user -u robot -f      # its messages live (also in ~/404RobotNotFound-robotics/pi/logs/robot.log)
```

**Backup if the robot can't run:** the panel can show a pretend robot on the laptop.

```powershell
cd pi; python robotd.py --fake        # first terminal
python panel/panel.py --fake          # second terminal, from the repo folder
```

---

## 6. After the demo

1. Make sure the mission is over: press **STOP**.
2. **Park the arm.** If a mission ended mid-sanitize, the arm is frozen out of park. Starting a
   new mission parks it first (on the floor, area clear), then press STOP.
3. Shut down the Pi cleanly, then switch off the power:

   ```bash
   ssh pi@robot1.local
   sudo poweroff
   ```

   Wait for the Pi's green light to stop blinking, then switch off the Pi pack and the ESP32
   batteries.
4. Close the panel (Ctrl+C in its terminal).
5. **Charge the battery pack** so it is full for next time.
