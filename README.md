# 404RobotNotFound-robotics

A small indoor mecanum robot that cleans a room by itself. It drives over the floor in rows with
its light bar on (a stand-in for UV). When the camera sees a cup or bottle, it drives up to it,
sanitizes it by tracing an upside-down U around it with the arm's LED, and then goes on cleaning.

**Running a demo?** Follow [docs/demo-runbook.md](docs/demo-runbook.md).

- **Raspberry Pi 5** (the brain, Python): camera + AI HAT+ (Hailo-8L, YOLOv8s), IMU, decisions,
  and the live feed for the laptop panel.
- **ESP32 on the ACEBOTT car shield** (the body, Arduino C++): wheels, 5-servo arm, ultrasonic
  sensor, lights, and the PIR safety lock.
- The ESP32 plugs into a Pi USB port. They talk over USB serial with the plain-text protocol in
  [docs/protocol.md](docs/protocol.md).
- **Laptop panel** (Flask, in the browser): live view of the robot and its safe controls.

**Safety rule:** whenever something fails or is uncertain, the robot STOPS. The ESP32 stops its own
wheels if the Pi goes quiet for 300 ms, and turns everything off by itself when the PIR sees a person.

## Status

| Piece | State |
|---|---|
| Serial link, driving, watchdog, PIR lock, lights | ✅ tested on the robot |
| Person, cup and bottle detection (AI HAT) | ✅ tested on the robot |
| IMU turns (BNO055 on the Pi) | ✅ tested on the robot |
| Explore with the ultrasonic sensor + map | ✅ tested on the robot |
| Approach a bottle and stop 7 cm in front of it | ✅ tested on the robot |
| Sanitize (the U around the bottle) | ✅ tested on the robot, also right after an approach |
| Cleaning rows (coverage) | ✅ tested on the robot (3 straight rows, stops at walls) |
| Battery % (energy counting) | 🟡 written; learns the pack's capacity from full-to-dead runs |
| Laptop panel + robot program (`robotd.py`) | 🟡 live feed, safety, power, battery and video work on the robot; starts at boot; missions not floor-tested yet |
| Mission runner (clean → find → approach → sanitize → clean) | 🟡 works in the simulator; runs inside robotd (panel's Start cleaning); floor test next |

## Layout

```
docs/protocol.md            Pi <-> ESP32 message format and the ESP32's safety rules
esp32/robot_body/           ESP32 firmware (open this folder in the Arduino IDE)
  robot_body.ino              main loop: serial commands, watchdog, distance reports
  config.h                    pins, speeds, arm limits, watchdog time
  motors.cpp, motor_driver.cpp  mecanum wheel math + the shield's motor chip
  arm.cpp                     smooth arm moves with a speed cap and joint limits
  ultrasonic.cpp, lights.cpp  distance sensor; light strip + arm LED
  safety_lock.cpp             PIR: stop everything when a person is near
esp32/tests/                one small sketch per part (I2C scan, PIR, lights, motors, arm)
pi/                         Raspberry Pi code
  config.yaml                 all Pi settings
  arm_poses.yaml              taught arm poses: park and the 5 U poses
  robotd.py                   the robot program: owns the serial port, serves the live feed
  main.py                     the robot console (type commands by hand)
  robot/                      one module per subsystem
    serial_link.py, protocol.py, ports.py   talk to the ESP32
    vision.py                 people, cups and bottles: camera + AI HAT (YOLOv8s)
    imu.py                    BNO055 heading, for accurate turns
    explore.py                scan-and-explore with the ultrasonic sensor + a rough map
    coverage.py               cleaning rows ("lawnmower" pattern) with the light bar on
    approach.py               drive up to a cup or bottle and stop where the arm can reach it
    arm_control.py, arm_poses.py   arm joints and saved poses
    sanitize.py               the U around the bottle with the arm LED on
    mission.py                the whole job: rows, then approach + sanitize each new item, then back to the row
    power.py, battery.py      Pi power warnings, power.csv, battery % by energy counting
    service/                  robotd's live state, history and web server (real and fake robot)
  scripts/                    programs to run on the robot (hardware tests first, then features)
  sim/                        a 2D simulator to test driving rules on the laptop
  tests/                      unit tests that run on any laptop (fake ESP32, no hardware)
panel/                      the laptop panel (Flask): panel.py routes, checks.py, pi_ssh.py, static/
```

## Hardware

| Part | Where |
|---|---|
| Raspberry Pi 5 + AI HAT+ (Hailo-8L) | the brain; joins the laptop's Wi-Fi hotspot, `ssh pi@robot1.local` |
| USB webcam on the Pi | raised and tilted down; sees a bottle from about 19 cm to past 1 m |
| BNO055 IMU (Dexter) | Pi I2C: pin 1 3.3 V, 3 SDA, 5 SCL, 6 GND, address 0x28 |
| ESP32 + ACEBOTT Car Shield V2 (QD001 V2 kit) | USB to the Pi |

ESP32 pins (from ACEBOTT's `ACB_SmartCar_V2` library and sample code, then checked part by part):

| What | Pins |
|---|---|
| Motors | Serial2 to the shield's motor chip: TX GPIO17, RX GPIO16, 9600 baud. M1 front-left, M3 front-right, M2 rear-left, M4 rear-right |
| Ultrasonic | Trig GPIO13, Echo GPIO14 |
| PIR motion sensor (HC-SR501), watches behind the robot | GPIO34 (input only) |
| Light strip (UV stand-in) via XY-MOS MOSFET | GPIO22 (I2C header, SCL column) |
| ACEBOTT LED module on the arm (the "sanitize" light) | GPIO21 (I2C header, SDA column) |
| Arm, 5 servos | GPIO25 base, GPIO26 shoulder, GPIO27 upper arm, GPIO33 wrist (rolls the claw), GPIO4 claw |
| Line tracker | GPIO 35, 36, 39 (not used) |
| Still free | GPIO12 and GPIO2. Both are boot pins: GPIO12 must be LOW at power-on |

The ESP32's I2C header is used for the lights as plain outputs, so no I2C device can go there. That's
why the IMU is on the Pi.

## Setup

### Laptop (Windows)

The virtual environment lives **outside** the OneDrive folder, so OneDrive doesn't sync thousands
of library files.

```powershell
python -m venv $env:USERPROFILE\.venvs\robot404
& $env:USERPROFILE\.venvs\robot404\Scripts\Activate.ps1
pip install -r requirements-laptop.txt
cd pi; python -m pytest            # unit tests, no hardware needed
```

If PowerShell refuses to run `Activate.ps1`, run once:
`Set-ExecutionPolicy -Scope CurrentUser RemoteSigned`.

To program the ESP32 from the laptop, also install the **Arduino IDE 2** (or `winget install ArduinoSA.CLI`)
and the **CH340 USB driver** if Windows doesn't show a COM port when the ESP32 is plugged in.

### Pi (Raspberry Pi OS "trixie" 64-bit, Python 3.13)

```bash
sudo apt update
sudo apt install -y python3-opencv i2c-tools hailo-all   # hailo-all = AI HAT+ driver + tools; reboot after
git clone -b feature/serial-protocol https://github.com/mariam-kerzazi/404RobotNotFound-robotics.git
python3 -m venv --system-site-packages ~/.venvs/robot404  # can still use apt packages (OpenCV, Hailo, lgpio)
~/.venvs/robot404/bin/pip install pytest
source ~/.venvs/robot404/bin/activate
cd 404RobotNotFound-robotics/pi && python -m pytest       # unit tests, no hardware needed
```

The `pi` user needs the `dialout`, `i2c` and `gpio` groups, and I2C must be on (`raspi-config`).
Hardware libraries come from apt, not pip, which is why the venv uses `--system-site-packages`.

### ESP32

No extra Arduino libraries are needed. Unplug the ESP32's USB cable from the Pi and plug it into the
laptop, then:

```powershell
$cli = "$env:USERPROFILE\.arduino-tools\arduino-cli.exe"
& $cli board list                                   # find the COM port, e.g. COM5
& $cli compile --fqbn esp32:esp32:esp32 esp32/robot_body
& $cli upload  --fqbn esp32:esp32:esp32 -p COM5 esp32/robot_body
& $cli monitor -p COM5 -c baudrate=115200           # expect READY, then DIST lines; type PING -> PONG
```

Or use the Arduino IDE 2: open `esp32/robot_body/robot_body.ino`, board "ESP32 Dev Module", upload,
then Serial Monitor at 115200 with "Newline" line ending.

**Single-part test sketches** in [esp32/tests/](esp32/tests/) (each replaces the robot firmware until
you upload `robot_body` again):

| Sketch | Checks | Pass when |
|---|---|---|
| `test_01_i2c_scan` | nothing else uses the I2C pins 21/22 | prints PASS (no devices) |
| `test_02_pir` | PIR on GPIO34 | after 60 s warm-up, `PIR 1` when you wave, `PIR 0` a few seconds after you stop |
| `test_03_lights` | strip on GPIO22, LED module on GPIO21 | strip bright, then dimmer, then off; LED on, off, fade |
| `test_05_motors` | each wheel alone (batteries on, wheels off the ground) | the named wheel rolls forward |
| `test_06_arm` | which servo is which joint (batteries on, arm clear) | middle position, slow wiggle, then limp |

## Running the robot

Run from the `pi/` folder on the Pi. Only one program can use the ESP32 and the camera at a time,
so stop the robot program first (`systemctl --user stop robot`) before a script that drives, moves
the arm or uses the camera.

**Hardware tests, in order:**

| Step | Command | Wheels | Pass when |
|---|---|---|---|
| 1 | `python3 scripts/test_01_serial_ping.py` | don't move | 5 PONGs; the distance changes when you wave a hand |
| 2 | `python3 scripts/test_02_drive_forward.py` | **off the ground** | all 4 wheels spin forward ~1 s, then stop |
| 3 | `python3 scripts/test_03_watchdog.py` | **off the ground** | short twitch, `WDT` after about 300 ms |
| 4 | `python3 scripts/test_04_pir_lights.py` | don't move | unlocks after ~90 s, lights on; waving at the PIR turns them off |
| 5 | `python3 scripts/test_05_person_detect.py` | don't move | "PERSON" when you walk in, left/right follows you |
| 6 | `python3 scripts/test_06_imu_turn.py` | **on the floor** | turns by the asked angle |
| 7 | `python3 scripts/test_07_items.py` | don't move | sees cups and bottles |
| 8 | `python3 scripts/calibrate_motion.py` | **on the floor** | prints speeds to copy into config.yaml |

**Features** (all have `--help`; most take `--pir-off` for testing, which the ESP32 undoes after 10 min):

| Command | What it does |
|---|---|
| `python3 scripts/explore.py` | scan-and-explore; map saved in `logs/maps/` |
| `python3 scripts/coverage.py --max-rows 3` | cleaning rows with the light bar on; `--on-item stop` ends at a bottle |
| `python3 scripts/approach.py --item bottle` | drive up to a bottle and stop about 7 cm in front of it |
| `python3 scripts/sanitize.py` | the U around the bottle (`--sim` runs it on the laptop) |
| `python3 scripts/mission.py --max-rows 3` | the whole mission (`--sim` runs it on the laptop) |
| `python3 scripts/battery.py status` | battery %; run `full` after putting in a charged pack, `died` after the Pi ran out |
| `python3 scripts/sim_coverage.py`, `sim_explore.py` | the same driving rules in the simulator, on the laptop |

**Robot console:** `python3 main.py`, then `help`: status, lights, drive, power, the arm (`joint`,
`pose`, `sanitize`) and `look` (person detection). It warns when the Pi's power is low and stops
everything when it's critical.

Settings are in `pi/config.yaml`; logs go to `pi/logs/`.

## Laptop panel

A browser page on the laptop that shows the robot's live state (safety, power and battery, sensors,
arm, map, history) and runs its safe actions. It also checks the Pi over SSH and runs the unit tests.
Plan: [.plans/robot-monitor-spec.md](.plans/robot-monitor-spec.md).

```powershell
& $env:USERPROFILE\.venvs\robot404\Scripts\Activate.ps1
python panel/panel.py                      # opens http://127.0.0.1:5050
```

On the Pi, `python3 robotd.py` serves the feed the panel watches (port 8080).

**Start at boot (Pi):** the robot program runs as a systemd *user* service, so it needs no `sudo`
to stop or start. It boots idle: it never starts a mission by itself.

```bash
sh ~/404RobotNotFound-robotics/pi/scripts/install_service.sh   # install + start (no sudo)
sudo loginctl enable-linger pi                                  # once: start at boot, even with nobody logged in
systemctl --user stop robot       # before a test script: only one program can use the ESP32 and camera
systemctl --user start robot      # afterwards
journalctl --user -u robot -f     # its messages (also in pi/logs/robot.log)
```

While it runs it also logs the Pi's power to `pi/logs/power.csv` and counts the battery %.

**Without the robot (fake mode):**

```powershell
cd pi; python robotd.py --make-token       # first time only: the token commands need (git-ignored)
cd pi; python robotd.py --fake             # pretend robot on http://127.0.0.1:8080/state
python panel/panel.py --fake               # the panel, watching the fake robot
```

- STOP always works; other commands need the robot's token in `panel/secrets/robot_tokens.yaml`.
- The panel logs in to the Pi with the laptop's SSH key. A password, if needed, is kept in memory
  only, never saved.
- The panel only listens on `127.0.0.1`, so other computers can't open it.

## Workflow

Never push to `main`. Work on a feature branch (`feature/serial-protocol` for now), one tested piece
at a time.
