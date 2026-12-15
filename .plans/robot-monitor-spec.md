# Robot monitor: spec

**Status (2026-12-11):** steps 1–3 built and stand-tested; battery % in the power card; 3D arm
rig built (waits for the calibration). Steps 4–6 built: camera feed and mission runner by the
robot session, wired into robotd by the Interviewer (unit-tested with fakes, **not yet run on the
real robot**); start at boot installed on the Pi. Next: stand test of steps 4–5, then a floor test.
**Commit hashes** in this file, e.g. "(abc3e4a)", are from before the branch was squashed into
b7e9a4f on 2026-12-10: they no longer exist on the remote, and only mark when a piece landed.
**Owners:** Interviewer agent builds the backend and the panel. Design agent reviews the look
against [robot-monitor-design.md](robot-monitor-design.md), which holds all visual rules.

## 1. Goal

A live page where we can see what the robot is doing and run its safe actions: mission state and
time, safety (PIR, person), power and health, the camera with detections, sensors, arm angles,
and a rough map. v1 serves the dev team and the demo. It is **fleet-shaped**: one robot today, but
the data model and layout take N robots without a rewrite.

## 2. Decisions from the interview

| Topic | Decision |
|---|---|
| Where the page runs | The **laptop**, by extending the existing Flask `panel/`. The Pi joins the laptop's Wi-Fi hotspot, so the laptop can always reach the Pi, on stage too. |
| Robot side | One long-running **robot program** owns the serial port, runs missions as modes and serves the live feed. It **starts at boot** (systemd) and waits idle. |
| Data link | The robot **pushes** a live feed (about 2 Hz). SSH stays for tests and code updates. |
| Look | Reference-image style (frosted cards), **real data only**, light and dark themes, camera as the big "hero" area. |
| Control | **Watch + safe actions**: STOP, start/stop cleaning, PIR-off test, run detection, run tests. No manual driving. |
| Mission | **One "Start cleaning" button** runs explore → approach → sanitize as one mission. Phases that aren't built yet show "not built" and are skipped. |
| Panel loses Wi-Fi | The robot **keeps going**. All safety is on board. The panel reconnects and catches up. |
| History | **Mission log + events** are saved on the robot. No snapshots. |
| Video | About **5 fps**, with boxes drawn by the browser. |
| Commands | Need a **shared token**. Watching is open on the hotspot. **STOP is always open**, because stopping is always safe. |
| PIR off | **Confirm + visible countdown** on every screen, plus a one-click "PIR back on". The ESP32's 10-minute auto-on stays. |
| Robot list | A **list in the panel's settings** (name + host). |
| Map card | The **explorer's rough map** replaces "Live Location". |
| Robot drawing | **Open.** The user is bringing a drawing made by another agent. Until then the card shows 5 angle rows (see the design file, section 6). |

## 3. Architecture

```
 Pi (robot1.local)                                    Laptop (hotspot host)
 ┌──────────────────────────────────────────┐        ┌───────────────────────────────┐
 │ robot program (pi/robotd.py, systemd)    │        │ panel/panel.py (Flask :5050)  │
 │  ├─ SerialLink ── ESP32 (wheels/arm/PIR) │  HTTP  │  ├─ robot list (robots.yaml)  │
 │  ├─ PowerMonitor (also writes power.csv) │◄──────►│  ├─ relays feed, video, cmds  │
 │  ├─ IMU, vision thread (Hailo, webcam)   │  :8080 │  ├─ SSH: tests, restart, git  │
 │  ├─ MissionRunner (explore/approach/…)   │        │  └─ page + static files       │
 │  ├─ StateHub: one snapshot of everything │        └──────────────┬────────────────┘
 │  ├─ History: logs/missions + events      │                       │ 127.0.0.1 only
 │  └─ HTTP server (stdlib, threads)        │                 browser on the laptop
 └──────────────────────────────────────────┘
```

- **The browser talks only to the laptop panel.** The panel relays the feed, the video and the
  commands. So the page has one origin, the existing `X-Robot-Panel` header check still protects
  the API, and the token never reaches the browser.
- **One owner of the serial port.** Missions become modes of the robot program. The test scripts
  and the `main.py` console still open the port themselves, so the service must be stopped first:
  `sudo systemctl stop robot` (the panel gets a "Stop/Start robot program" button, over SSH).
- **The robot program replaces the planned power-logger service.** It runs from boot and already
  holds a `PowerMonitor`, so it writes `power.csv` and stays the only writer. Update
  `power-logger-plan.md` to point here.
- **No new Pi dependencies.** The HTTP server uses Python's `http.server`
  (`ThreadingHTTPServer`). JPEG encoding uses OpenCV, which the Pi already has.
- **Fake mode for laptop development and demo backup:** `python pi/robotd.py --fake` runs on the
  laptop with `tests/fake_esp32.py`, no camera (a test pattern) and no IMU, and serves the same
  feed. The frontend is built against fake mode first.

## 4. Robot program (`pi/robotd.py` + `pi/robot/service/`)

### 4.1 Threads

| Thread | Does | Rate |
|---|---|---|
| serial reader | (exists in SerialLink) DIST, PIR, LOCK, PIRLOCK, ARMDONE | as sent |
| power | `PowerMonitor` check + CSV | 5 s / 60 s |
| vision | camera frame → Hailo → people + items. Keeps the latest frame. Always on, because people detection is part of safety. | camera rate |
| imu | heading | 10 Hz |
| mission | runs the current mission. Idle when none. | n/a |
| http | feed, video, commands | per request |

`StateHub` holds the latest value of everything, behind one lock. Each source writes its piece.
`snapshot()` returns the feed JSON (section 5). A value that a source hasn't updated within its
expected time is sent as `null`, never as an old number.

### 4.2 Missions ("Start cleaning")

```
idle ──start──► explore ──item seen──► approach ──arrived──► sanitize ──► explore …
  ▲                │  (rounds done / STOP / critical power / error)            │
  └────────────── ended ◄──────────────────────────────────────────────────────┘
```

- `sanitize` (user, 2026-12-09): **no pick-up, the claw stays closed.** The arm LED (`ARMLIGHT`)
  stands in for UV; the robot goes around the item with it on, if it can. The robot session builds
  it as an importable piece (stop flag, `Stop` on lock/power, arm moves through `ArmTracker.move`).
  **Built (839e3a7); approach → sanitize worked on the floor 2026-12-10:** `robot/sanitize.py`
  `Sanitizer(arm, link, SanitizeSettings.from_config(config), say=..., should_stop=fn).run()`.
  `arm` needs `.go(angles, ms) -> bool`, `.angles()` and `.poses`: the runner wraps `ArmTracker` in
  a small adapter with `go()`. Returns `done`, `no_pose`, `person`, `refused` or `stopped`
  (`should_stop` checked between joint moves). Order (user, 8d84fe2 + ddd9b94): light bar off;
  `top_centre` over the cap with `ARMLIGHT` on; down and back up the left side; down and back up the
  right side; LED off over the cap; park; light bar back on. The claw rolls out on the way down
  (`sanitize.wrist_roll_deg` 65) and re-centres at the top. Poses: 874f051, `pi/arm_poses.yaml`.
  On anything but `done` the arm stays put and both lights stay off.
  Approach for sanitize (worked on the floor): `target_cm 7`, `final_creep_cm 12`,
  `arrive_margin_cm 12`: "arrives" at ~19 cm, where camera and ultrasonic both still see the item,
  then creeps straight to ~7 cm (below ~15 cm neither sees it reliably). In config.yaml
  (`approach:`, abc3e4a): `ApproachSettings.from_config` picks them up, no overrides needed.
- Phase list: `explore`, `approach`, `sanitize`. Until that piece exists, `sanitize` is **not built**: the runner
  logs `phase_skipped`, marks that item done and goes back to `explore`. The feed reports each
  phase as `built: true/false`, so the panel can show "not built".
- Uses the existing `Explorer` and the approach code (`plan()` + the drive loop). They already
  raise `Stop` on PIR lock and power problems, and they get a **stop flag** that the runner sets.
- `Approach.run()` results (as of a89df50) and what the runner does with them:
  - `arrived`: counts toward items_approached, then on to `sanitize`.
  - `lost`, `stuck`, `too_many_steps`: log an `item_found`-detail event with the result, mark
    that item given up, then go back to `explore`.
  - `stopped`: end the mission with the same reason as the stop.
- The runner passes `--item` behaviour through `pick_item()` (bottle or cup, locked per approach)
  and uses the heading change that `Approach.drive()` now returns to keep the map pose honest.
- The light strip (UV stand-in) is on during `explore` and `approach` (user, 2026-12-11). Sanitize
  turns it off for the arm and back on after.
- **STOP** (panel or anything else): sets the stop flag, sends `STOP`, `LIGHT 0` and `ARMLIGHT 0`
  at once, without waiting for the mission thread. The mission ends with reason `stopped`.
- Losing the panel does **nothing** to the mission.
- A person lock **pauses** the mission (the ESP32 already stops everything). It continues after the
  ESP32 unlocks. Each pause is an event and adds to `interruptions`.
- At boot the program is **idle**. It never starts a mission by itself.

### 4.3 History (`pi/logs/`, already git-ignored)

- `missions.jsonl`: one line per finished mission: id, start, end, duration_s, end_reason
  (`done`/`stopped`/`power`/`error`), seconds per phase, items_found, items_approached,
  interruptions, min_volts, the map (path + obstacles).
- `events.jsonl`: `{t, robot, kind, detail}`. Kinds: `boot`, `mission_start`, `phase`,
  `phase_skipped`, `mission_end`, `person_seen`, `lock`, `unlock`, `pir_off`, `pir_on`,
  `item_found`, `power_level`, `link_lost`, `link_back`, `error`; real missions add
  `item_approached`, `item_sanitized`, `item_given_up`, `mission_paused`, `mission_resumed`,
  `mission_stop`, `mission_error`.
- Each file rolls over at about 1 MB (keep 3 old files).

## 5. HTTP API on the robot (port 8080)

| Method + path | Token? | Returns / does |
|---|---|---|
| `GET /feed` | no | Server-Sent Events: `state` every 0.5 s (5.1), `vision` per AI result (5.2), `event` as each event happens |
| `GET /state` | no | The same JSON once (for debugging in a browser) |
| `GET /video.mjpg` | no | MJPEG, about 5 fps, 640 px wide, no boxes drawn. Encoded only while a viewer is connected. |
| `GET /map` | no | Current or last mission map: `{path:[[x,y,heading]…], obstacles:[[x,y]…], note}` |
| `GET /missions?limit=20` | no | Recent missions, newest first |
| `GET /events?since=<t>` | no | Events after time t |
| `POST /cmd/stop` | **no** | STOP, as in 4.2 |
| `POST /cmd/mission/start` | yes | Starts "cleaning". 409 if already running or locked. |
| `POST /cmd/mission/stop` | yes | Ends the mission cleanly (same as STOP, reason `stopped`) |
| `POST /cmd/pir {"on":false}` | yes | `PIRLOCK 0` / `PIRLOCK 1` |
| `POST /cmd/detect` | yes | Writes one detection result into the events (the "run detection" check) |

The token is sent as the `X-Robot-Token` header. On the Pi it is kept in
`pi/secrets/panel_token` and on the laptop in `panel/secrets/robots_tokens.yaml`. Add
`*/secrets/` to `.gitignore`. A wrong or missing token returns 401.
"Watching is open" means only on the hotspot network: the server listens on the Wi-Fi address,
not on the internet.

### 5.1 Feed `state` JSON (v1)

```json
{
  "v": 1, "robot": "robot1", "seq": 1234, "t": 1765200000.5,
  "uptime_s": 5321, "version": "b3a5b14",
  "link":   {"esp32": true, "ping_ms": 4.1, "esp32_version": "1.3"},
  "mission": {
    "state": "running",
    "phase": "approach",
    "phases": [{"name": "explore", "built": true}, {"name": "approach", "built": true},
               {"name": "sanitize", "built": false}],
    "started_t": 1765199400.0, "elapsed_s": 600, "paused": false, "pause_reason": null,
    "items_found": 2, "items_approached": 1, "interruptions": 1, "end_reason": null
  },
  "safety": {
    "pir": 0,
    "locked": false,
    "lock_reason": null,
    "pir_lock_on": true,
    "pir_off_left_s": null
  },
  "power":  {"volts": 5.08, "level": "ok", "undervolt_now": false,
             "undervolt_since_boot": false, "cpu_temp_c": 61.2,
             "throttled_flags": [], "throttled_raw": "0x0"},
  "sensors": {"distance_cm": 42, "heading_deg": 87.5, "imu": true},
  "vision": {"ai_fps": 9.8, "video_fps": 5.0, "people_now": 0, "items_now": 1},
  "map":    {"seq": 17, "pose": {"x_cm": 120.0, "y_cm": -35.0, "heading_deg": 87.5}},
  "arm":    {"angles": {"base": 170, "shoulder": 90, "upper": 20, "wrist": 90, "claw": 90},
             "moving": false, "pose": "park", "source": "commanded"},
  "lights": {"strip": 255, "arm": 0, "max": 255}
}
```

### 5.2 Feed `vision` message (boxes, at the AI rate)

Boxes travel in their own SSE message, `event: vision`, sent once per AI result (about 10 Hz),
so they keep up with the 5 fps video. They are not part of the 2 Hz `state` message.

```json
{"robot": "robot1", "t": 1765200000.42, "frame_w": 640, "frame_h": 480,
 "people": [{"box": [0.1, 0.2, 0.3, 0.9], "score": 0.82, "near": false}],
 "items":  [{"kind": "bottle", "box": [0.55, 0.4, 0.62, 0.7], "score": 0.67,
             "offset": 0.17, "width": 0.07}]}
```

- `t` = the time the detection's camera frame was taken (robot clock).
- The panel **hides boxes older than 0.6 s**. To avoid comparing two clocks, it measures age as
  the time since that `vision` message **arrived**.
- The relay passes `vision` messages straight through, never batched.

### 5.3 Map coordinates

- Units are **cm**. The origin is where the robot stood when the mission started.
- **+x** = the direction the robot faced at the start, **+y** = to its left.
- Heading in degrees, **counter-clockwise positive**, 0 = the start direction.
  This is the frame `explore.py` already uses. On screen, +x points up and +y points left. The
  map card shows a small "↑ = start facing" arrow in a corner, so "up" isn't read as compass north.
- `map.pose` in the state message is the robot's position now (2 Hz). `map.seq` goes up whenever a
  scan or path point is added. The panel fetches `GET /map` **only when `seq` changes**. The map
  is a dead-reckoning guess and drifts. The card says "rough".
- With no mission since boot, `map` is `null`.

Value meanings:

- `mission.state`: `idle`, `running`, `paused` or `ended`.
- `mission.phase`: `explore`, `approach`, `sanitize` or `null`.
- `safety.pir`: `1` = motion, `0` = no motion, `-1` = warming up, `null` = no data.
- `mission.pause_reason`: while paused, why (`"person"`, `"warmup"`); otherwise `null`.
- `safety.locked`: `true`, `false`, or `null` = unknown (no data). Unknown is shown as
  "no data" and counts as locked: Start cleaning stays disabled. *(Changed while building: the
  first draft had `lock: null` = not locked, which showed "not locked" when the link was down.)*
- `safety.lock_reason`: `"person"` or `"warmup"` while locked, else `null`.
- `safety.pir_off_left_s`: seconds until the PIR lock turns itself back on, while it is off for a test.
- `power.level`: `ok`, `low` or `critical`.
- `power.low_v` / `power.critical_v`: the robot's own `warn_volts` / `critical_volts`, so the
  panel's volts gauge draws its tick marks at the real thresholds.

Rules:

- A field whose source is missing or stale is **`null`**. The panel shows "—" and "not measured".
- Boxes are fractions of the frame (0..1: x1, y1, x2, y2), so the browser can draw them over the
  video at any size.
- There is **no battery %**. The 18650 pack isn't measured. `volts` is the Pi's 5 V input.
- `arm.angles` are named by joint (protocol order: base, shoulder, upper, wrist, claw), in degrees
  0–180. They are commanded or arrived values (from `ARMDONE`). The servos don't report back.
- `power.throttled_flags` = the robot decodes `vcgencmd get_throttled` into words:
  `undervoltage_now`, `freq_capped_now`, `throttled_now`, `soft_temp_limit_now`,
  `undervoltage_since_boot`, `freq_capped_since_boot`, `throttled_since_boot`,
  `soft_temp_limit_since_boot`. The panel never decodes bits. `throttled_raw` is for debugging only.
- `lights.strip` and `lights.arm` are PWM levels 0–255 (`LIGHT` / `ARMLIGHT` in the protocol).
  Both have the same maximum, given as `lights.max`.
- `vision.video_fps` = the frames per second actually sent on `/video.mjpg` (null with no viewer).
  `vision.ai_fps` = the rate of detection results.
- `seq` goes up by 1 per message. The panel marks data **stale** after 2 s without a message and
  **offline** after 5 s.
- `v` changes only for breaking changes. New fields can be added at any time.

## 6. Laptop panel (`panel/`)

- `panel/robots.yaml`: `[{name: robot1, host: robot1.local, port: 8080, ssh_user: pi}]`.
  The page's left rail lists these robots. One entry today.
- Relay routes (all behind the existing `X-Robot-Panel` check):
  `GET /api/robots`, `GET /api/robots/<name>/feed` (SSE relay),
  `GET /api/robots/<name>/video.mjpg`, `GET /api/robots/<name>/map|missions|events`,
  `POST /api/robots/<name>/cmd/...`. The panel adds the token for the robot.
- The two streams (`feed`, `video.mjpg`) are the only API routes that skip the `X-Robot-Panel`
  header check, because EventSource and `<img>` can't send headers. They are read-only, and
  another site can't read an EventSource from the panel (no CORS).
- The relay reconnects to the robot by itself and sends `{"robot":"robot1","online":false}`
  while it can't reach the robot.
- The existing features stay: connection/SSH, status checks, laptop and Pi unit tests, snapshot.
  New SSH action: "Restart robot program" (`sudo systemctl restart robot`).
- **PIR-off flow:** a dialog explains the risk, then the user **holds the button for 2 s** to
  confirm. While the PIR lock is off, every screen shows a red "PIR OFF · m:ss left" banner with
  a "Turn PIR back on" button. The countdown comes from the robot (`pir_off_left_s`), not a
  browser timer.
- **STOP:** works whether or not a token is set, and is sent on press. If the relay fails, the
  page says so loudly ("STOP not delivered"). It never fails silently.
- Everything that comes from the robot is written with `textContent`, never `innerHTML`.
- Look and layout: [robot-monitor-design.md](robot-monitor-design.md).

## 7. Card ↔ field map (for Design's check)

| Card | Fields |
|---|---|
| Rail tile | `robot`, online/stale state, `mission.state`, `power.level` |
| Robot | `robot`, `version`, `uptime_s`, `link.*` |
| Mission & Safety | `mission.*`, `safety.*` |
| Power & Health | `power.*` |
| Explorer map | `map.pose`, `map.seq` → `/map` (5.3) |
| Hero | `/video.mjpg`, `vision` messages (5.2), `vision.video_fps/ai_fps`, `sensors.distance_cm`, `sensors.heading_deg` |
| Robot pose | `arm.*` |
| Lights | `lights.*` |
| Checks · Tests | existing `/api/status`, `/api/tests/*`, plus `/cmd/detect` |
| Past missions (drawer) | `/missions`, `/events` |

## 8. Build order (one tested piece at a time)

1. `StateHub` + `GET /state` + `GET /feed` in fake mode, with unit tests (fake ESP32, fake clock).
2. Panel relay + `robots.yaml` + the new page (Design reviews) against fake mode on the laptop.
3. Commands: STOP, token, PIR-off flow. Test on the stand with the wheels off the ground.
4. Vision thread + `/video.mjpg` + boxes. Check the Pi CPU and the AI fps with the stream on.
   The webcam was raised ~17 cm, centred and tilted (2026-12-10) and re-fitted in 5b2c90c
   (camera_right_cm 2.7, camera_yaw_deg -0.9, width_k 9.62, width_c -21.5): box-based distance
   can use config.yaml as it is.
   Decide whether the feed uses `detect_all(zoom=config vision.zoom_box)` (9dc84d2): a bottle at
   ~2.45 m went from 0/10 to 10/10 sightings, but each look takes 36 ms instead of 17, so the AI
   fps halves. Measure both before choosing; people detection (safety) must keep its rate.
   **Built:** `robot/service/camera_feed.py` (robot session; on the Pi: AI 14.9 fps, 640×360 JPEG
   ~29 KB; zoom off by default, `vision.feed_zoom: true` turns it on). robotd's RealRobot owns one
   CameraFeed: video, vision messages, the `vision` section (+ `camera_error`), "run detection",
   and the mission's `look_items`. If the camera won't start, everything else keeps working and a
   mission is refused. `robotd.py --no-camera` leaves the webcam free for scripts.
5. `MissionRunner` + history files. Floor test. **Split (2026-12-11, user asked the robot session
   to build the runner):** the robot session writes `robot/mission.py`
   `MissionRunner(explorer, link, look, arm, config, say, should_stop, on_event)`: coverage rows →
   bottle in path → approach → sanitize → drive back to the row → resume; items already sanitized
   are driven around; returns `done`/`time`/`max_rows`/`stopped`/reason; `on_event(kind, detail)`
   for phases and item results. The Interviewer runs it in robotd as the mission thread (stop
   flag, STOP, events → history/hub, all phases `built: true`) and wires the panel. Don't start a
   second runner.
   The cleaning rows can come from `robot/coverage.py` (e4c0a6a, not tried on the real robot
   yet): `Coverage(explorer, CoverageSettings.from_config(config), say=..., on_row_step=fn)`.
   `on_row_step()` runs ~10×/s on a row: return `"item"` for a cup/bottle in the path within
   ~40 cm (noted in `cov.items`, driven around), another string to end the run with that reason
   (e.g. `"sanitize"` → approach), or None. `run()` returns `done`, `time`, `max_rows`, `stopped`
   or that reason. Optional `coverage:` section in config.yaml.
   **Built:** `robot/mission.py` (robot session). robotd side: `robot/service/real_mission.py`
   (MissionJob thread, TrackedArm over ArmTracker, LightsLink, Serialized IMU, map path). Start
   is refused while locked, without the ESP32, IMU heading or camera, or on critical power. STOP
   / End mission set the stop flag (drive loops check it ~10×/s) and send STOP + lights off at
   once. "return" shows as explore in the feed. A mission record (items, map) is written at the
   end. Floor test still to do.
6. **Built (robot session):** `pi/systemd/robot.service` is a systemd *user* unit
   (`pi/scripts/install_service.sh`, no sudo; README "Start at boot"). robotd now normally runs on
   the Pi: scripts need `systemctl --user stop robot` first; deploy with
   `git pull && systemctl --user restart robot`. The user still runs
   `sudo loginctl enable-linger pi` once for boot-time start without a login. The power-logger
   plan is covered: robotd's PowerMonitor writes power.csv and counts battery %.

## 9. How to check it works

- Fake mode: the page shows all cards with changing values. Stopping `robotd` makes the page show
  stale within 2 s and offline within 5 s.
- On the stand: PIR off from the panel → the banner counts down from the robot's value; covering
  and uncovering the PIR flips `safety.pir`; STOP stops the wheels within 0.3 s of the click.
- Close the laptop lid mid-mission → the mission continues. Reopen → the panel catches up and the
  events show what happened.
- AI fps with the video stream on vs off: write down both. If the stream costs more than 20 %,
  lower the fps or the frame size.
- `power.csv` keeps one line per minute while the program runs, and nothing else writes it.

## 10. Open questions

- **Robot drawing** for the pose card: waiting for the user's file from another agent.
- ~~Light strip on during which phases?~~ explore + approach (user, 2026-12-11); off during the
  arm's sanitize pass.
- When does a cleaning mission end by itself: N explore rounds, a time limit, or only STOP?
  `Coverage` ends on `done`, `max_rows` or `max_minutes`; the mission could end with it.
- ~~Power level hysteresis (step 3)~~ Built as proposed in `robot/service/real.py`: back to "ok"
  only above `warn_volts + 0.03`, at most one `power_level` event per 30 s; "critical" is reported
  at once and also sends STOP + lights off. `PowerMonitor` itself is unchanged.
- Later (fleet): auto-discovery, a fleet summary ring with real counts, a cloud hub, login.
