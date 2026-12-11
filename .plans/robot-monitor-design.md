# Robot monitor: design rules (from the user's reference image)

Owner: Design agent (reviews). Builder: Interviewer agent.
Data and behaviour live in `robot-monitor-spec.md`. This file covers only how the panel looks.

## 1. Layout (follow the reference image)

```
+------+---------------------------------------------------------------+
| rail | top bar: name · link badge ·                     [ STOP ]     |
|      +-------------+-------------+--------------+---------------------+
| bot1 | Robot card  | Mission &   | Power &      | Explorer map        |
|      | (left tile) | Safety      | Health       | (replaces Live Loc.)|
|      +-------------+-------------+--------------+---------------------+
|      |  HERO: live front-webcam + detection boxes (the "scene")      |
|      |  overlay chips: distance cm · heading ° · person/cup/bottle   |
|      +-----------------------+-----------------+---------------------+
|      | Robot pose (slot)     | Lights          | Checks · Tests      |
+------+-----------------------+-----------------+---------------------+
```

- **Left rail** (72px): one tile per robot (icon + status dot). One entry today, built for N.
- **Top strip**: 4 glass cards with the same height (the image's ~200px). From 1100px down they wrap 2×2; from 700px down, one column.
- **Hero**: the camera feed takes the large scene area. **Don't let cards cover the picture**: in the image the cards float over the scene, but here the picture is data, and detections near the top of the frame must stay visible. Keep the strip above the hero and get the "floating" feel from the page background and glass.
- **STOP** is visible at all times, top right, and never covered or collapsed.
- **Fleet Summary ring**: there's one robot and no battery %, so the ring is **optional**. If you use it, it shows only real counts (robots online/offline, active/idle). Otherwise the Robot card gets the space.

## 2. Tokens (the user's light and dark themes; extend `panel.css` `:root`, don't fork it)

| Token | Light | Dark |
| --- | --- | --- |
| `--bg` (page) | `#eef1f5` with a soft top-to-bottom gradient to `#e3e8ef` | `#0d1117` → `#0a0d12` |
| `--glass` (card) | `rgb(255 255 255 / 0.72)` + `backdrop-filter: blur(20px) saturate(1.4)` | `rgb(22 27 34 / 0.72)` + same blur |
| `--glass-solid` (no backdrop-filter support) | `#ffffff` | `#161b22` |
| `--text` | `#111827` | `#e6edf3` |
| `--muted` | `#6b7280` | `#9aa4b2` |
| `--ok` (green, the image's accent) | `#16a34a` | `#3fb950` |
| `--warn` (amber) | `#d97706` | `#e3a008` |
| `--fail` (red) | `#dc2626` | `#f85149` |
| `--chip-ok-bg` etc. | the status colour at 12% alpha | 18% alpha |

- **Radius**: cards `16px`. Shapes nested inside a card with an even inset use **outer = inner + padding** (e.g. a 6px inset inside a 16px card → `10px` inner radius). Pills `999px`.
- **Elevation**: no hard 1px grey borders on cards. Use a layered shadow
  `0 1px 2px rgb(0 0 0 / 0.04), 0 8px 24px rgb(0 0 0 / 0.06)` plus `border: 1px solid transparent` (so forced-colors mode still draws an edge). In dark mode, use a `1px rgb(255 255 255 / 0.06)` inner ring in place of the shadow.
- **Inputs** keep a visible border (≥ 3:1 contrast).
- **Type scale**: card title 13px/600; labels 11–12px uppercase-free muted; key numbers 22–28px/600 with `font-variant-numeric: tabular-nums` (the values change at 2 Hz and must not jitter).
- **Status chips** follow the image's "Weak Signal" / "Strong Signal" style: a tinted background, coloured text and an icon. **Each state also carries a word** (OK / LOW / CRITICAL, Locked: person), so colour is never the only cue.

## 3. Real data only (the user decided this)

- Never draw a battery % bar. Power shows **volts + a level chip** (ok/low/critical).
- If a value is missing or stale, show `—` and "not measured" / "no data"; never a placeholder number.
- Arm angles are **commanded** values: label them "commanded", not "measured".
- Data older than ~2 s: dim the card and show "stale · Xs". When the feed is offline, the hero says so; it must not keep showing a frozen frame as if live.

## 4. Motion (feed updates at 2 Hz = high frequency → almost none)

- Live values (volts, temp, cm, heading, countdown, boxes): **no animation**, update instantly.
- Detection boxes: no fade or slide; they snap to their new place.
- Buttons: press `scale: 0.96`, `150ms`, `cubic-bezier(0.23, 1, 0.32, 1)`; disabled buttons never scale.
- Ring gauge (if used): `stroke-dashoffset` transition `250ms` with the same curve. The value changes rarely.
- Connection-settings dialog: opacity + `scale(0.96→1)`, `200ms` ease-out, centred.
- Hover styles only inside `@media (hover: hover) and (pointer: fine)`.
- Every transform behind `@media (prefers-reduced-motion: no-preference)`; under reduced motion use an opacity change only.
- `transition-property` names the exact properties; never `all`. No keyframes on anything toggled.
- STOP: **no animation delay at all**. The request goes out on pointerdown/click immediately; the visual press is decoration.

## 5. Icons

- Inline SVG `<symbol>` sprite, `stroke="currentColor"`, 1.75px stroke at 13px text. Use one icon style everywhere.
- Needed: robot, signal/link, bolt (power), thermometer, eye (PIR), lock, ruler (ultrasonic), compass (heading), light, play/stop, camera, check/x.

## 6. Robot pose card

- Leave a slot for the user's robot drawing (coming from another agent). For now: 5 rows (base, shoulder, upper, wrist, claw), each with the angle + a thin bar 0–180°, labelled "commanded", plus an "arrived / moving" chip.

## 7. States added by the spec (2026-12-08)

**PIR OFF banner** (spec §6)
- A full-width red bar directly under the top bar, on every screen, above the strip. It never covers STOP and never scrolls away (`position: sticky`).
- Text: `PIR OFF · m:ss left`, tabular numbers, with the time taken straight from `pir_off_left_s` (no browser timer, no animation on the digits). Right side: a "Turn PIR back on" button (white on red, one click, no confirm).
- Appears instantly with no slide-in: it's a safety state, and it must not look like a notification.

**Hold-to-confirm (PIR off)**
- Centred dialog: risk text, then a button "Hold to turn PIR off".
- While held: a fill grows across the button with `transform: scaleX(0→1)`, `transform-origin: left`, **2 s linear**. On early release it drains back over `200ms` with `cubic-bezier(0.23, 1, 0.32, 1)` (a transition, so it reverses from the current point). The command is sent only when the 2 s complete.
- Reduced motion: the same timing, but shown as a count of text ("Hold… 2", "1") with no moving fill.
- Keyboard: holding Space/Enter works the same way.

**STOP**
- Always enabled, red, the largest button on the page, with an icon and the word "STOP".
- On failure: a red bar in the same place as the PIR banner, saying "STOP not delivered: <reason>" and "Try again". It stays until a STOP succeeds. Never a toast that fades away.

**Commands without a token**
- Start cleaning / PIR off / Run detection are disabled, and a muted line under them says "Commands locked: no token for robot1". Don't just grey the buttons out with no reason.

**Mission states**
- Chip per state: `idle` (neutral), `running` (green), `paused` (amber, reason shown: "Paused: person"), `ended` (neutral + `end_reason` word).
- Phase list: a row of 3 steps; the current one is bold with a dot, and a phase that isn't built gets a muted dashed chip "not built".

**Past missions drawer**
- Right-side drawer, 420px (full width on mobile), `transform: translateX(100%→0)`, `300ms`, `cubic-bezier(0.32, 0.72, 0, 1)`. It exits the same way, with `overscroll-behavior: contain` on its scroll area. Reduced motion: opacity only.
- Rows: start time, duration, end reason chip, items found/approached, min volts. Events list below the rows in a monospace font.

**Stale / offline** (spec §5: stale after 2 s, offline after 5 s)
- Stale: cards at `opacity: 0.6`, and the Robot card chip says "stale · 3s". Offline: the rail dot turns grey, the chip says "offline", every value shows "—", and the hero shows "Video offline" over a blank frame (never a frozen frame).

## 9. Round 2: closer to the reference, richer (2026-12-08)

The user asked for "a little more like the reference … looks rather simple". Reference image:
`C:\Users\drago\AppData\Local\Temp\claude\104308877272c5a9\99f6cdc5-4c83-4fe6-be59-23d7bc0ecec6\images\1.png`.
In priority order. Real data only still applies to every item.

### P1. Top strip restructured to the reference's 4 cards

| Reference card | Ours | Content |
| --- | --- | --- |
| Robot tab card ("Unitree G1") | **Robot** | name, signal badge, illustration slot, ESP32 line, "SSH" pill |
| Battery & Performance Status | **Power & Performance**, one *performance row* per robot (fleet-shaped) | see P2 |
| Fleet Summary ring | **Mission** ring | see P3 |
| Live Location | **Explorer map** | see P5 |

Safety (PIR, lock) moves into the performance row's alert line + the Mission card. The rows don't disappear.

### P2. Performance row (the reference's most recognisable element)

A tray inside the card: `background: var(--tray)`, radius `12px`, padding `10px 12px`, grid `44px 1fr auto auto`, gap `12px`.
1. **Thumbnail** 44×44, radius `10px`, `var(--tray-strong)` background, robot icon 24px (the drawing replaces it later).
2. **Text column**: name 14px/650; the line under it is mission words, muted 12px ("Exploring" / "Approaching bottle" / "Idle"); **alert line** 12px with an icon:
   red `Locked: person` / amber `Throttled: undervoltage now` / amber `Power LOW` / muted `No alerts`. Show the worst one only; the others stay in their cards.
3. **Vertical volts gauge** (in place of the battery bar; it is NOT a battery): a 28×52 tray, radius `8px`, 3px inner padding, fill radius `5px` growing from the bottom.
   Fill = clamp((V − 4.60) / (5.25 − 4.60)), colour by `power.level`. Tick lines at **4.90 V (low)** and **4.75 V (critical)**. These are the `warn_volts`/`critical_volts` defaults in `pi/robot/power.py`; put them in the feed as `power.low_v` / `power.critical_v` so the ticks follow the robot's real config. Label under it: `5.05 V`, 11px tabular. `title`/aria: "Pi 5 V input: 5.05 V (OK)".
4. **CPU temp**: `58 °C` at 20px/650 tabular, then an icon + word under it: < 70 "Normal" (muted), 70–79 "Warm" (amber), ≥ 80 "Hot · throttles" (red). The Pi 5 throttles at 80 °C.
No animation on the fill (2 Hz data): it updates instantly.

### P3. Mission ring (the "Fleet Summary" look, real values)

- SVG ring 112px, stroke `9px`, round caps, track `var(--track)`. Arc = `items_approached / items_found` (empty ring when 0 found).
- Centre: `1/2` at 28px/650 tabular; caption under it `ITEMS APPROACHED` (micro caps, below).
- Legend beside the ring, with 8px dots: ● Found 2 · ● Approached 1 · ● Interruptions 0 · ⏱ 0:56.
- Phase chips + Start/End/PIR-off buttons stay under it. Raise the strip's min-height to `228px` if needed.
- Arc transition: `stroke-dashoffset 250ms var(--ease-out)`, only under `prefers-reduced-motion: no-preference` (it changes rarely).

### P4. Robot card ("Unitree G1" style)

- Name 15px/700. Under it, the **signal badge**: 3 bars + word, from the panel↔robot feed health:
  live → 3 green bars "Live"; stale → 1 amber bar "Stale · 3s"; offline → 0 bars, red "Offline". (This is link health, not radio RSSI: don't call it "signal strength".)
- **Illustration slot**: 96×96, radius `14px`, a soft vertical gradient `var(--tray)` → transparent, robot icon at 40px, `opacity 0.8`. The user's drawing goes here later.
- Lines: `ESP32 · 0.2 ms`, `Up 4 min`, `fw robot_body …` (12px muted).
- Bottom: a small pill button "SSH settings" (gear icon), like the reference's "Connect to STARLINK" pill: height 28px, radius 999px, 12px/600, `var(--tray-strong)`.
- **Selected-tab look**: the card for the selected robot has `var(--glass-strong)`, and the rail tile of the same robot gets a 3px left accent bar in `var(--text)`.

### P5. Map card

- Header: title + muted subtitle "path · obstacles · heading", and on the right a ghost icon button "Expand" that opens the map in a large dialog (a real feature; same drawing code).
- Drawing: under the path, a **covered-area halo** (the same path, 16px wide, `--map-path` at 12% alpha, round joins); the path itself 2.5px with round caps. Obstacles: 2.5px dots, `--muted`. Robot: 10px circle with a 2px `var(--glass-solid)` ring and a heading wedge (40°, 28px long, `--ok` at 20% alpha). Grid at 50 cm, `--track` at 60%.

### P6. Page scene + card treatment

- **Background** (no photo, no fake scene): the base gradient + two soft radial highlights + a faint floor grid that echoes the reference's tiled floor:
  ```css
  html {
    background:
      radial-gradient(1200px 600px at 15% -10%, rgb(255 255 255 / 0.9), transparent 60%),
      radial-gradient(900px 500px at 100% 0%, rgb(186 230 253 / 0.35), transparent 60%),
      linear-gradient(rgb(15 23 42 / 0.035) 1px, transparent 1px) 0 0 / 48px 48px,
      linear-gradient(90deg, rgb(15 23 42 / 0.035) 1px, transparent 1px) 0 0 / 48px 48px,
      linear-gradient(180deg, var(--bg), var(--bg-2));
    background-attachment: fixed;
  }
  ```
  Dark: the same shapes, with highlights `rgb(56 189 248 / 0.08)`, and grid `rgb(255 255 255 / 0.03)`.
- **Glass**: light `--glass: rgb(255 255 255 / 0.66)`, `backdrop-filter: blur(24px) saturate(1.6)`; edge `border: 1px solid rgb(255 255 255 / 0.7)` (replaces the transparent border; forced-colors still draws it); shadow
  `inset 0 1px 0 rgb(255 255 255 / 0.8), 0 1px 2px rgb(15 23 42 / 0.04), 0 12px 32px -8px rgb(15 23 42 / 0.12)`.
  Dark: border `rgb(255 255 255 / 0.06)`, shadow `inset 0 1px 0 rgb(255 255 255 / 0.04), 0 12px 32px -8px rgb(0 0 0 / 0.5)`.
- New tokens: `--tray` (light `rgb(241 245 249 / 0.8)`, dark `rgb(255 255 255 / 0.04)`), `--tray-strong` (light `#e2e8f0`, dark `rgb(255 255 255 / 0.08)`), `--glass-strong` (light `rgb(255 255 255 / 0.9)`, dark `rgb(30 36 45 / 0.9)`).
- Radii: cards stay `16px`; trays `12px` with `10px` padding; thumbnails `10px`.

### P7. Hero HUD

- On desktop, the dark side bands of `.video-band` hold the stat tiles (they are empty today): left band = distance + heading, right band = people + items + fps. Each tile is glass-on-dark: `rgb(255 255 255 / 0.06)`, radius `10px`, padding `8px 10px`, a 22px/650 tabular number with a 10.5px micro-caps caption (`DISTANCE`, `HEADING` …). They never sit over the 4:3 picture. Below ~1000px (no side bands), the tiles become a row under the video.
- Top-left inside the band (not over the picture): `● LIVE` at 11px/700 in `--ok`, or `OFFLINE` in muted.

### P8. Typography + density

- Card head: title 13px/600 + optional subtitle 11px muted on the next line; the right side holds at most one action (e.g. "History" on Mission opens the drawer; "Expand" on Map).
- Micro caps (`.caps`): 10.5px/600, `text-transform: uppercase`, `letter-spacing: 0.06em`, muted.
- Big numbers: 28px/650, `letter-spacing: -0.02em`, tabular.
- Card padding `14px`, inner gaps `10px`, grid gaps `14px`. No web fonts (the laptop is offline on the hotspot): keep the `system-ui` stack, which uses Segoe UI Variable on Windows 11.

### P9. Theme switch ("black and white mode")

The Interviewer agent is asking the user what this means. Either way:
- A segmented control in the topbar: `Auto · Light · Dark` (+ `Mono` if the user wants a monochrome theme). It sets `data-theme` on `<html>` and saves it to localStorage. A tiny inline script in `<head>` sets it before first paint (no flash). Move the dark tokens from the media query into `:root[data-theme="dark"]` + `@media (prefers-color-scheme: dark) { :root:not([data-theme]) … }`.
- **Suppress transitions on switch**: add `.no-transitions * { transition: none !important }`, force a reflow (`getComputedStyle(document.body).opacity`), then remove the class after `requestAnimationFrame`.
- **Mono theme** (if chosen): greys only, with status shown by weight and fill, not hue: ok = outline chip; warn = grey fill (`#d4d4d4` / text `#171717`); fail = solid black chip with white text (inverted in dark). The words already carry the meaning. **STOP, the PIR OFF banner and the STOP-failure bar stay red in every theme**: they are safety signals.

### P9 decided (user, 2026-12-08)

"Black and white mode" = a **light/dark switch**: `Auto · Light · Dark`. No Mono theme.

### P10. Accent layer: "more colourful, futurism and tech" (user, 2026-12-08)

Proposed by the Interviewer agent, approved with these rules:
- Tokens: `--accent` (light `#0891b2`, dark `#22d3ee`), `--accent-2` (light `#7c3aed`, dark `#a78bfa`), `--accent-glow` (the accent at 25–35% alpha). Plus `--accent-text` (light `#0e7490`, dark `#22d3ee`) for any **text** in the accent colour: `#0891b2` on white is only 3.7:1.
- **Primary button** gradient: `#0e7490 → #6d28d9` with white text **in both themes** (≥ 5:1). The bright dark-theme cyan with white text would be ~1.9:1.
- The accent is decoration and wayfinding only, and **never means a status**. Green/amber/red keep their words. STOP, the PIR banner and the STOP-fail bar stay red.
- Glow: static only (`filter: drop-shadow(0 0 6px var(--accent-glow))` on the ring arc in dark). **No infinite animations**: no pulsing, breathing, scanlines or shimmer. This page stays open for hours next to a robot, and motion must mean "something changed".
- The HUD corner brackets sit in the dark band **just outside** the 4:3 picture (offset 4px), never over the image.
- HUD numbers: `"Cascadia Mono", ui-monospace, Consolas, monospace`, tabular.

### Contrast fix (round 2 review)

Light-mode status **text** needs its own darker tokens (small text needs 4.5:1): `--ok-text` light `#15803d` (dark = `--ok`), `--warn-text` light `#b45309` (dark = `--warn`). Chips and alert lines use these; dots, bars and gauge fills keep `--ok` / `--warn`. `--fail` `#dc2626` already passes (4.8:1).
The hero picture keeps `min(56vh, 504px)` height at desktop; HUD tiles use only the leftover side bands.

### Not doing (and why)

- No photo/3D scene behind the cards: it would be fake, and the camera is the real scene.
- No battery % or battery icon anywhere: the volts gauge is labelled as the Pi input.
- No temperature for motors, no "signal strength" dBm: not measured.

## 11. 3D robot model as the page background (user, 2026-12-08)

The user supplied `Mecanum Arm Rover 3D.html` (three.js r128, built from photos of the real robot) and asked for it "like a library background": a reusable module, drawn as the scene behind the cards, like the 3D scene in the reference image.

**Packaging ("library")**
- Copy the original to `panel/static/robot3d/standalone.html` unchanged, for reference.
- Extract the scene builder into `panel/static/robot3d/robot3d.js`: `createRobotScene(canvas, {interactive, theme}) → {render(), setTheme(t), resize(), dispose()}`. No DOM lookups inside; the page passes the canvas.
- **Vendor three.js locally** (`panel/static/vendor/three-r128/`: `three.min.js`, `OrbitControls.js`, `RoundedBoxGeometry.js`, `RoomEnvironment.js` + the MIT `LICENSE`). **No CDN and no Google Fonts.** The laptop is offline on the hotspot, and the original page needs both.

**Background placement**
- One `<canvas id="scene" aria-hidden="true">`, `position: fixed; inset: 0; z-index: -1; pointer-events: none`, behind `.app`. Transparent clear colour (`alpha: true`), so the page gradient + grid stay visible.
- Frame the camera so the robot sits in the **lower right** of the viewport (roughly the right 45%, bottom 60%), 3/4 view (the original `iso` angle). It shows in the gaps, below the strip and softly through the glass. It's never centred behind the camera hero, so the video band (opaque `#0b0d10`) covers it there anyway.
- Floor: drop the stone-tile texture. Use a circular floor that fades to transparent at the edge (radial alpha), so it melts into the page background. Keep the soft contact shadow; that's what makes it read as a "scene".
- Theme: light uses the original lighting at exposure `0.9`. Dark uses exposure `0.7` plus a cyan rim light (`#22d3ee`, intensity `0.6`, from behind-left) to match the accent. Kit yellow wheels stay yellow: that's the real robot.

**Motion + cost** (this page runs for hours next to the MJPEG stream)
- **No turntable auto-rotate and no render loop in the background.** Render **on demand only**: once at load, then on resize, theme change and `devicePixelRatio` change. That's zero GPU work while idle. This follows the "no infinite animation" rule (P10).
- Background quality: `setPixelRatio(1)`, shadow map `1024`. Pause nothing, because nothing runs.
- If WebGL fails or `robot3d.js` throws: remove the canvas and keep the plain gradient. Never show an error in the background.
- Check: video fps and AI fps are the same with and without the scene (as in spec §9). Page load adds < 1 s on the laptop.

**Interactive view (optional, the place for orbiting)**
- The Robot card's illustration slot shows a "View 3D" button that opens a large dialog with the same library at `interactive: true`: orbit/zoom, the view buttons (3/4, Front, Side, Back, Top), damping on, and a render loop **only while the dialog is open** (stopped on close). The camera moves between views over `600ms` ease-out (the original's cubic). Reduced motion: jump without the move. A STOP button sits in the dialog like the others.

**Honesty**
- The model's arm is a fixed "reaching forward" pose, and its joints are not separate parts. So the background is **decoration**: no label claims it shows the live pose. The pose card keeps its angle bars.
- Later (not now): rig the arm as a joint hierarchy (base → shoulder → upper → wrist → claw) so the pose card can show the commanded angles in 3D. That's its own step, with its own review.

### §11 revised after the first build (2026-12-08)

Measured: building the WebGL scene is one 0.4–2.4 s main-thread task, and STOP can't respond during it. At 1280 the cards cover the background robot, so only fragments show. Decisions:
- **No live WebGL on the page.** The background canvas is removed. `robot3d.js` makes **pre-rendered transparent PNGs** in a one-off render step (headless Edge), committed under `panel/static/robot3d/renders/`: `robot-{light,dark}.png` (3/4 view, about 1200×800, soft contact shadow) and `robot-thumb-{light,dark}.png` (a 3/4 crop, 128×128). Keep each PNG ≤ 300 KB.
- **Where the robot shows** (the reference uses robot pictures in exactly these places):
  1. Robot card illustration slot → `robot-*.png`, slot height `160px` at desktop (`object-fit: contain`), with a micro-caps caption `3D MODEL` in the bottom-left so it isn't read as the live pose. The "View 3D" button stays.
  2. Performance-row thumbnail (44px) and rail tile → `robot-thumb-*.png` in place of the generic robot icon.
  - Theme swap: the image source changes with the theme token (no flash: set it in the same pass as `data-theme`).
- **"View 3D" dialog** is the only place WebGL runs, and only when the robot is not driving: the interactive build is allowed only when `mission.state` is `idle` or `ended` (or the feed is offline). While a mission runs, the dialog shows the still render and the line "Interactive 3D is available when no mission is running (loading it pauses the page for a moment)." The page's STOP must never wait behind a 2 s build while the robot moves.
- When the dialog closes: `stop()` + `dispose()` (free the GPU memory).

## 12. 3D arm follows the commanded angles (user, 2026-12-09)

**Load on the robot: none.** All of this runs in the laptop browser. The feed already carries `arm.angles` at 2 Hz. One backend addition: `arm.move_ms`, the duration of the current move, computed on the Pi with the ESP32's own formula (below). That's a few bytes.

**Rig** (`robot3d.js`)
- Rebuild the arm as a joint hierarchy, with the geometry otherwise unchanged: `baseYaw` (turntable, axis Y at 5.8, ·, 0) → `shoulder` (pivot P0, axis Z) → `upper`/elbow (pivot P1, axis Z) → `wrist` (pivot P2, axis Z, the claw group) → `claw` (the two finger groups mirror each other about the claw's centre).
- The drive link, rungs, servos and wires that ride on a link become children of that link. Loose wires to the arm may stay fixed (decoration).
- API: `setArm({base, shoulder, upper, wrist, claw})`, in servo degrees.

**Calibration: measured, never guessed** (the same rule as for pins)
- `panel/static/robot3d/arm-calibration.json`: per joint `{deg_at_model_zero, sign, min, max}`, plus the claw's open/closed angles.
- Fill it by matching the model to **photos of the real arm** in two known poses: `rest` (`ARM_REST` = 90/90/90/90/90) and `park` (from `pi/robot/arm_poses.py`), with the side view in both. The robot session takes the photos (memory rule: self-check, photo yourself) with the arm off the floor and the PIR handled as usual.
- Until the calibration file exists, the dialog stays on today's fixed pose with the subtitle as it is now. Never show an uncalibrated live arm.

- **Revised (Interviewer findings):** a third **probe pose** that moves every joint by a different known amount (proposed `[130,60,60,130,50]`). It must first be checked to be safe: inside the ESP32's joint clamps and `arm_poses.py` limits, no contact with the deck, webcam stand or Pi stack, sent slowly (`ms` ≥ 3000), then parked. The wrist **rolls** the claw (axis along the forearm), so the calibration holds an axis per joint. Its slight coupling to the claw opening is ignored and noted as a known small error. The photos come from the **user's phone** (the robot's cameras can't see the arm): side view level with the arm, ~1 m away, plain background, square-on; plus one top view for the base.
- The feed reports the **commanded target + `move_ms` when the ARM command is sent** (not only at ARMDONE), so the 3D arm moves with the real one. A new command mid-move tweens from the current shown position (as the ESP32 does with `startDeg = nowDeg`). If ARMDONE reports angles different from the target (frozen), snap to them.

**Motion: copy the ESP32's real move**, so the 3D arm moves the way the real one does
- `esp32/robot_body/arm.cpp`: duration = `max(requested_ms, biggest_joint_change / 60 °/s × 1000 × 1.6)`, eased `0.5 − 0.5·cos(π·t)`. The browser uses the same curve and duration (`arm.move_ms`) from the last shown angles to the new ones. **Not** an invented UI curve: here it represents the real servo motion.
- `arm.moving` false and the angles changed → that's an `ARMDONE` (e.g. frozen by `ARMSTOP` / the lock): **snap** to it, no tween.
- Under reduced motion: snap always.
- Render only while a tween or an orbit runs; idle = no frames.

**Where it shows**
- Only in the "View 3D" dialog (the only WebGL). The subtitle becomes "Arm: commanded angles, the servos don't report back", with the arm chip (`moving` / `arrived`) beside it.
- **Keep-warm:** once the scene has been built (always while not running, per §11 revised), keep it alive when the dialog closes (`stop()` only, no `dispose()`). A later open, even during a mission, is then instant and shows the live arm. A first open during a mission still shows the still + note.
- The card picture and the thumbnails stay as the fixed render. The pose card keeps its bars.

## 10. Review checklist (Design agent checks these before it's called done)

- [ ] Layout matches section 1; STOP always visible; hero not covered.
- [ ] Tokens from section 2 only; light + dark both checked.
- [ ] No fake numbers, no battery %, stale/offline states shown.
- [ ] Motion rules in section 4 (no `transition: all`, reduced-motion gate, hover gate).
- [ ] `textContent` (never `innerHTML`) for anything from the robot.
- [ ] Still a plain Flask template + static files; no build step.
- [ ] Section 7 states present: PIR banner, hold-to-confirm, STOP failure bar, token-locked line, stale/offline.
