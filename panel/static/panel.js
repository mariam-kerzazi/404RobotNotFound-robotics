// panel.js: the live robot monitor (spec .plans/robot-monitor-spec.md, look .plans/robot-monitor-design.md).
//
// The page talks only to panel.py. The live feed comes in as Server-Sent Events:
//   state   every 0.5 s   all cards
//   vision  ~10 per s     detection boxes over the video
//   event   as it happens past-missions drawer
//   online  from the panel when the robot comes or goes
// Everything from the robot is written with textContent, never innerHTML.

"use strict";

const STALE_MS = 2000;      // no state message for this long = stale
const OFFLINE_MS = 5000;    // ... and this long = offline
const BOX_MAX_AGE_MS = 600; // boxes older than this are hidden (they'd sit in the wrong place)
const JOINTS = ["base", "shoulder", "upper", "wrist", "claw"];

const $ = (id) => document.getElementById(id);
const DASH = "—";

// Every API call sends the X-Robot-Panel header (see require_panel_header in panel.py).
async function api(method, path, body) {
  const response = await fetch(path, {
    method,
    headers: { "Content-Type": "application/json", "X-Robot-Panel": "1" },
    body: body ? JSON.stringify(body) : undefined,
  });
  const data = await response.json().catch(() => ({ ok: false, error: `HTTP ${response.status}` }));
  if (!data.ok) {
    const err = new Error(data.error || "request failed");
    err.noToken = Boolean(data.no_token);
    throw err;
  }
  return data;
}

async function busy(button, label, work) {
  const original = button.textContent;
  button.disabled = true;
  button.textContent = label;
  try { return await work(); } finally { button.disabled = false; button.textContent = original; }
}

function setChip(el, kind, text) {
  el.className = `chip chip-${kind}`;
  el.textContent = text;
}

function setMsg(el, kind, text) {
  el.className = `small msg ${kind}`;
  el.textContent = text;
}

const fmt = {
  num: (v, digits = 0, unit = "") => (v === null || v === undefined ? DASH : `${Number(v).toFixed(digits)}${unit}`),
  clock(s) {
    if (s === null || s === undefined) return DASH;
    const h = Math.floor(s / 3600), m = Math.floor((s % 3600) / 60), sec = Math.floor(s % 60);
    const mm = String(m).padStart(2, "0"), ss = String(sec).padStart(2, "0");
    return h ? `${h}:${mm}:${ss}` : `${m}:${ss}`;
  },
  uptime(s) {
    if (s === null || s === undefined) return DASH;
    if (s < 60) return `${s} s`;
    if (s < 3600) return `${Math.floor(s / 60)} min`;
    return `${Math.floor(s / 3600)} h ${Math.floor((s % 3600) / 60)} min`;
  },
  time: (t) => new Date(t * 1000).toLocaleTimeString([], { hour: "2-digit", minute: "2-digit", second: "2-digit" }),
  date: (t) => new Date(t * 1000).toLocaleString([], { month: "short", day: "numeric", hour: "2-digit", minute: "2-digit" }),
};

// ===================================================================== robots + feed

const live = {
  robots: [],
  name: null,
  hasToken: false,
  source: null,
  state: null,        // last state message
  stateAt: 0,         // performance.now() when it arrived
  online: null,       // from the panel relay
  connectAt: 0,       // when this robot's feed was opened
  vision: null,
  visionAt: 0,
  mapSeq: null,
  map: null,
};

async function loadRobots() {
  try {
    const data = await api("GET", "/api/robots");
    live.robots = data.robots;
    $("fake-chip").hidden = !data.fake;
  } catch (e) {
    setChip($("feed-chip"), "fail", `panel error: ${e.message}`);
    return;
  }
  let wanted = null;
  try { wanted = localStorage.getItem("robot"); } catch (e) { /* storage blocked */ }
  const first = live.robots.find((r) => r.name === wanted) || live.robots[0];
  renderRail();
  if (first) selectRobot(first.name);
  else setChip($("feed-chip"), "neutral", "no robots in panel/robots.yaml");
}

function renderRail() {
  const ul = $("rail");
  ul.replaceChildren();
  for (const r of live.robots) {
    const li = document.createElement("li");
    const b = document.createElement("button");
    b.type = "button";
    b.className = "rail-tile";
    b.dataset.robot = r.name;
    b.title = `${r.name} (${r.host})`;
    b.setAttribute("aria-current", String(r.name === live.name));
    b.innerHTML = '<img class="robot-img" data-robot-img="thumb-" alt=""><span class="rail-dot"></span><span class="label"></span>';
    setRobotImages(b);
    b.querySelector(".label").textContent = r.name;   // the name itself via textContent
    b.addEventListener("click", () => selectRobot(r.name));
    li.append(b);
    ul.append(li);
  }
}

function selectRobot(name) {
  const robot = live.robots.find((r) => r.name === name);
  if (!robot) return;
  try { localStorage.setItem("robot", name); } catch (e) { /* ignore */ }
  if (live.source) live.source.close();
  Object.assign(live, { name, hasToken: robot.has_token, state: null, stateAt: 0, online: null,
                        connectAt: performance.now(), vision: null, visionAt: 0, mapSeq: null, map: null });
  $("robot-name").textContent = name;
  $("robot-card-name").textContent = name;
  $("perf-name").textContent = name;
  for (const b of document.querySelectorAll(".rail-tile")) b.setAttribute("aria-current", String(b.dataset.robot === name));
  showTokenState();
  render(null);
  stopVideo();

  const src = new EventSource(`/api/robots/${encodeURIComponent(name)}/feed`);
  live.source = src;
  src.addEventListener("state", (e) => {
    live.state = JSON.parse(e.data);
    live.stateAt = performance.now();
    live.online = true;
    render(live.state);
    tickHealth();
  });
  src.addEventListener("vision", (e) => {
    live.vision = JSON.parse(e.data);
    live.visionAt = performance.now();
    drawBoxes();
  });
  src.addEventListener("event", (e) => {
    if ($("drawer").classList.contains("open")) addEvent(JSON.parse(e.data), true);
  });
  src.addEventListener("online", (e) => {
    const msg = JSON.parse(e.data);
    live.online = msg.online;
    if (!msg.online) { live.state = null; render(null); }
    tickHealth(msg.error);
  });
}

// Live / stale / offline, checked 4 times a second.
let lastHealth = "";
function tickHealth(error) {
  const now = performance.now();
  const age = live.stateAt ? now - live.stateAt : Infinity;
  const connecting = !live.stateAt && live.online === null && now - live.connectAt < OFFLINE_MS;
  let health;
  if (connecting) health = "connecting";
  else if (live.online === false || age > OFFLINE_MS) health = "offline";
  else if (age > STALE_MS) health = "stale";
  else health = "live";

  const chip = $("feed-chip");
  if (health === "live") setChip(chip, "ok", "live");
  else if (health === "stale") setChip(chip, "warn", `stale · ${Math.floor(age / 1000)}s`);
  else if (health === "connecting") setChip(chip, "neutral", "connecting…");
  else setChip(chip, "fail", "offline");
  if (error) chip.title = error;

  // Robot card badge: panel↔robot link health (not radio signal strength).
  const signal = $("signal");
  const [bars, kind, word] = health === "live" ? [3, "ok", "Live"]
    : health === "stale" ? [1, "warn", `Stale · ${Math.floor(age / 1000)}s`]
    : health === "connecting" ? [0, "", "Connecting…"] : [0, "fail", "Offline"];
  signal.dataset.bars = String(bars);
  signal.className = `signal ${kind}`;
  $("signal-text").textContent = word;
  const tag = $("live-tag");
  tag.textContent = health === "live" ? "LIVE" : health === "stale" ? "STALE" : "OFFLINE";
  tag.classList.toggle("on", health === "live");

  $("content").classList.toggle("stale", health === "stale");
  if (health === "offline" && lastHealth !== "offline") { render(null); stopVideo(); }
  if (health === "live" && !$("video").getAttribute("src")) startVideo();
  lastHealth = health;
  updateRailDot(health);
  if (live.visionAt && performance.now() - live.visionAt > BOX_MAX_AGE_MS) $("boxes").replaceChildren();
}
setInterval(() => tickHealth(), 250);

function updateRailDot(health) {
  const tile = document.querySelector(`.rail-tile[data-robot="${CSS.escape(live.name || "")}"] .rail-dot`);
  if (!tile) return;
  let cls = "";
  if (health === "live") {
    const level = live.state?.power?.level;
    cls = level === "critical" ? "fail" : level === "low" ? "warn" : "ok";
  }
  tile.className = `rail-dot ${cls}`;
}

// ===================================================================== render one state message

function render(s) {
  const link = s?.link ?? {};
  const mission = s?.mission ?? {};
  const safety = s?.safety ?? {};
  const power = s?.power ?? {};
  const sensors = s?.sensors ?? {};
  const vision = s?.vision ?? {};
  const arm = s?.arm ?? {};
  const lights = s?.lights ?? {};

  // Robot card
  $("link-text").textContent = link.esp32 === true ? `OK · ${fmt.num(link.ping_ms, 1, " ms")}`
    : link.esp32 === false ? "not answering" : DASH;
  $("fw").textContent = link.esp32_version ?? DASH;
  $("version").textContent = s?.version ?? DASH;
  $("uptime").textContent = fmt.uptime(s?.uptime_s);

  renderMission(s ? mission : null, safety);
  renderSafety(s ? safety : null);
  renderPerformance(s, power, mission, safety, link);

  // Hero HUD
  $("dist").textContent = sensors.distance_cm == null ? DASH
    : sensors.distance_cm < 0 ? "no echo" : `${sensors.distance_cm} cm`;
  $("heading").textContent = fmt.num(sensors.heading_deg, 0, "°");
  $("people-n").textContent = vision.people_now ?? DASH;
  $("people-n").classList.toggle("alert", vision.people_now > 0);
  $("items-n").textContent = vision.items_now ?? DASH;
  $("fps").textContent = `${fmt.num(vision.video_fps, 0)} · ${fmt.num(vision.ai_fps, 0)}`;

  // Map: refetch only when seq changes; redraw for the pose
  const map = s?.map ?? null;
  $("map-empty").hidden = Boolean(map);
  if (map && map.seq !== live.mapSeq) {
    live.mapSeq = map.seq;
    fetchMap();
  }
  drawMaps();

  // Robot pose (commanded angles)
  const angles = arm.angles;
  const ul = $("joints");
  if (ul.children.length !== JOINTS.length) {
    ul.replaceChildren(...JOINTS.map((j) => {
      const li = document.createElement("li");
      li.className = "joint";
      li.innerHTML = '<span class="name"></span><div class="meter"><span></span></div><span class="val"></span>';
      li.querySelector(".name").textContent = j;
      return li;
    }));
  }
  JOINTS.forEach((j, i) => {
    const li = ul.children[i];
    const v = angles ? angles[j] : null;
    li.querySelector(".val").textContent = v == null ? DASH : `${v}°`;
    li.querySelector(".meter > span").style.width = v == null ? "0" : `${(v / 180) * 100}%`;
  });
  $("pose-name").textContent = arm.pose ? `pose: ${arm.pose}` : angles ? "pose: (custom)" : DASH;
  for (const id of ["arm-chip", "robot3d-chip"]) {
    if (arm.moving === true) setChip($(id), "warn", "moving");
    else if (arm.moving === false) setChip($(id), "ok", "arrived");
    else setChip($(id), "neutral", DASH);
  }
  follow3dArm(arm);

  // Lights: PWM levels 0..max
  const max = lights.max || 255;
  for (const [key, text, bar] of [["strip", "strip-text", "strip-bar"], ["arm", "armlight-text", "armlight-bar"]]) {
    const v = lights[key];
    $(text).textContent = v == null ? DASH : `${v > 0 ? "on" : "off"} · ${v}/${max}`;
    $(bar).style.width = v == null ? "0" : `${(v / max) * 100}%`;
  }
}

// The reference's performance row: mission words, the worst alert, a volts gauge (NOT a battery), CPU temp.
const GAUGE_MIN_V = 4.6, GAUGE_MAX_V = 5.25;
const gaugePct = (v) => Math.max(0, Math.min(1, (v - GAUGE_MIN_V) / (GAUGE_MAX_V - GAUGE_MIN_V))) * 100;

function missionWords(m) {
  if (!m || !m.state) return DASH;
  if (m.state === "paused") return `Paused: ${m.pause_reason || "unknown"}`;
  if (m.state === "running") {
    return { explore: "Exploring", approach: "Approaching item", sanitize: "Sanitizing" }[m.phase] || "Running";
  }
  if (m.state === "ended") return `Mission ended · ${m.end_reason || "?"}`;
  return "Idle";
}

function worstAlert(s, power, safety, link) {
  if (!s) return ["", DASH];
  if (safety.locked === true) return ["fail", `Locked: ${safety.lock_reason || "unknown"}`];
  if (link.esp32 === false) return ["fail", "ESP32 not answering"];
  if (power.level === "critical") return ["fail", "Power CRITICAL"];
  if (power.throttled_flags?.includes("undervoltage_now")) return ["warn", "Throttled: undervoltage now"];
  if (power.level === "low") return ["warn", "Power LOW"];
  if (safety.pir_lock_on === false) return ["warn", "PIR lock off (test)"];
  if (power.cpu_temp_c >= 80) return ["warn", "CPU hot: throttling"];
  return ["none", "No alerts"];
}

function renderPerformance(s, power, mission, safety, link) {
  $("perf-mission").textContent = s ? missionWords(mission) : DASH;
  const [kind, text] = worstAlert(s, power, safety, link);
  const alert = $("perf-alert");
  alert.className = `perf-alert ${kind}`;
  alert.querySelector("span").textContent = text;

  // Volts gauge: fill + ticks at the robot's own low/critical volts
  const v = power.volts;
  const levelKind = { ok: "ok", low: "warn", critical: "fail" }[power.level] || "";
  const fill = $("vg-fill");
  fill.className = `vg-fill ${levelKind}`;
  fill.style.height = v == null ? "0" : `calc((100% - 6px) * ${gaugePct(v) / 100})`;
  for (const [id, at] of [["vg-low", power.low_v], ["vg-crit", power.critical_v]]) {
    const tick = $(id);
    tick.style.display = at == null ? "none" : "block";
    if (at != null) tick.style.bottom = `calc(3px + (100% - 6px) * ${gaugePct(at) / 100})`;
  }
  const voltsText = v == null ? DASH : `${(Math.floor(v * 100) / 100).toFixed(2)} V`;
  $("volts").textContent = voltsText;
  $("vgauge").setAttribute("aria-label", v == null ? "Pi 5 V input: no data"
    : `Pi 5 V input: ${voltsText} (${power.level || "unknown"})`);

  const level = power.level;
  if (level === "ok") setChip($("power-chip"), "ok", "OK");
  else if (level === "low") setChip($("power-chip"), "warn", "LOW");
  else if (level === "critical") setChip($("power-chip"), "fail", "CRITICAL");
  else setChip($("power-chip"), "neutral", level === "unknown" ? "not measured" : DASH);
  renderBattery(power);
  const flags = power.throttled_flags;
  $("throttled").textContent = flags == null ? DASH : flags.length ? flags.join(", ").replaceAll("_", " ") : "none";

  // CPU temp: the Pi 5 throttles at 80 °C
  const t = power.cpu_temp_c;
  $("cpu-temp").textContent = t == null ? DASH : `${Math.round(t)}°C`;
  const word = $("temp-word");
  const [tk, tw] = t == null ? ["", DASH] : t >= 80 ? ["fail", "Hot · throttles"] : t >= 70 ? ["warn", "Warm"] : ["", "Normal"];
  word.className = `temp-word ${tk}`;
  word.querySelector("span").textContent = tw;
}

// Battery % from robot/battery.py: energy counted since the pack was marked full.
// "?" = counting, but no full-to-dead run measured yet (so no capacity to divide by).
function batteryText(p) {
  if (p.battery_wh_used == null) return p.pi_watts == null ? "not measured" : "? (not marked full)";
  const pct = p.battery_pct == null ? "?" : `${Math.round(p.battery_pct)}%`;
  const left = p.battery_minutes_left == null ? "" : ` · ~${p.battery_minutes_left} min left`;
  return `${pct}${left}`;
}

function renderBattery(p) {
  const el = $("battery");
  if (!el) return;            // a panel started before this row existed serves the old page
  el.textContent = batteryText(p);
  el.classList.toggle("muted", p.battery_pct == null);
  el.title = p.battery_wh_used == null ? "Run scripts/battery.py full on the Pi after putting in a charged pack"
    : `${p.battery_wh_used} Wh used` + (p.battery_capacity_wh == null ? ", capacity not learned yet"
      : ` of ${p.battery_capacity_wh} Wh (${p.battery_runs} run${p.battery_runs === 1 ? "" : "s"} measured)`)
    + (p.pi_watts == null ? "" : ` · Pi draws ${p.pi_watts} W`);
}

function renderMission(m, safety) {
  const chip = $("mission-chip");
  const arc = $("ring-arc");
  if (!m) {
    setChip(chip, "neutral", DASH);
    $("elapsed").textContent = DASH;
    $("phases").replaceChildren();
    for (const id of ["lg-found", "lg-approached", "lg-int", "ring-value"]) $(id).textContent = DASH;
    arc.setAttribute("stroke-dashoffset", "100");
  } else {
    // Ring: items approached out of items found (empty when none found)
    const found = m.items_found || 0, approached = m.items_approached || 0;
    arc.setAttribute("stroke-dashoffset", String(found ? 100 - (100 * Math.min(approached, found)) / found : 100));
    const ringText = m.state === "idle" ? DASH : `${approached}/${found}`;
    $("ring-value").textContent = ringText;
    $("ring-value").classList.toggle("long", ringText.length >= 5);   // "9/12" fits at 28px; "10/10" and longer shrink
    $("lg-found").textContent = m.state === "idle" ? DASH : found;
    $("lg-approached").textContent = m.state === "idle" ? DASH : approached;
    $("lg-int").textContent = m.state === "idle" ? DASH : m.interruptions;
    const state = m.state;
    if (state === "running") setChip(chip, "ok", "Running");
    else if (state === "paused") setChip(chip, "warn", `Paused: ${m.pause_reason || "unknown"}`);
    else if (state === "ended") setChip(chip, "neutral", `Ended · ${m.end_reason || "?"}`);
    else setChip(chip, "neutral", "Idle");
    $("elapsed").textContent = state === "idle" ? DASH : fmt.clock(m.elapsed_s);

    const phases = m.phases?.length ? m.phases
      : [{ name: "explore", built: true }, { name: "approach", built: true }, { name: "sanitize", built: false }];
    $("phases").replaceChildren(...phases.map((p) => {
      const li = document.createElement("li");
      li.textContent = p.built ? p.name : `${p.name} · not built`;
      if (!p.built) li.classList.add("not-built");
      if (p.name === m.phase && (state === "running" || state === "paused")) {
        li.classList.add("current");
        li.setAttribute("aria-current", "step");
      }
      return li;
    }));
  }
  const active = m && (m.state === "running" || m.state === "paused");
  const locked = safety?.locked !== false;   // unknown counts as locked
  $("mission-start").disabled = !live.hasToken || !m || active || locked;
  $("mission-stop").disabled = !live.hasToken || !active;
  $("mission-start").title = locked && m && !active ? "The robot is locked (or its lock state is unknown)" : "";
}

function renderSafety(sf) {
  const pir = sf?.pir;
  if (pir === 1) setChip($("pir-chip"), "warn", "Motion");
  else if (pir === 0) setChip($("pir-chip"), "ok", "Quiet");
  else if (pir === -1) setChip($("pir-chip"), "neutral", "Warming up");
  else setChip($("pir-chip"), "neutral", DASH);

  if (sf?.locked === true) setChip($("lock-chip"), "fail", `Locked: ${sf.lock_reason || "unknown"}`);
  else if (sf?.locked === false) setChip($("lock-chip"), "ok", "Not locked");
  else setChip($("lock-chip"), "neutral", `${DASH} no data`);

  // PIR OFF banner: the time comes straight from the robot, no browser timer.
  const off = sf?.pir_lock_on === false;
  let said = null;   // with no data (offline), hide the bar quietly: we don't know it's back on
  if (off) said = "PIR lock is off. The robot won't stop for people.";
  else if (sf?.pir_lock_on === true) said = "PIR lock is back on.";
  setBar("pir-banner", off, said);
  if (off) $("pir-left").textContent = fmt.clock(sf.pir_off_left_s);
  $("pir-off").disabled = !live.hasToken || !sf || off;
}

// ===================================================================== video + boxes

function startVideo() {
  if (!live.name) return;
  const img = $("video");
  img.src = `/api/robots/${encodeURIComponent(live.name)}/video.mjpg?t=${Date.now()}`;
  img.hidden = false;
  $("video-off").hidden = true;
}

function stopVideo() {
  const img = $("video");
  img.removeAttribute("src");   // never leave a frozen frame up
  img.hidden = true;
  $("video-off").hidden = false;
  $("boxes").replaceChildren();
}

$("video").addEventListener("error", () => {
  stopVideo();
  setTimeout(() => { if (lastHealth === "live" && !$("video").getAttribute("src")) startVideo(); }, 3000);
});

function drawBoxes() {
  const v = live.vision;
  const layer = $("boxes");
  if (!v || $("video").hidden) { layer.replaceChildren(); return; }
  if (v.frame_w && v.frame_h) $("video-frame").style.aspectRatio = `${v.frame_w} / ${v.frame_h}`;
  const boxes = [
    ...(v.people || []).map((p) => ({ cls: "person", box: p.box, label: `person ${Math.round(p.score * 100)}%${p.near ? " · near" : ""}` })),
    ...(v.items || []).map((it) => ({ cls: "item", box: it.box, label: `${it.kind} ${Math.round(it.score * 100)}%` })),
  ];
  layer.replaceChildren(...boxes.map(({ cls, box, label }) => {
    const [x1, y1, x2, y2] = box;
    const d = document.createElement("div");
    d.className = `box ${cls}${y1 < 0.06 ? " below" : ""}`;
    Object.assign(d.style, { left: `${x1 * 100}%`, top: `${y1 * 100}%`,
                             width: `${(x2 - x1) * 100}%`, height: `${(y2 - y1) * 100}%` });
    const l = document.createElement("span");
    l.className = "box-label";
    l.textContent = label;
    d.append(l);
    return d;
  }));
}

// ===================================================================== map

async function fetchMap() {
  const name = live.name;
  try {
    const data = await api("GET", `/api/robots/${encodeURIComponent(name)}/map`);
    if (name === live.name) { live.map = data; drawMaps(); }
  } catch (e) { /* the next seq change tries again */ }
}

// The card's map, and the big one when its dialog is open. Same drawing code.
function drawMaps() {
  const pose = live.state?.map?.pose ?? null;
  drawMap($("map"), pose);
  if ($("map-dialog").open) drawMap($("map-big"), pose);
}

function drawMap(canvas, pose) {
  const w = canvas.clientWidth, h = canvas.clientHeight;
  if (!w || !h) return;
  const dpr = window.devicePixelRatio || 1;
  if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
    canvas.width = Math.round(w * dpr);
    canvas.height = Math.round(h * dpr);
  }
  const ctx = canvas.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, w, h);
  const map = live.map;
  if (!map || !live.state?.map) return;

  const css = getComputedStyle(document.documentElement);
  const color = (name) => css.getPropertyValue(name).trim();
  // Map frame: x forward at the start, y left. On screen: +x up, +y left.
  const pts = [[0, 0], ...map.path.map((p) => [p[0], p[1]]), ...map.obstacles];
  if (pose) pts.push([pose.x_cm, pose.y_cm]);
  const xs = pts.map((p) => p[0]), ys = pts.map((p) => p[1]);
  const pad = 30;
  const minX = Math.min(...xs) - pad, maxX = Math.max(...xs) + pad;
  const minY = Math.min(...ys) - pad, maxY = Math.max(...ys) + pad;
  const scale = Math.min(w / (maxY - minY), h / (maxX - minX));
  const midX = (minX + maxX) / 2, midY = (minY + maxY) / 2;
  const sx = (x, y) => w / 2 - (y - midY) * scale;
  const sy = (x, y) => h / 2 - (x - midX) * scale;

  // Grid out to the canvas edges on both axes. Step: the smallest that keeps lines >= 24 px apart.
  const halfY = w / (2 * scale), halfX = h / (2 * scale);
  const step = [50, 100, 200, 500].find((cm) => cm * scale >= 24) ?? 1000;
  const stepLabel = canvas.parentElement.querySelector("[data-grid-step]");
  if (stepLabel) stepLabel.textContent = step >= 100 ? `grid ${step / 100} m` : `grid ${step} cm`;
  ctx.strokeStyle = color("--track");
  ctx.lineWidth = 1;
  ctx.beginPath();
  for (let g = Math.floor((midY - halfY) / step) * step; g <= midY + halfY; g += step) { const X = sx(0, g); ctx.moveTo(X, 0); ctx.lineTo(X, h); }
  for (let g = Math.floor((midX - halfX) / step) * step; g <= midX + halfX; g += step) { const Y = sy(g, 0); ctx.moveTo(0, Y); ctx.lineTo(w, Y); }
  ctx.stroke();

  ctx.fillStyle = color("--muted");
  for (const [x, y] of map.obstacles) { ctx.beginPath(); ctx.arc(sx(x, y), sy(x, y), 2.5, 0, Math.PI * 2); ctx.fill(); }

  const tracePath = () => {
    ctx.beginPath();
    map.path.forEach(([x, y], i) => (i ? ctx.lineTo(sx(x, y), sy(x, y)) : ctx.moveTo(sx(x, y), sy(x, y))));
    if (pose) ctx.lineTo(sx(pose.x_cm, pose.y_cm), sy(pose.x_cm, pose.y_cm));
  };
  const accent = color("--accent");
  ctx.lineJoin = "round";
  ctx.lineCap = "round";
  // covered-area halo under the path
  ctx.globalAlpha = 0.12;
  ctx.strokeStyle = accent;
  ctx.lineWidth = 16;
  tracePath(); ctx.stroke();
  ctx.globalAlpha = 1;
  ctx.lineWidth = 2.5;
  tracePath(); ctx.stroke();

  // start marker
  ctx.strokeStyle = color("--muted");
  ctx.lineWidth = 1.5;
  ctx.beginPath(); ctx.arc(sx(0, 0), sy(0, 0), 4, 0, Math.PI * 2); ctx.stroke();

  if (pose) {   // robot: a dot with a heading wedge (heading is CCW from the start facing)
    const X = sx(pose.x_cm, pose.y_cm), Y = sy(pose.x_cm, pose.y_cm);
    // Screen angle of the heading: map +x is screen up, +y is screen left.
    const screen = Math.atan2(-Math.cos((pose.heading_deg * Math.PI) / 180), -Math.sin((pose.heading_deg * Math.PI) / 180));
    const half = (20 * Math.PI) / 180;
    ctx.fillStyle = accent;
    ctx.globalAlpha = 0.22;
    ctx.beginPath(); ctx.moveTo(X, Y); ctx.arc(X, Y, 28, screen - half, screen + half); ctx.closePath(); ctx.fill();
    ctx.globalAlpha = 1;
    ctx.beginPath(); ctx.arc(X, Y, 5, 0, Math.PI * 2); ctx.fill();
    ctx.strokeStyle = color("--glass-solid");
    ctx.lineWidth = 2;
    ctx.stroke();
  }
}
window.addEventListener("resize", drawMaps);
$("map-expand").addEventListener("click", () => {
  $("map-dialog").showModal();
  requestAnimationFrame(drawMaps);
});

// ===================================================================== robot pictures + 3D dialog
// The card, the performance row and the rail show stills rendered from robot3d.js (static/robot3d/renders/).
// Live WebGL runs only in the "View 3D" dialog, and is built only while no mission is running: building it
// blocks the page for 0.4-2.4 s, and STOP must never wait on that. ?no3d keeps the dialog on the still.

const RENDERS = "/static/robot3d/renders/";
function setRobotImages(scope) {
  const theme = document.documentElement.dataset.theme === "dark" ? "dark" : "light";
  for (const img of scope.querySelectorAll("img[data-robot-img]")) {
    const src = `${RENDERS}robot-${img.dataset.robotImg}${theme}.png`;
    if (img.getAttribute("src") !== src) img.src = src;
  }
}

let robot3d = null;
// Measured arm calibration (design §12). Missing = the 3D arm stays in its built pose: never a guessed live arm.
let armCal = null;
fetch("/static/robot3d/arm-calibration.json", { cache: "no-store" })
  .then((r) => (r.ok ? r.json() : null))
  .then((c) => { armCal = c && c.joints && c.claw ? c : null; if (robot3d && armCal) { robot3d.setCalibration(armCal); follow3dArm(live.state?.arm); } })
  .catch(() => { armCal = null; });
function follow3dArm(arm) {
  if (!robot3d || !armCal || !arm || !arm.angles) return;
  // moving: play the ESP32's own move over move_ms. Not moving with new angles: an ARMDONE
  // (arrived, or frozen by ARMSTOP / the lock): snap.
  robot3d.setArm(arm.angles, arm.moving ? arm.move_ms || 0 : 0);
}
const has3d = () => typeof window.createRobotScene === "function" && !new URLSearchParams(location.search).has("no3d");
function missionActive() {
  const m = live.online ? live.state?.mission : null;
  return Boolean(m && (m.state === "running" || m.state === "paused"));
}
function show3d(interactive) {
  $("robot3d-canvas").hidden = !interactive;
  $("robot3d-views").hidden = !interactive;
  $("robot3d-still").hidden = interactive;
  $("robot3d-note").hidden = interactive || !has3d();
  const liveArm = interactive && Boolean(armCal);
  $("robot3d-sub").textContent = (interactive ? "drag to turn · scroll or pinch to zoom · " : "")
    + (liveArm ? "Arm: commanded angles, the servos don't report back" : "the arm is a fixed pose, not the live servo angles");
  $("robot3d-chip").hidden = !liveArm;
}
// Keep-warm: once built (only ever while no mission runs), the scene stays alive when the dialog
// closes, so later opens are instant, even during a mission. It only draws while open and moving.
function close3d() {
  robot3d?.stop();
}

$("open-3d").addEventListener("click", () => {
  const dialog = $("robot3d-dialog");
  const interactive = Boolean(robot3d) || (has3d() && !missionActive());
  show3d(interactive);
  dialog.showModal();
  if (!interactive) return;
  if (robot3d) {                       // already built: instant
    robot3d.resize();
    robot3d.start();
    return;
  }
  requestAnimationFrame(() => {
    try {
      robot3d = window.createRobotScene($("robot3d-canvas"), { interactive: true, theme: document.documentElement.dataset.theme });
    } catch (err) {
      console.warn("3D view off:", err);
      show3d(false);
      return;
    }
    if (armCal) {
      robot3d.setCalibration(armCal);
      follow3dArm(live.state?.arm);
    }
    robot3d.resize();
    robot3d.start();
  });
});
$("robot3d-dialog").addEventListener("close", close3d);
window.addEventListener("resize", () => robot3d?.resize());
for (const b of document.querySelectorAll("[data-r3d-view]")) {
  b.addEventListener("click", () => robot3d?.setView(b.dataset.r3dView));
}

// ===================================================================== theme: auto · light · dark

const systemDark = window.matchMedia("(prefers-color-scheme: dark)");
function applyTheme(choice) {
  const root = document.documentElement;
  const dark = choice === "dark" || (choice === "auto" && systemDark.matches);
  root.classList.add("no-transitions");          // no colour fades while switching
  root.dataset.theme = dark ? "dark" : "light";
  root.dataset.themeChoice = choice;
  getComputedStyle(document.body).opacity;        // apply now, before transitions come back
  requestAnimationFrame(() => root.classList.remove("no-transitions"));
  for (const b of document.querySelectorAll("[data-theme-choice]")) {
    b.setAttribute("aria-pressed", String(b.dataset.themeChoice === choice));
  }
  drawMaps();                                      // the canvas reads the theme's colours
  setRobotImages(document);                        // same pass as data-theme: no flash
  robot3d?.setTheme(root.dataset.theme);
}
for (const b of document.querySelectorAll("[data-theme-choice]")) {
  b.addEventListener("click", () => {
    try { localStorage.setItem("theme", b.dataset.themeChoice); } catch (e) { /* ignore */ }
    applyTheme(b.dataset.themeChoice);
  });
}
systemDark.addEventListener("change", () => {
  if (document.documentElement.dataset.themeChoice === "auto") applyTheme("auto");
});
applyTheme(document.documentElement.dataset.themeChoice || "auto");

// ===================================================================== commands

function showTokenState() {
  for (const b of document.querySelectorAll("[data-needs-token]")) b.disabled = !live.hasToken;
  for (const p of document.querySelectorAll(".token-line")) {
    p.hidden = live.hasToken;
    p.textContent = live.hasToken ? "" : `Commands locked: no token for ${live.name}`;
  }
}

async function command(path, body) {
  try {
    return await api("POST", `/api/robots/${encodeURIComponent(live.name)}/cmd/${path}`, body);
  } catch (e) {
    if (e.noToken) { live.hasToken = false; showTokenState(); }
    throw e;
  }
}

// STOP: goes out on press (pointerdown), or on click from the keyboard. Failure stays visible.
// A STOP sits in the topbar and in each dialog (a modal dialog makes the rest of the page inert).
let stopping = false;
async function sendStop() {
  if (stopping || !live.name) return;
  stopping = true;
  const dialogMsgs = document.querySelectorAll("[data-stop-msg]");
  try {
    await command("stop");
    setBar("stop-fail", false, "STOP delivered");
    for (const p of dialogMsgs) p.textContent = "";
  } catch (e) {
    $("stop-fail-reason").textContent = e.message;
    setBar("stop-fail", true, `STOP not delivered: ${e.message}`);
    for (const p of dialogMsgs) p.textContent = `STOP not delivered: ${e.message}`;
  } finally {
    stopping = false;
  }
}
for (const b of [$("stop"), ...document.querySelectorAll("[data-stop]")]) {
  b.addEventListener("pointerdown", (e) => { if (e.button === 0) sendStop(); });
  b.addEventListener("click", (e) => { if (e.detail === 0) sendStop(); });   // keyboard
}
$("stop-retry").addEventListener("click", sendStop);

// Show or hide a safety bar; screen readers hear it once, when it changes.
function setBar(id, show, message) {
  const bar = $(id);
  if (bar.hidden === !show) return;
  bar.hidden = !show;
  if (message) $("announce").textContent = message;
}

// The drawer and its scrim start below the topbar, whose height changes when it wraps.
new ResizeObserver(([entry]) => {
  document.documentElement.style.setProperty("--topbar-h", `${Math.ceil(entry.borderBoxSize[0].blockSize)}px`);
}).observe(document.querySelector(".topbar"));

$("mission-start").addEventListener("click", async () => {
  try { await command("mission/start"); setMsg($("mission-msg"), "", ""); }
  catch (e) { setMsg($("mission-msg"), "fail", e.message); }
});
$("mission-stop").addEventListener("click", async () => {
  try { await command("mission/stop"); setMsg($("mission-msg"), "", ""); }
  catch (e) { setMsg($("mission-msg"), "fail", e.message); }
});
$("run-detect").addEventListener("click", (event) =>
  busy(event.currentTarget, "Detecting…", async () => {
    try {
      const r = await command("detect");
      setMsg($("detect-result"), r.people > 0 ? "fail" : "ok", `Detection: ${r.detail}`);
    } catch (e) { setMsg($("detect-result"), "fail", e.message); }
  })
);
$("pir-on").addEventListener("click", async () => {
  try { await command("pir", { on: true }); }
  catch (e) { setMsg($("mission-msg"), "fail", `PIR back on failed: ${e.message}`); }
});

// PIR off: hold for 2 s. The command goes out only when the 2 s are complete.
const HOLD_MS = 2000;
const reducedMotion = window.matchMedia("(prefers-reduced-motion: reduce)");
let holdTimer = null, holdCount = null;
const holdBtn = $("pir-hold");
const holdLabel = holdBtn.querySelector(".hold-label");

function holdStart() {
  if (holdTimer) return;
  setMsg($("pir-msg"), "", "");
  holdBtn.classList.add("holding");
  if (reducedMotion.matches) {
    let left = HOLD_MS / 1000;
    holdLabel.textContent = `Hold… ${left}`;
    holdCount = setInterval(() => { left -= 1; if (left > 0) holdLabel.textContent = `Hold… ${left}`; }, 1000);
  }
  holdTimer = setTimeout(async () => {
    holdEnd();
    try {
      await command("pir", { on: false });
      $("pir-dialog").close();
    } catch (e) { setMsg($("pir-msg"), "fail", e.message); }
  }, HOLD_MS);
}
function holdEnd() {
  clearTimeout(holdTimer); clearInterval(holdCount);
  holdTimer = holdCount = null;
  holdBtn.classList.remove("holding");
  holdLabel.textContent = "Hold to turn PIR off";
}
holdBtn.addEventListener("pointerdown", (e) => { if (e.button === 0) { holdBtn.setPointerCapture(e.pointerId); holdStart(); } });
for (const ev of ["pointerup", "pointercancel", "lostpointercapture"]) holdBtn.addEventListener(ev, holdEnd);
holdBtn.addEventListener("keydown", (e) => { if ((e.key === " " || e.key === "Enter") && !e.repeat) { e.preventDefault(); holdStart(); } });
holdBtn.addEventListener("keyup", (e) => { if (e.key === " " || e.key === "Enter") holdEnd(); });
holdBtn.addEventListener("blur", holdEnd);
$("pir-off").addEventListener("click", () => { setMsg($("pir-msg"), "", ""); $("pir-dialog").showModal(); });
$("pir-dialog").addEventListener("close", holdEnd);

for (const b of document.querySelectorAll("dialog [data-close]")) b.addEventListener("click", () => b.closest("dialog").close());

// ===================================================================== past missions drawer

function openDrawer() {
  const d = $("drawer");
  d.inert = false;
  d.setAttribute("aria-hidden", "false");
  d.classList.add("open");
  $("drawer-scrim").hidden = false;
  loadHistory();
  $("close-missions").focus();
}
function closeDrawer() {
  const d = $("drawer");
  d.classList.remove("open");
  d.inert = true;
  d.setAttribute("aria-hidden", "true");
  $("drawer-scrim").hidden = true;
  (drawerOpener || document.querySelector("[data-open-missions]")).focus();
}
let drawerOpener = null;   // the button that opened it (header or the phone row), for focus
for (const b of document.querySelectorAll("[data-open-missions]")) {
  b.addEventListener("click", () => { drawerOpener = b; openDrawer(); });
}
$("close-missions").addEventListener("click", closeDrawer);
$("drawer-scrim").addEventListener("click", closeDrawer);
document.addEventListener("keydown", (e) => { if (e.key === "Escape" && $("drawer").classList.contains("open")) closeDrawer(); });

async function loadHistory() {
  const name = encodeURIComponent(live.name);
  const tbody = $("missions");
  try {
    const [m, ev] = await Promise.all([
      api("GET", `/api/robots/${name}/missions?limit=30`),
      api("GET", `/api/robots/${name}/events?limit=200`),
    ]);
    tbody.replaceChildren(...m.missions.map((r) => {
      const tr = document.createElement("tr");
      const cells = [fmt.date(r.start), fmt.clock(r.duration_s), null,
                     `${r.items_found} / ${r.items_approached}`, r.min_volts == null ? DASH : r.min_volts.toFixed(2)];
      for (const c of cells) {
        const td = document.createElement("td");
        if (c === null) {
          const chip = document.createElement("span");
          setChip(chip, r.end_reason === "done" ? "ok" : r.end_reason === "stopped" ? "neutral" : "warn", r.end_reason);
          td.append(chip);
        } else td.textContent = c;
        tr.append(td);
      }
      return tr;
    }));
    $("missions-msg").textContent = m.missions.length ? "" : "No missions yet.";
    $("events").replaceChildren();
    for (const e of ev.events.slice().reverse()) addEvent(e, false);
  } catch (e) {
    $("missions-msg").textContent = `Can't load history: ${e.message}`;
  }
}

function addEvent(e, newest) {
  const li = document.createElement("li");
  const t = document.createElement("span");
  t.className = "t";
  t.textContent = `${fmt.time(e.t)} `;
  li.append(t, document.createTextNode(`${e.kind}${e.detail ? ` · ${e.detail}` : ""}`));
  const list = $("events");
  if (newest) list.prepend(li); else list.append(li);
  while (list.children.length > 300) list.lastChild.remove();
}

// ===================================================================== SSH connection (checks, Pi tests, snapshots)

function showConnection(c) {
  const text = c.connected ? `SSH ${c.user}@${c.host}` : "SSH not connected";
  for (const pill of document.querySelectorAll("[data-conn-pill]")) pill.textContent = text;
  if (c.connected) {
    $("conn-detail").textContent = `Connected with ${c.auth_method}.` + (c.has_password ? " A password is held in memory." : "");
  } else {
    $("conn-detail").textContent = c.error || "Not connected yet.";
  }
  $("host").value = c.host;
  $("user").value = c.user;
}

for (const b of document.querySelectorAll("[data-open-settings]")) b.addEventListener("click", () => $("settings").showModal());
$("conn-form").addEventListener("submit", async (event) => {
  event.preventDefault();
  await busy(event.submitter, "Connecting…", async () => {
    try {
      showConnection(await api("POST", "/api/connection", {
        host: $("host").value, user: $("user").value, password: $("password").value,
      }));
    } catch (e) {
      showConnection({ connected: false, host: $("host").value, user: $("user").value, error: e.message });
    }
    $("password").value = "";  // don't leave it sitting in the page
  });
});
$("forget").addEventListener("click", async () => {
  showConnection(await api("POST", "/api/password/forget"));
  $("conn-detail").textContent += " Password forgotten.";
});
async function refreshConnection() {
  try { showConnection(await api("GET", "/api/connection")); } catch (e) { /* panel not ready */ }
}

// ===================================================================== checks + tests

function renderChecks(list) {
  $("checks").replaceChildren(...list.map((c) => {
    const li = document.createElement("li");
    li.className = "check-item";
    const chip = document.createElement("span");
    const kind = c.state === "ok" ? "ok" : c.state === "warn" ? "warn" : c.state === "fail" ? "fail" : "neutral";
    setChip(chip, kind, c.state.toUpperCase());
    const name = document.createElement("span");
    name.className = "check-name";
    name.textContent = c.name;
    const detail = document.createElement("span");
    detail.className = "check-detail";
    detail.textContent = c.detail;
    li.append(chip, name, detail);
    return li;
  }));
}

$("run-checks").addEventListener("click", (event) =>
  busy(event.currentTarget, "Checking…", async () => {
    try {
      const data = await api("POST", "/api/status");
      renderChecks(data.checks);
      showConnection(data.connection);
      $("checks-time").textContent = `Checked in ${data.took_s} s at ${new Date().toLocaleTimeString()}.`;
    } catch (e) {
      renderChecks([{ name: "Status", state: "fail", detail: e.message }]);
    }
  })
);

async function followJob(jobId) {
  const log = $("test-log");
  let since = 0;
  while (true) {
    const job = await api("GET", `/api/jobs/${jobId}?since=${since}`);
    if (job.lines.length) {
      log.textContent += job.lines.join("\n") + "\n";
      log.scrollTop = log.scrollHeight;
    }
    since = job.next;
    if (job.done) return job;
    await new Promise((resolve) => setTimeout(resolve, 400));
  }
}

for (const button of document.querySelectorAll("[data-tests]")) {
  button.addEventListener("click", () =>
    busy(button, "Running…", async () => {
      const result = $("test-result");
      $("test-log").textContent = "";
      $("test-log").hidden = false;
      result.className = "small result";
      result.textContent = "Running…";
      try {
        const { job_id } = await api("POST", `/api/tests/${button.dataset.tests}`);
        const job = await followJob(job_id);
        const passed = job.exit_code === 0;
        result.className = `small result ${passed ? "ok" : "fail"}`;
        result.textContent = `${job.title}: ${passed ? "all passed" : `FAILED (exit code ${job.exit_code})`}`;
      } catch (e) {
        result.className = "small result fail";
        result.textContent = e.message;
      }
    })
  );
}

// ===================================================================== snapshot over SSH

function savedRotation(camera) {
  try { return localStorage.getItem(`rotate-${camera}`) || "0"; } catch (e) { return "0"; }
}
$("rotate").value = savedRotation($("camera").value);
$("camera").addEventListener("change", () => { $("rotate").value = savedRotation($("camera").value); });
$("rotate").addEventListener("change", () => {
  try { localStorage.setItem(`rotate-${$("camera").value}`, $("rotate").value); } catch (e) { /* ignore */ }
});

$("snap").addEventListener("click", (event) =>
  busy(event.currentTarget, "Capturing…", async () => {
    const info = $("snap-info");
    info.textContent = "Taking a photo on the Pi…";
    try {
      const data = await api("POST", "/api/snapshot", {
        camera: $("camera").value, detect: $("detect").checked, rotate: Number($("rotate").value),
      });
      const img = $("snap-img");
      img.src = data.image;
      img.alt = `${$("camera").selectedOptions[0].text} snapshot`;
      img.hidden = false;
      let text = `${data.width}×${data.height}, captured in ${data.capture_s} s.`;
      if (data.people !== null) text += ` People found: ${data.people} (${data.method}).`;
      info.textContent = text;
    } catch (e) {
      info.textContent = `Snapshot failed: ${e.message}`;
    }
  })
);

// ===================================================================== start

loadRobots();
refreshConnection();
setTimeout(refreshConnection, 2500);
