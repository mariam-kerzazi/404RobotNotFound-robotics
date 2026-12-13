"""Tests for the monitor feed: state hub, history, HTTP server, fake robot. No hardware."""
import json
import threading
import time
import urllib.error
import urllib.request

import pytest

from robot.power import throttled_words
from robot.service.history import History
from robot.service.hub import TEMPLATE, StateHub
from robot.service.server import CommandError, MonitorServer


class Clock:
    def __init__(self, t=1000.0):
        self.t = t

    def __call__(self):
        return self.t


# ---------------------------------------------------------------------- hub

def test_state_message_always_has_every_field():
    msg = StateHub("robot1").snapshot()
    assert msg["v"] == 1 and msg["robot"] == "robot1"
    for section, fields in TEMPLATE.items():
        assert section in msg
        if fields is not None:
            assert set(msg[section]) == set(fields)
    assert msg["power"]["volts"] is None          # nothing measured yet: null, not 0
    assert msg["safety"]["locked"] is None         # unknown is NOT "not locked"
    assert msg["map"] is None


def test_seq_goes_up_by_one_and_last_does_not_change_it():
    hub = StateHub("robot1")
    assert hub.snapshot()["seq"] == 1
    assert hub.snapshot()["seq"] == 2
    assert hub.last()["seq"] == 2


def test_stale_section_becomes_null_but_keeps_constants():
    mono = Clock()
    hub = StateHub("robot1", mono=mono)
    hub.set("power", {"volts": 5.08, "level": "ok"}, max_age_s=12)
    hub.set("lights", {"strip": 255, "arm": 0}, max_age_s=2)
    assert hub.snapshot()["power"]["volts"] == 5.08
    mono.t += 13
    msg = hub.snapshot()
    assert msg["power"]["volts"] is None and msg["power"]["level"] is None
    assert msg["lights"] == {"strip": None, "arm": None, "max": 255}


def test_sections_merge_and_unknown_section_is_refused():
    hub = StateHub("robot1")
    hub.set("sensors", {"distance_cm": 40})
    hub.set("sensors", {"heading_deg": 90.0})
    s = hub.snapshot()["sensors"]
    assert s["distance_cm"] == 40 and s["heading_deg"] == 90.0
    with pytest.raises(KeyError):
        hub.set("battery_percent", {"x": 1})


def test_publish_reaches_every_viewer_and_slow_viewers_lose_old_messages():
    hub = StateHub("robot1")
    a, b = hub.subscribe(), hub.subscribe()
    hub.publish("vision", {"n": 1})
    assert a.get(0.1) == ("vision", {"n": 1}) and b.get(0.1) == ("vision", {"n": 1})
    hub.unsubscribe(b)
    for i in range(300):
        hub.publish("vision", {"n": i})
    first = a.get(0.1)
    assert first[1]["n"] > 0          # the oldest were dropped
    assert hub.viewers() == 1


def test_throttled_words():
    assert throttled_words(None) is None
    assert throttled_words(0) == []
    assert throttled_words(0x50005) == ["undervoltage_now", "throttled_now",
                                        "undervoltage_since_boot", "throttled_since_boot"]


# ---------------------------------------------------------------------- history

def test_history_events_since_and_persist(tmp_path):
    clock = Clock()
    h = History("robot1", tmp_path, clock=clock)
    h.event("boot")
    clock.t += 1
    h.event("lock", "person")
    assert [e["kind"] for e in h.events()] == ["boot", "lock"]
    assert [e["kind"] for e in h.events(since=1000.0)] == ["lock"]
    h.add_mission({"id": "a"})
    h.add_mission({"id": "b"})
    again = History("robot1", tmp_path)            # after a restart
    assert [e["kind"] for e in again.events()] == ["boot", "lock"]
    assert [m["id"] for m in again.missions()] == ["b", "a"]
    with pytest.raises(ValueError):
        h.event("made_up_kind")


def test_history_rolls_files_over(tmp_path):
    h = History("robot1", tmp_path, max_bytes=300, keep=2)
    for i in range(40):
        h.event("detect", f"line {i}")
    names = sorted(p.name for p in tmp_path.iterdir())
    assert names == ["events.jsonl", "events.jsonl.1", "events.jsonl.2"]
    assert len(h.events(limit=500)) == 40          # memory keeps the recent ones


def test_history_skips_half_written_lines(tmp_path):
    (tmp_path / "events.jsonl").write_text('{"t":1,"kind":"boot"}\n{"t":2,"ki', encoding="utf-8")
    assert len(History("robot1", tmp_path).events()) == 1


# ---------------------------------------------------------------------- server

class StubRobot:
    def __init__(self):
        self.hub = StateHub("robot1")
        self.history = History("robot1")
        self.stops = 0
        self.pir = None

    def map_json(self):
        return {"seq": 0, "path": [], "obstacles": [], "pose": None}

    def stop(self):
        self.stops += 1
        return {"stopped": True}

    def mission_start(self):
        raise CommandError(409, "robot is locked (person)")

    def mission_stop(self):
        return {}

    def set_pir(self, on):
        self.pir = on
        return {"pir_lock_on": on}

    def detect(self):
        return {"people": 0}


@pytest.fixture
def served():
    robot = StubRobot()
    server = MonitorServer(robot, host="127.0.0.1", port=0, token="s3cret")
    server.start()
    yield robot, f"http://127.0.0.1:{server.port}"
    server.close()


def call(url, method="GET", body=None, token=None):
    data = json.dumps(body).encode() if body is not None else None
    req = urllib.request.Request(url, data=data, method=method)
    if data is not None:
        req.add_header("Content-Type", "application/json")
    if token:
        req.add_header("X-Robot-Token", token)
    try:
        with urllib.request.urlopen(req, timeout=3) as r:
            return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read())


def test_state_map_missions_events(served):
    robot, url = served
    robot.history.event("boot")
    assert call(url + "/state")[1]["robot"] == "robot1"
    assert call(url + "/map")[1]["pose"] is None
    assert call(url + "/missions")[1] == {"missions": []}
    assert call(url + "/events")[1]["events"][0]["kind"] == "boot"
    assert call(url + "/nothing")[0] == 404
    assert call(url + "/video.mjpg")[0] == 503      # the stub has no camera


def test_stop_needs_no_token_but_other_commands_do(served):
    robot, url = served
    assert call(url + "/cmd/stop", "POST") == (200, {"ok": True, "stopped": True})
    assert robot.stops == 1
    status, data = call(url + "/cmd/pir", "POST", {"on": False})
    assert status == 401 and robot.pir is None
    assert call(url + "/cmd/pir", "POST", {"on": False}, token="wrong")[0] == 401
    assert call(url + "/cmd/pir", "POST", {"on": False}, token="s3cret")[0] == 200
    assert robot.pir is False


def test_command_errors_come_back_as_json(served):
    _, url = served
    assert call(url + "/cmd/mission/start", "POST", token="s3cret") == \
        (409, {"ok": False, "error": "robot is locked (person)"})
    assert call(url + "/cmd/pir", "POST", {"on": "yes"}, token="s3cret")[0] == 400
    assert call(url + "/cmd/launch", "POST", token="s3cret")[0] == 404


def test_no_token_on_robot_locks_commands_but_not_stop():
    robot = StubRobot()
    server = MonitorServer(robot, host="127.0.0.1", port=0, token=None)
    server.start()
    try:
        url = f"http://127.0.0.1:{server.port}"
        status, data = call(url + "/cmd/detect", "POST", token="anything")
        assert status == 401 and "no token set" in data["error"]
        assert call(url + "/cmd/stop", "POST")[0] == 200
    finally:
        server.close()


def read_sse(resp, count):
    """The next `count` (event, data) pairs from an SSE response."""
    out, kind = [], None
    while len(out) < count:
        line = resp.readline().decode().rstrip("\n")
        if line.startswith("event: "):
            kind = line[7:]
        elif line.startswith("data: "):
            out.append((kind, json.loads(line[6:])))
    return out


def test_feed_sends_state_first_then_published_messages(served):
    robot, url = served
    with urllib.request.urlopen(url + "/feed", timeout=3) as resp:
        assert resp.headers["Content-Type"] == "text/event-stream"
        (kind, first), = read_sse(resp, 1)
        assert kind == "state" and first["robot"] == "robot1"
        deadline = time.monotonic() + 2
        while robot.hub.viewers() == 0 and time.monotonic() < deadline:
            time.sleep(0.01)
        robot.hub.publish("vision", {"t": 1.0, "people": [], "items": []})
        robot.hub.tick()
        kinds = [k for k, _ in read_sse(resp, 2)]
        assert kinds == ["vision", "state"]


# ---------------------------------------------------------------------- fake robot

@pytest.fixture
def fake_robot():
    from robot.service.fake import FakeRobot
    robot = FakeRobot("robot1", None, person_every_s=None, seed=1)
    robot.start()
    yield robot
    robot.close()


def wait_for(check, timeout=3.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if check():
            return True
        time.sleep(0.05)
    return False


def test_fake_robot_fills_the_feed(fake_robot):
    assert wait_for(lambda: fake_robot.hub.snapshot()["safety"]["locked"] is False)
    msg = fake_robot.hub.snapshot()
    assert msg["link"]["esp32"] is True
    assert msg["power"]["level"] in ("ok", "low")
    assert msg["arm"]["angles"] == dict(zip(("base", "shoulder", "upper", "wrist", "claw"), fake_robot.park))
    assert msg["arm"]["pose"] == "park"
    assert msg["mission"]["state"] == "idle" and msg["map"] is None


def test_fake_mission_start_stop_and_history(fake_robot):
    assert wait_for(lambda: fake_robot.link.lock_reason() == "")
    fake_robot.mission_start()
    with pytest.raises(CommandError):
        fake_robot.mission_start()                 # already running
    assert wait_for(lambda: fake_robot.hub.snapshot()["mission"]["state"] == "running")
    assert fake_robot.esp.light_level == 255
    assert wait_for(lambda: fake_robot.hub.snapshot()["map"] is not None)
    fake_robot.stop()
    assert fake_robot.esp.light_level == 0
    assert fake_robot.mission["state"] == "ended" and fake_robot.mission["end_reason"] == "stopped"
    (m,) = fake_robot.history.missions()
    assert m["end_reason"] == "stopped" and "map" in m
    kinds = [e["kind"] for e in fake_robot.history.events()]
    assert kinds[-2:] == ["mission_end", "stop"]


def test_fake_person_pauses_the_mission(fake_robot):
    assert wait_for(lambda: fake_robot.link.lock_reason() == "")
    fake_robot.mission_start()
    fake_robot.esp.see_person()
    assert wait_for(lambda: fake_robot.hub.snapshot()["mission"]["state"] == "paused")
    m = fake_robot.hub.snapshot()["mission"]
    assert m["pause_reason"] == "person" and m["interruptions"] == 1
    fake_robot.esp.clear()
    assert wait_for(lambda: fake_robot.hub.snapshot()["mission"]["state"] == "running")
    with pytest.raises(CommandError):
        fake_robot.esp.see_person()
        wait_for(lambda: fake_robot.link.is_locked())
        fake_robot.stop()
        fake_robot.mission_start()                 # refused while locked


def test_fake_pir_off_counts_down(fake_robot):
    fake_robot.set_pir(False)
    assert wait_for(lambda: fake_robot.hub.snapshot()["safety"]["pir_off_left_s"] is not None)
    first = fake_robot.hub.snapshot()["safety"]["pir_off_left_s"]
    assert 595 <= first <= 600
    assert wait_for(lambda: fake_robot.hub.snapshot()["safety"]["pir_off_left_s"] < first, timeout=3)
    fake_robot.set_pir(True)
    assert wait_for(lambda: fake_robot.hub.snapshot()["safety"]["pir_lock_on"] is True)
    assert fake_robot.hub.snapshot()["safety"]["pir_off_left_s"] is None


# ---------------------------------------------------------------------- real robot (step 3)

class FakeImu:
    def __init__(self):
        self.heading = 12.5
        self.broken = False

    def yaw(self):
        if self.broken:
            raise OSError("wires")
        return self.heading

    def close(self):
        pass


def make_real(esp=None, volts=5.1, flags=0x0, imu=None, link_factory=None):
    from robot.power import PowerMonitor, classify
    from robot.service.real import RealRobot
    from robot.serial_link import SerialLink
    from tests.fake_esp32 import FakeEsp32

    esp = esp or FakeEsp32(distance_cm=80)
    reading = {"volts": volts, "flags": flags}
    power = PowerMonitor(check_every_s=0.05, csv_path=None,
                         reader=lambda w, c: classify(reading["volts"], reading["flags"], w, c))
    link = SerialLink("fake", ready_timeout_s=1.0, link_timeout_s=1.5,
                      serial_factory=link_factory or (lambda: esp))
    robot = RealRobot({"serial": {"port": "fake"}}, "robot1", None, link=link, power=power,
                      imu=imu, version="test", temp_reader=lambda: 55.0)
    return robot, esp, reading


@pytest.fixture
def real_robot():
    robot, esp, reading = make_real(imu=FakeImu())
    robot.start()
    yield robot, esp, reading
    robot.close()


def test_real_robot_fills_the_feed(real_robot):
    robot, esp, _ = real_robot
    assert wait_for(lambda: robot.hub.snapshot()["safety"]["locked"] is False)
    msg = robot.hub.snapshot()
    assert msg["version"] == "test"
    assert msg["link"]["esp32"] is True and msg["link"]["esp32_version"] == "robot_body fake"
    assert msg["sensors"] == {"distance_cm": 80, "heading_deg": 12.5, "imu": True}
    assert msg["power"]["level"] == "ok" and msg["power"]["volts"] == 5.1
    assert msg["power"]["cpu_temp_c"] == 55.0 and msg["power"]["throttled_flags"] == []
    assert msg["mission"]["state"] == "idle"
    assert [p["built"] for p in msg["mission"]["phases"]] == [True, True, True]
    assert msg["vision"]["ai_fps"] is None       # the camera comes in step 4
    assert wait_for(lambda: robot.hub.snapshot()["link"]["ping_ms"] is not None)


def test_real_robot_stop_turns_everything_off(real_robot):
    robot, esp, _ = real_robot
    esp.light_level = esp.arm_light_level = 200
    assert robot.stop() == {"stopped": True}
    assert esp.sent("STOP") and esp.light_level == 0 and esp.arm_light_level == 0
    assert wait_for(lambda: robot.hub.snapshot()["lights"]["strip"] == 0)
    assert robot.history.events()[-1]["kind"] == "stop"


def test_real_robot_pir_off_and_on(real_robot):
    robot, esp, _ = real_robot
    assert wait_for(lambda: robot.link.is_alive())
    assert robot.set_pir(False) == {"pir_lock_on": False}
    assert esp.sent("PIRLOCK 0")
    assert wait_for(lambda: robot.hub.snapshot()["safety"]["pir_off_left_s"] is not None)
    robot.set_pir(True)
    assert wait_for(lambda: robot.hub.snapshot()["safety"]["pir_lock_on"] is True)
    kinds = [e["kind"] for e in robot.history.events()]
    assert kinds[-2:] == ["pir_off", "pir_on"]


def test_real_robot_without_a_camera_says_so(real_robot):
    robot, _, _ = real_robot
    assert wait_for(lambda: robot.hub.snapshot()["sensors"]["imu"] is True)   # so the camera is what's missing
    with pytest.raises(CommandError) as e:
        robot.detect()
    assert e.value.status == 503
    with pytest.raises(CommandError) as e:
        robot.mission_start()                      # the mission needs the camera
    assert e.value.status == 409 and "camera" in e.value.message
    with pytest.raises(CommandError):
        robot.mission_stop()
    assert robot.video_frames(threading.Event()) is None
    assert robot.hub.snapshot()["vision"]["camera_error"]


def test_real_robot_person_lock_makes_events(real_robot):
    robot, esp, _ = real_robot
    assert wait_for(lambda: robot.hub.snapshot()["safety"]["locked"] is False)
    esp.see_person()
    assert wait_for(lambda: robot.hub.snapshot()["safety"]["lock_reason"] == "person")
    esp.clear()
    assert wait_for(lambda: robot.hub.snapshot()["safety"]["locked"] is False)
    kinds = [e["kind"] for e in robot.history.events()]
    assert "lock" in kinds and "person_seen" in kinds and kinds[-1] == "unlock"


def test_real_robot_imu_failure_gives_null_heading(real_robot):
    robot, _, _ = real_robot
    robot.imu.broken = True
    assert wait_for(lambda: robot.hub.snapshot()["sensors"]["imu"] is False)
    assert robot.hub.snapshot()["sensors"]["heading_deg"] is None


def test_real_robot_power_critical_stops_and_logs_once(real_robot):
    robot, esp, reading = real_robot
    assert wait_for(lambda: robot.hub.snapshot()["power"]["level"] == "ok")
    esp.light_level = 255
    reading["volts"] = 4.70
    assert wait_for(lambda: robot.hub.snapshot()["power"]["level"] == "critical")
    assert wait_for(lambda: esp.light_level == 0) and esp.sent("STOP")
    events = [e for e in robot.history.events() if e["kind"] == "power_level"]
    assert len(events) == 1 and "CRITICAL" in events[0]["detail"]


def test_power_level_hysteresis():
    from robot.power import classify
    from robot.service.real import LevelFilter
    f = LevelFilter(4.90)
    assert f.update(classify(4.95, 0)) == "ok"
    assert f.update(classify(4.89, 0)) == "low"
    assert f.update(classify(4.91, 0)) == "low"      # just over the line: still low
    assert f.update(classify(4.94, 0)) == "ok"       # clearly back
    assert f.update(classify(4.70, 0)) == "critical"


def test_real_robot_power_flapping_makes_few_events():
    robot, esp, reading = make_real()
    robot.start()
    try:
        for v in (4.89, 4.91, 4.89, 4.91, 4.95, 4.89):
            reading["volts"] = v
            time.sleep(0.25)
        events = [e for e in robot.history.events() if e["kind"] == "power_level"]
        assert len(events) == 1            # ok -> low once; the rest waits out the 30 s limit
    finally:
        robot.close()


def test_real_robot_runs_without_esp32_and_connects_later(monkeypatch):
    from robot.service import real
    from tests.fake_esp32 import FakeEsp32
    monkeypatch.setattr(real, "RECONNECT_S", 0.3)
    monkeypatch.setattr(real, "LINK_LOST_S", 0.1)
    plugged = {"esp": None}

    def factory():
        if plugged["esp"] is None:
            raise OSError("no such port")
        return plugged["esp"]

    robot, _, _ = make_real(link_factory=factory)
    robot.start()
    try:
        assert wait_for(lambda: robot.hub.snapshot()["link"]["esp32"] is False)
        assert robot.hub.snapshot()["safety"]["locked"] is None
        with pytest.raises(CommandError) as e:
            robot.set_pir(False)
        assert e.value.status == 503
        with pytest.raises(CommandError):
            robot.stop()                    # says the ESP32 isn't connected
        plugged["esp"] = FakeEsp32()
        assert wait_for(lambda: robot.hub.snapshot()["link"]["esp32"] is True, timeout=4)
        kinds = [e["kind"] for e in robot.history.events()]
        assert "link_lost" in kinds and kinds[-1] == "link_back"
    finally:
        robot.close()


# ---------------------------------------------------------------------- arm tracker (design §12)

class FakeArmLink:
    def __init__(self):
        self.sent = []
        self.done = None

    def arm_move(self, angles, ms=0):
        self.sent.append((list(angles), ms))

    def arm_angles(self):
        return self.done


class ArmClock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def test_move_ms_matches_the_esp32():
    from robot.service.arm_track import ARM_MIN_DEG, move_ms
    # biggest change 80 deg at 60 deg/s, stretched x1.6 for the easing peak
    assert move_ms((90, 90, 90, 90, 90), (170, 90, 20, 90, 90)) == int(80 / 60 * 1000 * 1.6)
    assert move_ms((90,) * 5, (100,) * 5, requested_ms=3000) == 3000
    assert move_ms((90,) * 5, (90,) * 5) == 1
    assert move_ms(ARM_MIN_DEG, (0,) * 5) == 1     # clamped to the minimums: no move
    # shoulder minimum is 60 (config.h): a request for 30 from 90 only moves 30
    assert move_ms((90,) * 5, (90, 30, 90, 90, 90)) == int(30 / 60 * 1000 * 1.6)


def test_shoulder_below_60_only_sideways_and_after_the_base():
    from robot.service.arm_track import ArmTracker, clamp_pose, move_parts
    rest, park = (90,) * 5, (170, 50, 20, 90, 90)
    assert clamp_pose(park) == park
    assert clamp_pose((170, 20, 20, 90, 90))[1] == 50
    assert clamp_pose((90, 50, 90, 90, 90))[1] == 60         # facing forward: the webcam is behind it
    assert [p for p, _ in move_parts(rest, park)] == [(170, 60, 20, 90, 90), park]     # base first
    assert [p for p, _ in move_parts(park, rest)] == [(170, 60, 20, 90, 90), rest]     # shoulder up first
    assert len(move_parts(rest, (170, 60, 20, 90, 90))) == 1
    # the real park pose must reach the ESP32 unchanged
    link, clock = FakeArmLink(), ArmClock()
    arm = ArmTracker(link, clock=clock)
    ms = arm.move(park)
    assert link.sent[-1][0] == list(park)
    for i in range(21):
        now = arm._now_angles(clock.t + ms / 1000.0 * i / 20)
        assert now[1] >= 60 or now[0] >= 165


def test_arm_tracker_move_arrive_and_new_move_mid_way():
    from robot.service.arm_track import ArmTracker
    link, clock = FakeArmLink(), ArmClock()
    arm = ArmTracker(link, poses={"park": (170, 90, 20, 90, 90)}, clock=clock)
    assert arm.feed()["angles"] is None                     # nothing commanded or reported yet
    arm._start = (90.0,) * 5                                # say it's at rest, not in park
    ms = arm.move((170, 90, 20, 90, 90))
    f = arm.feed()
    assert f["moving"] is True and f["move_ms"] == ms and f["pose"] == "park"
    assert f["angles"]["base"] == 170
    # halfway, a new move starts from where the arm is now (the ESP32's startDeg = nowDeg)
    clock.t += ms / 2000.0
    ms2 = arm.move((90, 90, 90, 90, 90))
    assert ms2 == int(40 / 60 * 1000 * 1.6)                 # base is at 130 now, 40 deg to go
    clock.t += ms2 / 1000.0 + 0.01
    link.done = (90, 90, 90, 90, 90)
    f = arm.feed()
    assert f["moving"] is False and f["move_ms"] is None and f["angles"]["base"] == 90


def test_arm_tracker_snaps_when_stopped_early_and_waits_out_an_instant_armdone():
    from robot.service.arm_track import ArmTracker
    link, clock = FakeArmLink(), ArmClock()
    arm = ArmTracker(link, clock=clock)
    ms = arm.move((170, 90, 20, 90, 90))
    link.done = (170, 90, 20, 90, 90)          # the fake ESP32 answers ARMDONE at once
    assert arm.feed()["moving"] is True        # ...but the real arm would still be moving
    clock.t += ms / 1000.0 + 0.001
    assert arm.feed()["moving"] is False
    arm.move((90, 90, 90, 90, 90))
    clock.t += 0.2
    link.done = (150, 90, 37, 90, 90)          # ARMSTOP froze it on the way
    f = arm.feed()
    assert f["moving"] is False and f["angles"]["base"] == 150 and f["angles"]["upper"] == 37


def test_arm_tracker_refused_move_goes_back():
    from robot.service.arm_track import ArmTracker
    link, clock = FakeArmLink(), ArmClock()
    link.done = (170, 90, 20, 90, 90)
    arm = ArmTracker(link, clock=clock)
    ms = arm.move((90, 90, 90, 90, 90))         # ERR locked: no ARMDONE ever comes
    clock.t += (ms + 2000) / 1000.0
    f = arm.feed()
    assert f["moving"] is False and f["angles"]["base"] == 170


def test_park_comes_from_the_taught_poses(monkeypatch):
    from robot import arm_poses
    from robot.service.arm_track import SAFE_PARK, load_arm_poses
    assert load_arm_poses()["park"] == arm_poses.load_poses()["park"]
    monkeypatch.setattr(arm_poses, "load_poses", lambda: {"rest": [90] * 5})
    assert load_arm_poses()["park"] == list(SAFE_PARK)      # no taught park: the safe fallback
    assert SAFE_PARK != (170, 90, 20, 90, 90)               # the old park hits the ultrasonic


def test_real_robot_reports_the_battery():
    from robot.battery import BatteryReport
    robot, _, _ = make_real(imu=FakeImu())
    assert robot.hub.snapshot()["power"]["battery_pct"] is None
    robot.power.battery = BatteryReport(percent=62.44, wh_used=5.3, capacity_wh=14.1, runs=2,
                                        watts=6.123, minutes_left=48.4)
    robot.start()
    try:
        assert wait_for(lambda: robot.hub.snapshot()["power"]["battery_pct"] == 62.4)
        p = robot.hub.snapshot()["power"]
        assert (p["battery_wh_used"], p["battery_capacity_wh"], p["battery_runs"]) == (5.3, 14.1, 2)
        assert p["pi_watts"] == 6.12 and p["battery_minutes_left"] == 48
        assert p["volts"] == 5.1                       # the battery keys add to the power section
    finally:
        robot.close()


# ---------------------------------------------------------------------- real missions (step 5)

class FakeCamera:
    """Stands in for robot.service.camera_feed.CameraFeed."""

    def __init__(self, on_vision):
        from robot.vision import Item, Person
        self.on_vision = on_vision
        self.running = False
        self.error = None
        self.people = [Person(0.9, (0.1, 0.1, 0.3, 0.9))]
        self.items = [Item("bottle", 0.71, (0.5, 0.5, 0.55, 0.7)), Item("chair", 0.9, (0.0, 0.2, 0.3, 1.0))]

    def start(self):
        self.running = True

    def stop(self):
        self.running = False

    def status(self):
        return {"ai_fps": 14.9, "video_fps": None, "people_now": len(self.people),
                "items_now": len(self.items), "camera_error": self.error}

    def look_items(self, timeout_s=2.0):
        return []

    def latest(self):
        return self.people, self.items, time.time()

    def frames(self, closing):
        return iter([b"jpeg"])


class ScriptedRunner:
    """Stands in for robot.mission.MissionRunner: plays events, uses the arm and lights like
    the real one, then waits for STOP (or returns at once with `result`)."""
    result = None
    started = threading.Event()

    def __init__(self, explorer, look_items, arm, config, say=print, should_stop=None, on_event=None):
        self.ex, self.look_items, self.arm = explorer, look_items, arm
        self.should_stop, self.on_event = should_stop, on_event
        self.known = []

    def run(self):
        from robot.explore import Pose
        assert self.look_items() == []              # CameraFeed.look_items
        assert self.arm.go(self.arm.poses["park"])
        self.ex.link.light(200)
        self.on_event("phase", "explore")
        self.ex.pose = Pose(30.0, 0.0, 0.0)
        self.ex.map.poses.append(self.ex.pose)
        self.on_event("item_found", {"label": "bottle", "x": 60, "y": 5})
        self.on_event("phase", "approach")
        self.on_event("item_approached", {"label": "bottle", "x": 58, "y": 4})
        self.on_event("phase", "sanitize")
        self.on_event("item_sanitized", {"label": "bottle", "x": 57, "y": 4})
        self.on_event("phase", "return")
        self.on_event("paused", "person")
        self.on_event("resumed", "")
        type(self).started.set()
        if self.result is not None:
            return self.result
        while not self.should_stop():
            time.sleep(0.02)
        return "stopped"


def make_mission_robot(result=None, make_camera=FakeCamera):
    ScriptedRunner.result = result
    ScriptedRunner.started = threading.Event()
    robot, esp, reading = make_real(imu=FakeImu())
    robot._make_camera = make_camera
    robot._runner_class = ScriptedRunner
    robot.start()
    assert wait_for(lambda: robot.hub.snapshot()["safety"]["locked"] is False)
    return robot, esp


def test_real_mission_runs_feeds_and_stops():
    robot, esp = make_mission_robot()
    try:
        assert all(p["built"] for p in robot.hub.snapshot()["mission"]["phases"])
        assert "mission" in robot.mission_start()
        with pytest.raises(CommandError) as e:
            robot.mission_start()                  # one at a time
        assert e.value.status == 409
        assert ScriptedRunner.started.wait(3)
        m = robot.hub.snapshot()["mission"]
        assert m["state"] == "running" and m["phase"] == "explore"      # "return" shows as explore
        assert (m["items_found"], m["items_approached"], m["items_sanitized"], m["interruptions"]) == (1, 1, 1, 1)
        assert robot.lights["strip"] == 200 and esp.light_level == 200   # LightsLink noted it
        assert robot.arm.feed()["pose"] == "park"                        # the arm went through ArmTracker
        mp = robot.map_json()
        assert mp["path"][-1][:2] == [30.0, 0.0] and mp["pose"]["x_cm"] == 30.0

        robot.mission_stop()
        assert wait_for(lambda: robot.hub.snapshot()["mission"]["state"] == "ended")
        m = robot.hub.snapshot()["mission"]
        assert m["end_reason"] == "stopped" and m["phase"] is None and esp.light_level == 0
        rec = robot.history.missions()[-1]
        assert rec["end_reason"] == "stopped" and rec["items_sanitized"] == 1
        assert rec["map"]["path"][-1][:2] == [30.0, 0.0]
        kinds = [e["kind"] for e in robot.history.events()]
        for k in ("mission_start", "item_found", "item_sanitized", "mission_paused", "mission_resumed",
                  "mission_stop", "stop", "mission_end"):
            assert k in kinds
        assert robot.map_json()["pose"] is None                          # kept, but no robot marker
    finally:
        robot.close()


def test_real_mission_ends_by_itself():
    robot, _ = make_mission_robot(result="done")
    try:
        robot.mission_start()
        assert wait_for(lambda: robot.hub.snapshot()["mission"]["state"] == "ended")
        assert robot.hub.snapshot()["mission"]["end_reason"] == "done"
        robot.mission_start()                      # a new one can start after the end
        assert wait_for(lambda: robot.hub.snapshot()["mission"]["state"] == "ended")
    finally:
        robot.close()
    assert robot.camera.running is False           # close() stops the camera feed


def test_real_mission_refused_when_unsafe():
    robot, esp = make_mission_robot()
    try:
        esp.see_person()
        assert wait_for(lambda: robot.hub.snapshot()["safety"]["lock_reason"] == "person")
        with pytest.raises(CommandError) as e:
            robot.mission_start()
        assert e.value.status == 409 and "locked" in e.value.message
        esp.clear()
        assert wait_for(lambda: robot.hub.snapshot()["safety"]["locked"] is False)
        robot.imu.broken = True
        assert wait_for(lambda: robot.hub.snapshot()["sensors"]["imu"] is False)
        with pytest.raises(CommandError) as e:
            robot.mission_start()
        assert "IMU" in e.value.message
    finally:
        robot.close()


def test_real_camera_feeds_vision_video_and_detect():
    robot, _ = make_mission_robot()
    try:
        assert wait_for(lambda: robot.hub.snapshot()["vision"]["ai_fps"] == 14.9)
        assert robot.hub.snapshot()["vision"]["camera_error"] is None
        assert list(robot.video_frames(threading.Event())) == [b"jpeg"]
        out = robot.detect()
        assert out["people"] == 1 and out["items"] == 1 and "bottle 0.71" in out["detail"]
        assert "obstacles: chair 0.90" in out["detail"]
        assert robot.history.events()[-1]["kind"] == "detect"
        robot.camera.error = "no picture"          # camera trouble: no new mission
        with pytest.raises(CommandError) as e:
            robot.mission_start()
        assert e.value.status == 409 and "no picture" in e.value.message
    finally:
        robot.close()


def test_real_camera_that_wont_start_leaves_the_rest_working():
    def broken(on_vision):
        raise RuntimeError("no AI HAT")
    robot, _ = make_mission_robot(make_camera=broken)
    try:
        assert robot.camera is None
        assert "no AI HAT" in robot.hub.snapshot()["vision"]["camera_error"]
        assert robot.hub.snapshot()["link"]["esp32"] is True
        assert any(e["kind"] == "error" and "AI HAT" in e["detail"] for e in robot.history.events())
    finally:
        robot.close()


def test_stop_presses_are_counted(real_robot, fake_robot):
    robot, _, _ = real_robot
    for r in (robot, fake_robot):
        before = r.stop_requests
        r.stop()
        assert r.stop_requests == before + 1     # autostart.py cancels when this changes
