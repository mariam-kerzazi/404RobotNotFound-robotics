"""The whole mission in the simulator: clean rows, sanitize each item once, go on. No hardware."""
import copy

import pytest

from robot.config import load_config
from scripts.mission import run_sim
from sim.world import Item, open_room

BASE = load_config()


def config(**coverage):
    c = copy.deepcopy(BASE)
    c.setdefault("coverage", {}).update(coverage)
    return c


def mission(room=None, cfg=None, before_run=None):
    events = []
    result, runner, bot = run_sim(cfg or config(), room=room, say=lambda *_: None,
                                  on_event=lambda k, d: events.append((k, d)), before_run=before_run)
    return result, runner, bot, events


@pytest.fixture(scope="module")
def two_items():
    return mission()          # open room: a bottle at (250, 60) and a cup at (120, -90)


def test_sanitizes_each_item_once_and_finishes_the_room(two_items):
    result, runner, bot, events = two_items
    assert result == "done"
    assert runner.items_sanitized == 2
    assert [k for k, _ in events].count("item_sanitized") == 2
    assert bot.bumps == 0


def test_items_are_placed_where_they_really_are(two_items):
    _, runner, _, _ = two_items
    spots = sorted((round(k.x), round(k.y)) for k in runner.known)
    for (x, y), (tx, ty) in zip(spots, sorted([(120, -90), (250, 60)])):
        assert abs(x - tx) < 15 and abs(y - ty) < 15


def test_phases_go_explore_approach_sanitize_return(two_items):
    _, _, _, events = two_items
    phases = [d for k, d in events if k == "phase"]
    first = phases.index("approach")
    assert phases[0] == "explore"
    assert phases[first:first + 4] == ["approach", "sanitize", "return", "explore"]
    assert events[-1] == ("ended", "done")


def test_lights_at_the_end_are_off(two_items):
    _, _, bot, _ = two_items
    assert bot.light_level == 0 and bot.arm_light_level == 0


def test_arm_led_only_during_sanitize(two_items):
    _, _, bot, _ = two_items
    lit = [entry for entry in bot.arm_log if entry[2] > 0]
    assert lit                                   # it was on at some point
    assert all(entry[3] == 0 for entry in lit)   # ...and never together with the light bar


def test_empty_room_never_approaches():
    result, runner, bot, events = mission(room=open_room(items=[]))
    assert result == "done"
    assert not [k for k, _ in events if k.startswith("item_")]
    assert bot.bumps == 0


def test_stop_button_ends_the_mission_with_lights_off():
    def press_stop_later(bot, runner):
        start = bot.clock.monotonic()
        runner.should_stop = lambda: bot.clock.monotonic() - start > 40
    result, runner, bot, events = mission(before_run=press_stop_later)
    assert result == "stopped"
    assert bot.light_level == 0 and bot.arm_light_level == 0
    assert events[-1] == ("ended", "stopped")


def test_person_lock_pauses_and_the_mission_goes_on():
    def person_walks_by(bot, runner):
        start = bot.clock.monotonic()

        def tick(dt):
            t = bot.clock.monotonic() - start
            bot.locked_reason = "person" if 30 < t < 60 else None
        bot.clock.on_tick(tick)
    result, runner, bot, events = mission(before_run=person_walks_by)
    kinds = [k for k, _ in events]
    assert "paused" in kinds and "resumed" in kinds
    assert result == "done"
    assert runner.items_sanitized == 2
    assert bot.bumps == 0


def test_lights_go_off_when_paused_on_the_way_back_to_the_row():
    """2026-12-14: the PIR lock came back on just after sanitizing and the light bar stayed on."""
    seen = {"start": None, "lit_while_paused": 0}

    def lock_on_the_way_back(bot, runner):
        def tick(dt):
            now = bot.clock.monotonic()
            if seen["start"] is None and runner.phase == "return":
                seen["start"] = now
            if seen["start"] is None:
                return
            t = now - seen["start"]
            bot.locked_reason = "person" if t < 30 else None
            if 2 < t < 30 and (bot.light_level or bot.arm_light_level):
                seen["lit_while_paused"] += 1
        bot.clock.on_tick(tick)
    result, runner, bot, events = mission(before_run=lock_on_the_way_back)
    assert "paused" in [k for k, _ in events]
    assert seen["lit_while_paused"] == 0
    assert result == "done"
