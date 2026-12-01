"""Tests for the person-detection maths. No camera or AI HAT needed."""
import pytest

from robot.vision import (Person, letterbox_geometry, people_from_results, summarize,
                          unletterbox)


def test_letterbox_wide_picture_is_padded_top_and_bottom():
    lb = letterbox_geometry(1280, 720, 640)
    assert (lb.scaled_w, lb.scaled_h) == (640, 360)
    assert (lb.pad_x, lb.pad_y) == (0, 140)


def test_letterbox_4_by_3_picture():
    lb = letterbox_geometry(640, 480, 640)
    assert (lb.scaled_w, lb.scaled_h, lb.pad_x, lb.pad_y) == (640, 480, 0, 80)


def test_unletterbox_maps_back_to_the_picture():
    lb = letterbox_geometry(1280, 720, 640)
    # A box covering the whole picture area inside the square (rows 140..500).
    box = unletterbox(lb, (140 / 640, 0.0, 500 / 640, 1.0))
    assert box == pytest.approx((0.0, 0.0, 1.0, 1.0))


def test_unletterbox_clamps_boxes_that_reach_into_the_padding():
    lb = letterbox_geometry(1280, 720, 640)
    box = unletterbox(lb, (0.0, 0.25, 1.0, 0.75))
    assert box == pytest.approx((0.25, 0.0, 0.75, 1.0))


def test_only_people_above_threshold_closest_first():
    lb = letterbox_geometry(640, 640, 640)
    results = [
        [[0.1, 0.1, 0.4, 0.3, 0.9],    # person, small (far)
         [0.0, 0.5, 0.9, 0.9, 0.8],    # person, tall (close)
         [0.2, 0.2, 0.3, 0.3, 0.2]],   # person, below threshold
        [[0.0, 0.0, 1.0, 1.0, 0.99]],  # class 1 (bicycle): ignored
    ]
    people = people_from_results(results, lb, threshold=0.5)
    assert [round(p.score, 2) for p in people] == [0.8, 0.9]


def test_no_results_means_no_people():
    lb = letterbox_geometry(640, 480, 640)
    assert people_from_results([], lb, 0.5) == []
    assert people_from_results([[]], lb, 0.5) == []


def test_offset_and_height():
    centre = Person(0.9, (0.4, 0.2, 0.6, 0.9))
    assert centre.offset == pytest.approx(0.0)
    assert centre.height == pytest.approx(0.7)
    assert Person(0.9, (0.0, 0.0, 0.2, 0.5)).offset == pytest.approx(-0.8)  # far left
    assert Person(0.9, (0.8, 0.0, 1.0, 0.5)).offset == pytest.approx(0.8)   # far right


def test_summarize_uses_the_closest_person():
    far = Person(0.95, (0.0, 0.4, 0.1, 0.6))
    close = Person(0.7, (0.6, 0.1, 0.9, 0.9))
    view = summarize([far, close], near_height=0.6)
    assert view.present and view.count == 2 and view.near
    assert view.offset == pytest.approx(0.5)
    assert view.height == pytest.approx(0.8)


def test_summarize_nobody():
    view = summarize([])
    assert not view.present and view.count == 0 and not view.near
