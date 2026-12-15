"""Tests for the person-detection maths. No camera or AI HAT needed."""
import pytest

from robot.vision import (Item, Person, crop_box_to_frame, items_from_results,
                          letterbox_geometry, merge_zoomed, people_from_results, summarize,
                          unletterbox)

ZOOM = (0.25, 0.0, 0.75, 0.5)     # config vision.zoom_box


def test_zoomed_box_maps_back_to_the_whole_picture():
    # Centre of the crop -> centre-top quarter of the picture.
    assert crop_box_to_frame((0.4, 0.2, 0.6, 0.4), ZOOM) == pytest.approx((0.45, 0.1, 0.55, 0.2))


def test_merge_adds_far_items_only_the_zoom_saw():
    far = Item("bottle", 0.6, crop_box_to_frame((0.30, 0.10, 0.34, 0.30), ZOOM))
    merged = merge_zoomed([], [far], ZOOM)
    assert merged == [far]


def test_merge_keeps_the_surer_of_the_same_item():
    full = Item("bottle", 0.45, (0.40, 0.05, 0.43, 0.15))
    zoom = Item("bottle", 0.80, (0.401, 0.05, 0.431, 0.15))     # the same bottle, surer
    other = Item("cup", 0.9, (0.1, 0.6, 0.2, 0.9))              # outside the crop: kept
    merged = merge_zoomed([full, other], [zoom], ZOOM)
    assert zoom in merged and full not in merged and other in merged


def test_merge_drops_zoomed_boxes_cut_by_the_crop():
    cut = Item("bottle", 0.9, (0.70, 0.2, 0.75, 0.4))           # touches the crop's right side
    assert merge_zoomed([], [cut], ZOOM) == []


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


def fake_results(**by_class):
    """80 COCO classes, all empty except the ones given, e.g. fake_results(c41=[...])."""
    results = [[] for _ in range(80)]
    for key, dets in by_class.items():
        results[int(key[1:])] = dets
    return results


def test_cups_and_bottles_found_biggest_first():
    lb = letterbox_geometry(640, 640, 640)
    results = fake_results(
        c39=[[0.2, 0.1, 0.6, 0.2, 0.8]],               # bottle, narrow (0.1 wide)
        c41=[[0.5, 0.4, 0.9, 0.7, 0.7],                # cup, wide (0.3 wide): closest
             [0.1, 0.1, 0.2, 0.2, 0.2]],               # cup, below threshold
        c0=[[0.0, 0.0, 1.0, 1.0, 0.99]],               # person: not an item
        c40=[[0.0, 0.0, 1.0, 1.0, 0.99]],              # wine glass: not asked for
    )
    items = items_from_results(results, lb, threshold=0.4)
    assert [it.label for it in items] == ["cup", "bottle"]
    assert items[0].width == pytest.approx(0.3)
    assert items[0].bottom == pytest.approx(0.9)


def test_no_items():
    lb = letterbox_geometry(640, 480, 640)
    assert items_from_results([], lb, 0.4) == []
    assert items_from_results(fake_results(), lb, 0.4) == []


def test_item_offset():
    assert Item("cup", 0.9, (0.0, 0.5, 0.2, 0.8)).offset == pytest.approx(-0.8)   # far left
    assert Item("cup", 0.9, (0.45, 0.5, 0.55, 0.8)).offset == pytest.approx(0.0)  # ahead
