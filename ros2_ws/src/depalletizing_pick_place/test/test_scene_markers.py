"""Tests for RViz scene marker geometry (A3)."""

from pathlib import Path

import pytest
import yaml

from depalletizing_pick_place.visualization.scene_markers import (
    load_scene_geometry,
    scene_markers,
)


ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def scene_data():
    return yaml.safe_load((ROOT / 'config/scene.yaml').read_text())


def test_scene_markers_include_pallet_parts_and_shredder():
    scene = load_scene_geometry(ROOT / 'config/scene.yaml')
    markers = scene_markers(scene)
    namespaces = {m.namespace for m in markers}
    assert 'scene_pallet' in namespaces
    assert 'scene_parts' in namespaces
    assert 'scene_part_labels' in namespaces
    assert 'scene_shredder_slot' in namespaces
    assert 'scene_shredder_body' in namespaces
    assert all(m.action == 'add' for m in markers)
    assert len([m for m in markers if m.namespace == 'scene_parts']) == 2


def test_pallet_marker_uses_bottom_z_and_metres(scene_data):
    scene = load_scene_geometry(ROOT / 'config/scene.yaml')
    pallet = [m for m in scene_markers(scene) if m.namespace == 'scene_pallet'][0]
    p = scene_data['pallet']
    assert pallet.position == pytest.approx((p['x'] / 1000, p['y'] / 1000,
                                             (p['z'] + p['height'] / 2) / 1000))
    assert pallet.scale == pytest.approx((p['length'] / 1000, p['width'] / 1000,
                                          p['height'] / 1000))


def test_part_marker_uses_top_face_height(scene_data):
    scene = load_scene_geometry(ROOT / 'config/scene.yaml')
    markers = scene_markers(scene)
    parts = [m for m in markers if m.namespace == 'scene_parts']
    labels = {m.id: m.text for m in markers if m.namespace == 'scene_part_labels'}
    assert set(labels.values()) == {'3', '4'}
    part4_id = next(mid for mid, text in labels.items() if text == '4')
    p4 = next(m for m in parts if m.id == part4_id)
    cfg = next(p for p in scene_data['parts'] if p['tag'] == '4')
    dims = scene_data['parts_by_tag']['4']
    pallet_top = scene_data['pallet']['z'] + scene_data['pallet']['height']
    top_z = pallet_top + dims['height']
    assert p4.position == pytest.approx((cfg['x'] / 1000, cfg['y'] / 1000,
                                         (top_z - dims['height'] / 2) / 1000))
    assert p4.scale == pytest.approx((dims['length'] / 1000, dims['width'] / 1000,
                                      dims['height'] / 1000))


def test_shredder_slot_is_tilted_and_centred(scene_data):
    scene = load_scene_geometry(ROOT / 'config/scene.yaml')
    slot = [m for m in scene_markers(scene) if m.namespace == 'scene_shredder_slot'][0]
    s = scene_data['shredder']
    assert slot.position == pytest.approx((s['x'] / 1000, s['y'] / 1000,
                                           (s['z'] + s['height']) / 1000))
    assert slot.scale[:2] == pytest.approx((s['slot_length'] / 1000,
                                            s['slot_width'] / 1000))
    import math
    half = math.radians(s['slot_tilt']) / 2
    assert slot.orientation == pytest.approx((math.sin(half), 0.0, 0.0, math.cos(half)))


def test_invalid_scene_rejected(tmp_path):
    bad = tmp_path / 'scene.yaml'
    bad.write_text('pallet: {}\n')
    with pytest.raises(ValueError):
        load_scene_geometry(bad)
