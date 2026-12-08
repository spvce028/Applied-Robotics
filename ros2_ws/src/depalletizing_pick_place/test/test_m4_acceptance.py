"""Validate acceptance fixtures and ensure preparation cannot fabricate successful runs."""

from copy import deepcopy
import csv
import hashlib
import json
import math
from pathlib import Path

import pytest
import yaml

from depalletizing_interfaces.placement import part_fits_gripper, part_fits_slot
from depalletizing_pick_place.camera.camera_geometry import is_point_visible
from depalletizing_pick_place.camera.camera_scene import parse_camera_scene
from depalletizing_pick_place.integration.scene_config import scene_parameters
from depalletizing_pick_place.tools.m4_acceptance import build_cases, prepare_acceptance


ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def scene():
    """Load the real shared configuration as input to the acceptance preparation."""
    return yaml.safe_load((ROOT / 'config/scene.yaml').read_text())


def test_ten_repeatable_runs_use_three_distinct_visible_nonoverlapping_objects(scene):
    """Keep the 30-object denominator valid and physically separate the initial footprints."""
    before = deepcopy(scene)
    cases = build_cases(scene)
    runs = [case for case in cases if case['group'] == 'completion']
    assert len(runs) == 10
    assert scene == before
    assert cases == build_cases(scene)
    assert runs != [case for case in build_cases(scene, seed=74) if case['group'] == 'completion']
    assert len({tuple((p['x'], p['y'], p['yaw']) for p in case['scene']['parts'])
                for case in runs}) == 10
    for case in runs:
        data = case['scene']
        observed = parse_camera_scene(data)
        assert {part.id for part in observed.parts} == {'3', '4', '5'}
        assert len({part.length for part in observed.parts}) == 2
        circles = []
        for part in observed.parts:
            assert is_point_visible((part.x, part.y, part.z), observed.camera)
            radius = math.hypot(part.length, part.width) / 2
            assert abs(part.x - data['pallet']['x']) + radius <= data['pallet']['length'] / 2
            assert abs(part.y - data['pallet']['y']) + radius <= data['pallet']['width'] / 2
            assert all(math.hypot(part.x - x, part.y - y) > radius + r + 2.0
                       for x, y, r in circles)
            circles.append((part.x, part.y, radius))


def test_rejection_fixtures_isolate_visibility_reach_slot_and_gripper(scene):
    """Reject for the intended reason instead of inadvertently hiding every bad part."""
    cases = {case['case_id']: case for case in build_cases(scene)}
    outside = parse_camera_scene(cases['outside_view']['scene'])
    assert all(not is_point_visible((p.x, p.y, p.z), outside.camera) for p in outside.parts)
    unreachable = parse_camera_scene(cases['unreachable']['scene'])
    part = unreachable.parts[0]
    assert is_point_visible((part.x, part.y, part.z), unreachable.camera)
    assert abs(part.x) < 320 and abs(part.y) < 320
    assert math.hypot(part.x, part.y) > 400
    for case_id, slot_fits, gripper_fits in [
        ('too_long_for_slot', False, True), ('too_wide_for_gripper', True, False),
    ]:
        data = cases[case_id]['scene']
        observed = parse_camera_scene(data)
        part = observed.parts[0]
        assert is_point_visible((part.x, part.y, part.z), observed.camera)
        assert part_fits_slot(part.length, part.width, data['shredder']['slot_length'],
                              data['shredder']['slot_width']) is slot_fits
        assert part_fits_gripper(part.width, data['gripper']['max_opening']) is gripper_fits


def test_angle_cases_preserve_requested_angles_without_claiming_joint_limit_verdict(scene):
    """Keep normalization tests distinct from the pending full-route IK fixture."""
    cases = build_cases(scene)
    angles = [case for case in cases if case['group'] == 'angles']
    assert {case['requested_yaw_deg'] for case in angles} == {-200, -170, -140, 140, 170, 200}
    for case in angles:
        raw = case['requested_yaw_deg']
        assert case['scene']['shredder']['yaw'] == raw
        assert -180 < scene_parameters(case['scene'])['slot_yaw'] <= 180
        assert 'C8' in case['requires']
    joint = next(case for case in cases if case['case_id'] == 'joint_limit_rejection')
    assert joint['scene'] is None
    assert 'verified route fixture' in joint['blocker']


def test_preparation_preserves_inputs_hashes_and_only_creates_unrun_records(tmp_path):
    """Record provenance and block missing evidence without inventing successful results."""
    scene_path = ROOT / 'config/scene.yaml'
    motion_path = ROOT / 'config/simulation.yaml'
    before = scene_path.read_bytes(), motion_path.read_bytes()
    output = tmp_path / 'evidence with spaces'
    manifest = prepare_acceptance(scene_path, motion_path, output,
                                  revision='test-revision', source_state='dirty')
    assert (scene_path.read_bytes(), motion_path.read_bytes()) == before
    assert (output / 'input_scene.yaml').read_bytes() == before[0]
    assert (output / 'motion.yaml').read_bytes() == before[1]
    assert manifest['input_scene_sha256'] == hashlib.sha256(before[0]).hexdigest()
    assert manifest['motion_sha256'] == hashlib.sha256(before[1]).hexdigest()
    assert json.loads((output / 'manifest.json').read_text()) == manifest
    assert manifest['revision'] == 'test-revision'
    assert manifest['source_state'] == 'dirty'
    assert manifest['status'] == 'prepared_not_executed'
    assert manifest['integration_suite'] == 'not_verified'
    assert manifest['criterion']['orientation_tolerance_deg'] is None
    assert manifest['criterion']['total_parts'] == 30
    assert set(manifest['dependency_evidence'].values()) == {'not_verified'}
    assert len(manifest['cases']) == 23
    for case in manifest['cases']:
        if case['scene_file']:
            content = (output / case['scene_file']).read_bytes()
            assert case['scene_sha256'] == hashlib.sha256(content).hexdigest()
            scene_parameters(yaml.safe_load(content))
    with (output / 'results.csv').open(newline='') as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == 43
    assert {row['status'] for row in rows} == {'not_run', 'blocked'}
    assert all(row['picked'] == row['orientation_error_deg'] == row['evidence'] == ''
               for row in rows)


def test_existing_evidence_is_never_overwritten(tmp_path):
    """Preserve an earlier session even when the operator reuses its output path."""
    evidence = tmp_path / 'existing'
    evidence.mkdir()
    marker = evidence / 'results.csv'
    marker.write_text('previous results\n')
    with pytest.raises(FileExistsError):
        prepare_acceptance(ROOT / 'config/scene.yaml', ROOT / 'config/simulation.yaml',
                           evidence, revision='test', source_state='clean')
    assert marker.read_text() == 'previous results\n'


def test_bad_input_creates_no_partial_evidence_directory(tmp_path):
    """Reject invalid shared input before any result directory is created."""
    path = tmp_path / 'invalid.yaml'
    path.write_text('[]')
    output = tmp_path / 'should-not-exist'
    with pytest.raises(ValueError):
        prepare_acceptance(path, ROOT / 'config/simulation.yaml', output,
                           revision='test', source_state='unknown')
    assert not output.exists()
