"""Prepare repeatable M4 acceptance inputs and empty records without running ROS."""

import argparse
from copy import deepcopy
import csv
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import random

import yaml

from depalletizing_interfaces.models import RobotPose
from depalletizing_interfaces.placement import plan_placement
from depalletizing_interfaces.reachability import check_pick_and_place, inverse_kinematics
from depalletizing_pick_place.camera.camera_geometry import is_point_visible
from depalletizing_pick_place.camera.camera_scene import parse_camera_scene
from depalletizing_pick_place.integration.scene_config import (
    load_m4_parameters, scene_parameters,
)


RESULT_FIELDS = (
    'case_id', 'part_id', 'status', 'detected', 'picked', 'aligned', 'released',
    'removed_from_scene', 'clean_end', 'no_motion_before_rejection',
    'j4_min_deg', 'j4_max_deg', 'expected_yaw_deg', 'observed_yaw_deg',
    'orientation_error_deg', 'evidence', 'notes',
)
SUCCESS_DEPENDENCIES = ['A3', 'A7', 'C6', 'C8', 'E12', 'E13', 'F14']


def preflight_scene(scene, motion_parameters):
    """Check generated routes with the existing planner and C8 reachability checker."""
    values = dict(motion_parameters)
    values.update(scene_parameters(scene))
    position = RobotPose(*(values[f'place_{axis}'] for axis in 'xyzr'))
    results = []
    for part in parse_camera_scene(scene).parts:
        pick = RobotPose(part.x, part.y, part.z, part.yaw)
        result, target, route = plan_placement(
            part, pick, position, values['slot_yaw'], values['slot_length'],
            values['slot_width'], values['approach_height'],
            clearance=values.get('transport_clearance', 50.0),
            gripper_max_opening=values['gripper_max_opening'])
        if result.success:
            result = check_pick_and_place(pick, target, route, values['approach_height'])
        angles = inverse_kinematics(pick.x, pick.y, pick.z, pick.r)
        results.append(dict(id=part.id, success=result.success, message=result.message,
                            error_code=result.error_code,
                            pick_j4_deg=None if angles is None else angles.j4))
    return results


def _random_parts(scene, rng, tags):
    """Sample visible, separated objects fully inside the pallet footprint."""
    pallet = scene['pallet']
    camera = parse_camera_scene(scene).camera
    for _ in range(100):
        parts, circles = [], []
        for tag in tags:
            size = scene['parts_by_tag'][tag]
            radius = math.hypot(size['length'], size['width']) / 2
            dx, dy = pallet['length'] / 2 - radius, pallet['width'] / 2 - radius
            if min(dx, dy) <= 0:
                raise ValueError('Part bounding circle does not fit the acceptance pallet')
            for _ in range(200):
                x = pallet['x'] + rng.uniform(-dx, dx)
                y = pallet['y'] + rng.uniform(-dy, dy)
                z = pallet['z'] + pallet['height'] + size['height']
                if (is_point_visible((x, y, z), camera)
                        and all(math.hypot(x - px, y - py) > radius + pr + 2.0
                                for px, py, pr in circles)):
                    parts.append(dict(tag=tag, x=x, y=y, yaw=rng.uniform(-90.0, 90.0)))
                    circles.append((x, y, radius))
                    break
            else:
                break
        if len(parts) == len(tags):
            return parts
    raise ValueError('Cannot sample three separated visible parts; review the scene dimensions')


def build_cases(scene, seed=73):
    """Return seeded success scenes and independently isolated rejection cases."""
    scene_parameters(scene)
    base = deepcopy(scene)
    if not {'3', '4'} <= base['parts_by_tag'].keys():
        raise ValueError('Acceptance scenes require the existing small tag 3 and long tag 4')
    if '5' in base['parts_by_tag']:
        raise ValueError('Tag 5 is reserved for the third acceptance object')
    base['parts_by_tag']['5'] = deepcopy(base['parts_by_tag']['3'])
    rng = random.Random(seed)
    cases = []

    def add(case_id, data, expected, requires, group='rejection', **extra):
        scene_parameters(data)
        cases.append(dict(case_id=case_id, scene=data, expected=expected,
                          requires=list(requires), group=group, **extra))

    for number in range(1, 11):
        data = deepcopy(base)
        data['parts'] = _random_parts(data, rng, ('3', '4', '5'))
        add(f'run_{number:02}', data, 'All three objects placed; live scene empty; clean end',
            SUCCESS_DEPENDENCIES, group='completion')
    single = deepcopy(cases[0]['scene'])
    single['parts'] = single['parts'][:1]
    add('single_part', deepcopy(single), 'One observed object placed and removed; clean end',
        SUCCESS_DEPENDENCIES, group='functional')
    outside = deepcopy(single)
    outside['camera']['y'] += 1000.0
    add('outside_view', outside, 'No detections; no movement or gripper command',
        ['B4', 'E12', 'F14'])
    unreachable = deepcopy(single)
    for section in ('pallet', 'camera'):
        unreachable[section].update(x=310.0, y=310.0)
    unreachable['parts'][0].update(x=310.0, y=310.0)
    add('unreachable', unreachable,
        'Visible part beyond arm reach; whole-route preflight rejects before first goal',
        ['C8', 'E12', 'F14'])
    for angle in (-200, -170, -140, 140, 170, 200):
        data = deepcopy(single)
        data['shredder']['yaw'] = float(angle)
        add(f'angle_{"minus" if angle < 0 else "plus"}_{abs(angle)}', data,
            'Execute a valid complete IK route or reject before motion if none exists',
            ['C8', 'D10', 'D11', 'F14'], group='angles', requested_yaw_deg=angle)
    too_long = deepcopy(single)
    too_long['parts_by_tag']['3']['length'] = max(
        too_long['shredder']['slot_length'] + 5.0,
        too_long['parts_by_tag']['3']['width'])
    add('too_long_for_slot', too_long,
        'Slot-fit rejection before first goal; rejected object displayed red',
        ['D10', 'A3', 'E12', 'F14'])
    too_wide = deepcopy(single)
    opening, slot = too_wide['gripper']['max_opening'], too_wide['shredder']
    if opening >= min(slot['slot_width'], slot['slot_length']):
        raise ValueError('Need gripper opening below slot sides to isolate width rejection')
    width = (opening + min(slot['slot_width'], slot['slot_length'])) / 2
    too_wide['parts_by_tag']['3'].update(
        width=width, length=max(width, too_wide['parts_by_tag']['3']['length']))
    add('too_wide_for_gripper', too_wide,
        'Fits slot but exceeds gripper opening; reject before first goal',
        ['A9', 'E12', 'F14'])
    add('source_loss', deepcopy(single),
        'After stopping fresh snapshots, a new start is rejected without motion',
        ['B4', 'E12', 'F14'], group='source')
    # At J1=-100 degrees these part headings are already in (-90, 90].
    # r=70 gives J4=170 (invalid); r=40 gives J4=140 (valid control).
    # Move the camera/pallet too, so both objects remain visible/on the pallet.
    x, y = 200.0 * math.cos(math.radians(-100)), 200.0 * math.sin(math.radians(-100))
    for name, yaw, j4, expected in (
        ('joint_limit_rejection', 70.0, 170.0,
         'J4 exceeds its limit at the pick; reject before any movement or gripper command'),
        ('joint_limit_control', 40.0, 140.0,
         'Same position with valid J4; complete route passes reachability preflight'),
    ):
        data = deepcopy(single)
        for section in ('pallet', 'camera'):
            data[section].update(x=x, y=y)
        data['parts'][0].update(x=x, y=y, yaw=yaw)
        add(name, data, expected, ['C8', 'D10', 'F14'],
            group='rejection' if name.endswith('rejection') else 'functional',
            expected_pick_j4_deg=j4)
    return cases


def prepare_acceptance(scene_file, motion_config, output, *, revision, source_state, seed=73):
    """Create a new evidence directory, preserving inputs and leaving every outcome unrun."""
    output = Path(output)
    if output.exists():
        raise FileExistsError(f'Refusing to overwrite an existing acceptance directory: {output}')
    scene_file, motion_config = Path(scene_file), Path(motion_config)
    scene_bytes, motion_bytes = scene_file.read_bytes(), motion_config.read_bytes()
    parameters = load_m4_parameters(motion_config, scene_file)
    cases = build_cases(yaml.safe_load(scene_bytes), seed)
    preflights = {case['case_id']: preflight_scene(case['scene'], parameters) for case in cases}
    for case in cases:
        if case['group'] == 'completion':
            for result in preflights[case['case_id']]:
                if not result['success']:
                    raise ValueError(
                        f'{case["case_id"]}, part {result["id"]}: '
                        f'acceptance success scene failed preflight: {result["message"]}')
    output.mkdir(parents=True)
    (output / 'input_scene.yaml').write_bytes(scene_bytes)
    (output / 'motion.yaml').write_bytes(motion_bytes)
    manifest = dict(
        schema_version=1, mode='simulation', created_at=datetime.now(timezone.utc).isoformat(),
        revision=revision, source_state=source_state, seed=seed,
        status='prepared_not_executed', integration_suite='not_verified',
        input_scene_sha256=hashlib.sha256(scene_bytes).hexdigest(),
        motion_sha256=hashlib.sha256(motion_bytes).hexdigest(),
        criterion=dict(runs=10, parts_per_run=3, required_successes=27, total_parts=30,
                       orientation_tolerance_deg=None, approval='not_confirmed',
                       rejection_cases='all required; unknown or blocked does not pass'),
        dependency_evidence={name: 'not_verified' for name in sorted({
            name for case in cases for name in case['requires']})}, cases=[],
    )
    rows = []
    for case in cases:
        entry = {key: value for key, value in case.items() if key != 'scene'}
        entry['reachability_preflight'] = preflights[case['case_id']]
        data = case['scene']
        entry.update(status='not_run', scene_file=None, scene_sha256=None)
        ids = ['3']
        if data is not None:
            content = yaml.safe_dump(data, sort_keys=False).encode('utf-8')
            name = case['case_id'] + '.yaml'
            (output / name).write_bytes(content)
            entry.update(scene_file=name, scene_sha256=hashlib.sha256(content).hexdigest())
            ids = [part.id for part in parse_camera_scene(data).parts]
        else:
            entry['status'] = 'blocked'
        entry['part_ids'] = ids
        manifest['cases'].append(entry)
        rows.extend(dict(case_id=case['case_id'], part_id=part_id, status=entry['status'])
                    for part_id in ids)
    (output / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n', encoding='utf-8')
    with (output / 'results.csv').open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=RESULT_FIELDS)
        writer.writeheader()
        writer.writerows(rows)
    return manifest


def main(argv=None):
    """Prepare simulation fixtures and empty records; never start nodes or robot services."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scene-file', required=True)
    parser.add_argument('--motion-config', required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--revision', required=True, help='Actual source revision or unknown')
    parser.add_argument('--source-state', choices=['clean', 'dirty', 'unknown'], required=True)
    parser.add_argument('--seed', type=int, default=73)
    args = parser.parse_args(argv)
    try:
        manifest = prepare_acceptance(
            args.scene_file, args.motion_config, args.output, revision=args.revision,
            source_state=args.source_state, seed=args.seed)
    except (OSError, ValueError, yaml.YAMLError) as error:
        parser.exit(1, f'{error}\n')
    print(f'Prepared {len(manifest["cases"])} cases in {args.output}; no runs executed.')


if __name__ == '__main__':
    main()
