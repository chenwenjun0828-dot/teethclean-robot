"""Replay three independent mandibular geometry previews in one MuJoCo window."""
import argparse
from itertools import groupby
import json
from pathlib import Path

import mujoco
import numpy as np

from perception.regions.names import REGION_ORDER

from .view import bounded_curves, load_scene, make_camera, positive, show


REGIONS = REGION_ORDER[3:]


def validate_segment_order(labels):
    if tuple(region for region, _ in groupby(labels)) not in (REGIONS, REGION_ORDER[:3]):
        raise ValueError('Expected three ordered mandibular regions on the same side')


class PreviewPlaylist:
    """Viewer clock only. Each plan retains its original timing and interpolator."""

    def __init__(self, plans, labels=REGIONS):
        self.plans = plans
        self.labels = labels
        self.starts = np.r_[0., np.cumsum([p.duration for p in plans])]
        self.duration = float(self.starts[-1])
        self.times = np.concatenate([p.times[int(i > 0):]+self.starts[i] for i, p in enumerate(plans)])
        for a, b in zip(plans, plans[1:]):
            end, start = a.sample(a.duration), b.sample(0.)
            if (list(a.joint_names) != list(b.joint_names) or
                    not np.allclose(end['q'], start['q'], atol=1e-8, rtol=0) or
                    any(not np.allclose(s[k], 0., atol=1e-8, rtol=0)
                        for s in (end, start) for k in ('dq', 'ddq'))):
                raise ValueError('Preview segments must meet at the same stopped joint pose')

    def sample(self, time_s):
        if not 0 <= time_s <= self.duration:
            raise ValueError('Time outside preview')
        i = min(int(np.searchsorted(self.starts, time_s, side='right'))-1, len(self.plans)-1)
        state = self.plans[i].sample(time_s-self.starts[i])
        return dict(state, phase=f'PREVIEW ONLY: {self.labels[i]} / {state["phase"]}')


def load_segments(root):
    from planning.infrastructure.io import fingerprint
    from planning.infrastructure.robot import Robot
    from planning.infrastructure.trajectory import Trajectory
    from planning.session import rebuild_session_simulation
    from .view import preview_curves
    summary = json.loads((root/'summary.json').read_text(encoding='utf-8'))
    validate_segment_order(item['region'] for item in summary['segments'])
    inner = summary.get('kind') == 'inner_single_pass'
    cycle = inner or summary.get('kind') == 'outer_single_pass'
    plans, labels, curves = [], [], []
    for item in summary['segments']:
        folder = root/item['region']/str(item['start'])
        report = json.loads((folder/'audit.json').read_text(encoding='utf-8'))
        path = folder/'preview.npz'
        if (report['region'] != item['region'] or report['planning_mode'] != 'local_surface'
                or not report['simulation_only'] or report['execution_ready'] or not report['non_contact']
                or not report['audit']['passed'] or not report['audit']['collision_checked']
                or not report['audit']['minimum_clearance_mm'] > 0
                or fingerprint(path)['sha256'] != report['trajectory']['sha256']
                or fingerprint(folder/'audit.json')['sha256'] != item['audit_sha256']):
            raise ValueError(f'Invalid segment preview: {folder}')
        plan = Trajectory.load(path)
        if not plans:
            _, model, data, _, jaws, _ = rebuild_session_simulation(report['session'])
            robot = Robot(model, data)
            for i in range(model.ngeom):
                if 'chair' in model.geom(i).name:
                    model.geom_rgba[i, 3] = 0.
        if (report['session']['jaw_transforms_world_m'] != {k: v.tolist() for k,v in jaws.items()}
                or plan.joint_names != robot.joint_names
                or (not cycle and not np.allclose(plan.joints[[0,-1]], robot.home, rtol=0, atol=1e-8))):
            raise ValueError('Segment world or joint reference changed')
        plans.append(plan)
        labels.append(item['region'])
        curves.extend(preview_curves({}, jaws['mandibular'], plan, robot, report))
    if cycle:
        from planning.motion_planning.outer_sweep import validate_cycle
        if tuple(labels) != (REGIONS if inner else REGION_ORDER[:3]):
            raise ValueError('Expected one sweep per region on the selected side')
        validate_cycle(plans, robot, inner=inner)
    return (model, data, robot, dict(preview_curves=bounded_curves(curves)), {}, jaws['mandibular'],
            PreviewPlaylist(plans, labels), summary)


def load_preview(root):
    plans, curves = [], []
    for region in REGIONS:
        scene = load_scene(root/region)
        report = scene[-1]
        if (report.get('region') != region or report.get('status') != 'geometry_only_verified'
                or report.get('check_mode') != 'geometry_only' or report.get('execution_ready')
                or report.get('perception_session', {}).get('jaw') != 'mandibular'):
            raise ValueError(f'Expected verified mandibular geometry preview: {region}')
        if not plans:
            first = scene
        else:
            for key in ('world_from_scan_m', 'scene_tooth_transforms', 'scene_qpos',
                        'robot_mount_position_m', 'robot_mount_quaternion'):
                if report[key] != first[-1][key]:
                    raise ValueError(f'Incompatible preview scene: {key}')
        plans.append(scene[-2])
        curves.extend(scene[3]['preview_curves'])
    geometry = dict(first[3], preview_curves=bounded_curves(curves))
    return (*first[:3], geometry, *first[4:6], PreviewPlaylist(plans), first[-1])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, required=True)
    parser.add_argument('--segments', action='store_true', help='Read a sampled non-contact preview playlist')
    parser.add_argument('--speed', type=positive, default=5.)
    parser.add_argument('--distance', type=positive, default=.20)
    parser.add_argument('--paused', action='store_true')
    parser.set_defaults(waypoint=None)
    args = parser.parse_args()
    scene = load_segments(args.root) if args.segments else load_preview(args.root)
    camera = make_camera(scene[3], scene[5], distance=args.distance)
    options = mujoco.MjvOption()
    options.geomgroup[3] = 0
    options.sitegroup[:] = 0
    scene[0].vis.map.znear = .0001
    print('Non-contact preview only. Sampled collision checks; no dynamics validation.' if args.segments
          else 'Geometry preview only. No collision or dynamics validation.', flush=True)
    show(scene, camera, options, args, 0.)


if __name__ == '__main__':
    main()
