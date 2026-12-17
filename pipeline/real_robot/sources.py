"""Validate the published session and its identity in every saved plan."""

from pathlib import Path

from control.hardware.trajectory_contract import read_json, sha256
from perception.sessions import (load_session_published_jaws, load_session_region,
                                 load_session_robot_observation,
                                 load_session_scan_transform_chain)
from pipeline.parameters import parse_parameters
from planning.__main__ import build_argparser
from planning.config import resolve_pose_angles

STANDOFFS = (0, 1, 2, 3)


def load_settings(path):
    parser = build_argparser()
    parser.add_argument('--standoffs-mm', nargs=len(STANDOFFS), type=int, required=True)
    try:
        args = parse_parameters(parser, ['--params', str(path)])
    except SystemExit as exc:
        raise ValueError(f'Invalid planning parameters in {path}') from exc
    fields = {'jaw', 'region', 'planning_mode', 'pose_angles_deg', 'standoffs_mm'}
    if args._file_parameters != fields or tuple(args.standoffs_mm) != STANDOFFS:
        raise ValueError(f'Expected only {sorted(fields)} with standoffs_mm={STANDOFFS}')
    if not args.pose_angles_deg:
        raise ValueError('Three pose angles are required')
    resolve_pose_angles(args.pose_angles_deg)
    return {name: getattr(args, name) for name in sorted(fields)}


def check_session(session, settings, *, offline=False):
    manifest = session / 'planning_input_manifest.json'
    digest = sha256(manifest)
    load_session_robot_observation(session)
    published_jaws = load_session_published_jaws(session)
    if settings['jaw'] not in published_jaws:
        raise ValueError(f"Session does not publish requested jaw: {settings['jaw']}")
    if not offline and set(published_jaws) != {'mandibular', 'maxillary'}:
        raise ValueError(
            'Full mode requires both mandibular and maxillary poses in the session; '
            'use --offline-self-collision for single-jaw sessions'
        )
    for jaw in published_jaws:
        load_session_scan_transform_chain(session, jaw)
    load_session_region(session, settings['jaw'], settings['region'])
    return digest


def check_plan(directory, session, settings, mm, mode, digest):
    request = read_json(directory / 'request.json')
    plan = read_json(directory / 'planning_report.json')
    source = request['perception_session']
    if (source != plan['perception_session'] or Path(source['session_root']).resolve() != session
            or source['manifest_file']['sha256'] != digest or source['jaw'] != settings['jaw']
            or source['region'] != settings['region'] or plan['region'] != settings['region']):
        raise ValueError('Session or region mismatch')
    cfg = request['config']
    if (cfg != plan['config'] or cfg['standoff_mm'] != mm or plan['standoff_mm'] != mm
            or cfg['motion_mode'] != ('contact' if mm == 0 else 'non-contact')
            or cfg['planning_mode'] != settings['planning_mode'] or cfg['orientation_audit'] != 'strict'
            or cfg['check_mode'] != mode or plan['check_mode'] != mode
            or [cfg['tilt_deg'], cfg['tilt_azimuth_deg'], request['sweep_options']['fixed_roll_deg']]
            != settings['pose_angles_deg']):
        raise ValueError('Planning parameters differ from this batch')
    if mode == 'full':
        if not (plan['execution_ready'] is True and plan['fast_dynamics_verified'] is True
                and plan['status'] == plan['path_kind']):
            raise ValueError('Full planning or dynamics failed')
    elif plan['status'] != 'self_collision_verified' or plan['self_collision_verified'] is not True:
        raise ValueError('Self-collision validation failed')
    if sha256(directory / 'trajectory.npz') != plan['trajectory_file']['sha256']:
        raise ValueError('Timed trajectory fingerprint mismatch')
    return plan
