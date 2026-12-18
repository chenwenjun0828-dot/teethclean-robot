"""Stage authorized side cycles and optional independent returns; no hardware IO."""
import argparse
from pathlib import Path
from tempfile import TemporaryDirectory

from control.hardware.cycle_export import export_verified_segments
from control.hardware.ros_export import export_plan
from control.hardware.trajectory_contract import execution_blockers, load_bundle, read_json, sha256, write_json
from planning.cycle_config import SIDES
from planning.infrastructure.io import verify_fingerprints
from planning.motion_planning.mandibular_cycle import model_sources
from .delivery import SCRIPT, UR_RTDE_SCRIPT, file_record, pack_one


def batch_paths(include_regions):
    for side, regions in SIDES.items():
        yield side, side, None
        if include_regions:
            for region in regions:
                yield 'regions/'+region, side, region


def diagnostic_blockers(root):
    reasons = {}
    for name, side, region in batch_paths(True):
        issues = {'diagnostic_only'}
        for label in ([region] if region else SIDES[side]):
            path = root/'regions'/label/'report.json'
            if not path.is_file():
                issues.add('missing_report:'+label)
                continue
            session = read_json(path).get('session', {})
            if session.get('opposing_jaw_measured') is not True:
                issues.add('missing_opposing_jaw')
            if session.get('camera_frame_status') != 'live_tf_verified':
                issues.add('live_tf_unverified')
            if session.get('tcp_orientation_measured') is not True:
                issues.add('tcp_orientation_unverified')
            if session.get('robot_execution_allowed') is not True:
                issues.add('source_not_authorized')
        reasons[name] = sorted(issues)
    return reasons


def check_sources(root, include_regions=False):
    identity = None
    hashes = []
    models = model_sources()
    for side, regions in SIDES.items():
        source = root/side
        params = read_json(source/'cycle_parameters.json')
        if params['side'] != side or set(params['regions']) != set(regions) or params['check_mode'] != 'full':
            raise ValueError('Expected complete full cycle: '+side)
        folders = [(r, source/r/'0') for r in regions]
        if include_regions:
            folders.extend((r, root/'regions'/r) for r in regions)
        for region, folder in folders:
            request = read_json(folder/'request.json')
            session = request['perception_session']
            if (session.get('opposing_jaw_measured') is not True
                    or set(session['jaw_transforms_world_m']) != {'mandibular', 'maxillary'}):
                raise ValueError('Missing measured opposing jaw: '+region)
            if (session.get('robot_execution_allowed') is not True
                    or session.get('camera_frame_status') != 'live_tf_verified'):
                raise ValueError('Unauthorized session or unverified TF: '+region)
            if any(request.get(k) != v for k,v in models.items()):
                raise ValueError('Changed scene, robot or tool: '+region)
            if include_regions:
                plan = read_json(folder/'planning_report.json')
                if (request['region'] != region or session['region'] != region or plan['region'] != region
                        or session['jaw'] != 'mandibular' or plan['perception_session'] != session
                        or session.get('tcp_orientation_measured') is not True
                        or plan['config'] != request['config'] or plan['config']['motion_mode'] != 'non-contact'
                        or plan['fast_dynamics_verified'] is not True
                        or plan['trajectory_file']['sha256'] != sha256(folder/'trajectory.npz')):
                    raise ValueError('Inconsistent verified plan: '+region)
                verify_fingerprints(plan)
            verify_fingerprints(request)
            hashes.extend(sha256(folder/name) for name in ('request.json', 'planning_report.json', 'trajectory.npz'))
            current = [session[k] for k in ('session_id', 'manifest_file', 'jaw_transforms_world_m',
                                             'T_world_controller_base_m', 'robot_joint_positions_rad')]
            current.extend(request[k] for k in ('scene', 'robot_model', 'oral_settings', 'tool',
                                                'selected_robot_mount_position_m'))
            if include_regions:
                current.extend(session[k] for k in ('tcp_flange_mm', 'tcp_quat_wxyz', 'tcp_fit'))
            if identity is not None and current != identity:
                raise ValueError('Changed cycle source: '+region)
            identity = current
        hashes.extend(sha256(source/name) for name in ('cycle_parameters.json', 'summary.json'))
    return identity, hashes


def publish_cycles(root, output, slowdown=1., *, include_regions=False):
    output.mkdir(parents=True, exist_ok=False)
    report = dict(schema=1, kind='mandibular_cycles', status='blocked', motion_sent=False,
                  hardware_execution_ready=False, trajectories=[])
    try:
        if include_regions and (root/'inputs.json').is_file():
            report['blocked_paths'] = diagnostic_blockers(root)
            raise ValueError('Cannot publish diagnostic plans; verified full plans required')
        identity = check_sources(root, include_regions)
        if include_regions:
            report.update(kind='mandibular_eight', source_sha256=identity[1])
        with TemporaryDirectory(dir=output) as tmp:
            stage = Path(tmp)
            package = stage/'robot_package'
            digests = set()
            for name, side, region in batch_paths(include_regions):
                bundle = stage/'evidence'/name
                if region is None:
                    export_plan(root/side, bundle, slowdown=slowdown)
                else:
                    export_verified_segments(root/side, [root/name], bundle, dict(slowdown=slowdown),
                                             independent=region)
                path = bundle/'trajectory.json'
                curve, audit, _ = load_bundle(path)
                if (execution_blockers(curve, audit) or audit['rate_audit']['passed'] is not True
                        or audit['dynamics']['status'] != 'completed'
                        or not audit['dynamics']['minimum_actual_clearance_mm'] > 0):
                    raise ValueError('Cycle audit failed: '+name)
                record = pack_one(path, package, name, curve, False)
                if record['sha256'] in digests:
                    raise ValueError('Duplicate trajectory: '+name)
                digests.add(record['sha256'])
                report['trajectories'].append(dict(side=side, trajectory=record, points=len(curve.times),
                    duration_s=curve.duration, rate_audit=audit['rate_audit'],
                    export_sha256=audit['trajectory_sha256'], manifest_sha256=audit['manifest_sha256']))
                if include_regions:
                    report['trajectories'][-1].update(name=name, export_report_sha256=sha256(bundle/'export_report.json'))
            if check_sources(root, include_regions) != identity:
                raise ValueError('Sources changed during packaging')
            report['scripts'] = [file_record(package, package/name) for name in (SCRIPT, UR_RTDE_SCRIPT)]
            write_json(package/'delivery_manifest.json', dict(report, status='offline_checks_passed'))
            (stage/'evidence').rename(output/'evidence')
            package.rename(output/'robot_package')
            report['status'] = 'offline_checks_passed'
    except Exception as exc:
        report.update(error=str(exc), trajectories=[])
        raise
    finally:
        write_json(output/'cycle_report.json', report)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('--plans', required=True, type=Path)
    parser.add_argument('--out', required=True, type=Path)
    parser.add_argument('--slowdown', type=float, default=1.)
    parser.add_argument('--include-regions', action='store_true', help='Require all six independent round trips too')
    args = parser.parse_args()
    try:
        publish_cycles(args.plans, args.out, args.slowdown, include_regions=args.include_regions)
    except (ValueError, KeyError, OSError) as exc:
        parser.exit(2, f'Export blocked: {exc}\n')
