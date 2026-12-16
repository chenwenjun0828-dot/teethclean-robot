"""Orchestrate independent session plans. All directories belong to a single run."""

from datetime import datetime
from pathlib import Path
from uuid import uuid4

from control.hardware.ros_export import export_plan
from control.hardware.trajectory_contract import read_json, write_json
from pipeline.simulation import PROJECT_ROOT
from planning import __main__ as planning_cli

from .sources import check_plan, check_session, load_settings
from .delivery import publish

CONFIG = PROJECT_ROOT / 'config/real_robot.json'
OUTPUT = PROJECT_ROOT / 'outputs/real_robot'


def plan_one(session, settings, mm, mode, directory):
    argv = ['--perception-session', str(session), '--out', str(directory),
            '--jaw', settings['jaw'], '--region', settings['region'],
            '--planning-mode', settings['planning_mode'], '--pose-angles-deg',
            *map(str, settings['pose_angles_deg']), '--standoff-mm', str(mm),
            '--check-mode', mode, '--orientation-audit', 'strict', '--headless']
    try:
        result = planning_cli.main(argv)
    except SystemExit as exc:
        raise ValueError('Planning rejected its arguments') from exc
    if result:
        for name in ('failure.json', 'planning_report.json'):
            if (directory / name).is_file():
                failure = read_json(directory / name)
                attempts = failure.get('attempts') or [{}]
                raise RuntimeError(failure.get('error') or attempts[-1].get('reason')
                                   or failure.get('status') or name)
        raise RuntimeError(f'Planning exited with {result}')


def run_batch(session, *, offline=False, output_root=OUTPUT, config=CONFIG):
    """Run one batch. offline=True selects the explicit partial check, never a fallback."""
    session = Path(session).resolve()
    run_id = datetime.now().strftime('%Y%m%d_%H%M%S') + '_' + uuid4().hex[:8]
    root = Path(output_root).resolve() / f'{session.name}_{run_id}'
    root.mkdir(parents=True, exist_ok=False)
    print(f'Run: {root}', flush=True)
    path = root / 'pipeline_report.json'
    mode = 'self_collision' if offline else 'full'
    report = dict(status='checking_input', session=str(session), check_mode=mode,
                  motion_sent=False, hardware_validated=False, trajectories=[])
    write_json(path, report)
    try:
        settings = report['parameters'] = load_settings(config)
        digest = report['manifest_sha256'] = check_session(session, settings)
        report['status'] = 'planning'
        for mm in settings['standoffs_mm']:
            name = f'standoff_{mm}mm'
            plan_dir = root / 'planning' / name
            item = dict(standoff_mm=mm, status='planning', plan=f'planning/{name}')
            report['trajectories'].append(item)
            write_json(path, report)
            print(f'Planning {mm} mm ({mode})', flush=True)
            try:
                plan_one(session, settings, mm, mode, plan_dir)
                plan = check_plan(plan_dir, session, settings, mm, mode, digest)
                item.update(status='exporting', planning_status=plan['status'],
                            motion_mode=plan['config']['motion_mode'])
                write_json(path, report)
                export = export_plan(plan_dir, root / 'ros_export' / name)
                item.update(export=f'ros_export/{name}', points=export['points'], duration_s=export['duration_s'],
                            execution_blockers=export['execution_blockers'], status='exported')
                if export['execution_blockers'] and not offline:
                    item.update(status='blocked', error=', '.join(export['execution_blockers']))
            except (ValueError, RuntimeError, OSError, KeyError, TypeError, ImportError) as exc:
                item.update(failed_stage=item['status'], status='failed', error=str(exc))
            write_json(path, report)
        if any(row['status'] != 'exported' for row in report['trajectories']):
            report.update(status='blocked', error='All four validated exports are required')
        else:
            report['status'] = 'packaging'
            write_json(path, report)
            package = publish(root, report)
            report.update(status='offline_unverified' if offline else 'package_created',
                          package=package.name)
    except (ValueError, RuntimeError, OSError, KeyError, TypeError, ImportError) as exc:
        report.update(failed_stage=report['status'], status='failed', error=str(exc))
    write_json(path, report)
    return root, report
