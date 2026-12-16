"""Prepare all four standoffs offline without connecting to ROS."""

import argparse
from pathlib import Path

from .workflow import run_batch


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('session', type=Path, help='Published optical session directory')
    parser.add_argument('--offline-self-collision', action='store_true',
                        help='Explicit offline compatibility test only, never releases a robot package')
    args = parser.parse_args(argv)
    root, report = run_batch(args.session, offline=args.offline_self_collision)
    print(f"Report: {root / 'pipeline_report.json'}")
    print(f"Session: {report['session']}  Region: {report.get('parameters', {}).get('region', '-')}")
    for item in report['trajectories']:
        print(f"{item['standoff_mm']} mm: {item['status']}  "
              f"{item.get('points', '-')} points  {item.get('duration_s', '-')} s  "
              f"{item.get('error', '')}")
    if report.get('package'):
        print(f"{report['status']}: {root / report['package']}")
    else:
        print(f"No package: {report['error']}")
    print('Offline only. No hardware validation or motion.')
    return 0 if report['status'] in ('package_created', 'offline_unverified') else 2


if __name__ == '__main__':
    raise SystemExit(main())
