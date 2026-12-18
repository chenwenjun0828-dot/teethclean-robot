"""Compatibility entry for single-side simulation and staged planning."""
import argparse
from pathlib import Path

from planning.cycle_config import SIDES, cycle_parameters
from planning.motion_planning.mandibular_cycle import assemble, generate


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', required=True, type=Path)
    parser.add_argument('--inner', action='store_true')
    parser.add_argument('--region', choices=[r for side in SIDES.values() for r in side])
    parser.add_argument('--assemble', action='store_true')
    args = parser.parse_args()
    params = cycle_parameters('inner' if args.inner else 'outer')
    if args.region:
        if args.assemble or args.region not in params['regions']:
            parser.error('Choose one region on the selected side without --assemble')
        generate(args.region, args.out, params)
        return
    if not args.assemble:
        args.out.mkdir(parents=True, exist_ok=False)
        for region in params['regions']:
            generate(region, args.out, params)
    assemble(args.out, args.inner, params)


if __name__ == '__main__':
    main()
