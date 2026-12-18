"""Normalized, session-specific mandibular sweep parameters."""
import json
import math

from perception.sessions import DEFAULT_SESSION, DEFAULT_SESSION_CAMERA_FRAME
from .config import Config
from .pose_search.outer_profile import INNER_ANGLES, OUTER_ANGLES, profile

SIDES = {'inner': INNER_ANGLES, 'outer': OUTER_ANGLES}


def _unique(pairs):
    if len(dict(pairs)) != len(pairs):
        raise ValueError('Duplicate region or parameter')
    return dict(pairs)


def cycle_parameters(side, values=None, *, speed_mm_s=1., transfer_speed_mm_s=150., check_mode='full'):
    if DEFAULT_SESSION.name != '20261130_162655':
        raise ValueError('Unexpected session for mandibular profiles')
    defaults = SIDES[side]
    if values is None:
        values = {k: dict(pose_angles_deg=list(v), standoff_mm=1.) for k,v in defaults.items()}
    if not isinstance(values, dict) or set(values) != set(defaults):
        raise ValueError(f'Expected exactly {list(defaults)}')
    regions = {}
    for region in defaults:
        row = values[region]
        if not isinstance(row, dict) or set(row) != {'pose_angles_deg', 'standoff_mm'}:
            raise ValueError(f'{region}: expected pose_angles_deg and standoff_mm')
        angles, gap = row['pose_angles_deg'], row['standoff_mm']
        if (not isinstance(angles, list) or len(angles) != 3 or
                any(type(x) not in (int, float) or abs(x)>180 or not math.isfinite(x) for x in [*angles,gap])):
            raise ValueError(f'Invalid numeric parameters for {region}')
        profile(region, 0., gap)
        regions[region] = dict(pose_angles_deg=list(map(float, angles)), standoff_mm=float(gap))
    params = dict(side=side, regions=regions, speed_mm_s=speed_mm_s,
                  transfer_speed_mm_s=transfer_speed_mm_s, check_mode=check_mode)
    region_config(params, next(iter(defaults)))
    return params


def region_config(params, region):
    row = params['regions'][region]
    return Config(region=region, planning_mode='local_surface', standoff_mm=row['standoff_mm'],
                  tilt_deg=row['pose_angles_deg'][0], tilt_azimuth_deg=row['pose_angles_deg'][1],
                  speed_mm_s=params['speed_mm_s'], transfer_speed_mm_s=params['transfer_speed_mm_s'],
                  check_mode=params['check_mode'], sweep_step_rad=.002)


def parse_cycle(args, supplied):
    allowed = {'cycle','params','region_params','planning_mode','motion_mode','perception_session',
               'session_camera_frame','check_mode','speed_mm_s','transfer_speed_mm_s','headless',
               'dry_run','out','jaw','execute'}
    explicit = set(args._file_parameters) | {v.split('=')[0][2:].replace('-', '_') for v in supplied
                                             if v.startswith('--')}
    if explicit-allowed:
        raise ValueError(f'Unsupported cycle parameters: {sorted(explicit-allowed)}')
    if (args.jaw != 'mandibular' or args.execute or ('planning_mode' in explicit and args.planning_mode != 'local_surface')
            or args.motion_mode not in (None,'non-contact') or args.session_camera_frame != DEFAULT_SESSION_CAMERA_FRAME
            or (args.perception_session and args.perception_session.resolve() != DEFAULT_SESSION.resolve())):
        raise ValueError('Cycles require non-contact local_surface mandibular simulation on the default session')
    sides = list(SIDES) if args.cycle == 'both' else [args.cycle]
    table = None
    if args.region_params:
        table = json.loads(args.region_params.read_text(encoding='utf-8-sig'), object_pairs_hook=_unique)
        selected = {region for side in sides for region in SIDES[side]}
        if not isinstance(table, dict) or set(table) not in (selected, set(INNER_ANGLES)|set(OUTER_ANGLES)):
            raise ValueError('Expected the selected side or all six regions')
    elif 'region_params' in explicit:
        raise ValueError('region_params must be a nonempty file path')
    result = []
    for side, regions in SIDES.items():
        if side in sides or (table and set(regions) <= table.keys()):
            params = cycle_parameters(side, {r: table[r] for r in regions} if table else None,
                                      speed_mm_s=args.speed_mm_s, transfer_speed_mm_s=args.transfer_speed_mm_s,
                                      check_mode=args.check_mode)
            if side in sides:
                result.append(params)
    return result
