"""Plan robot motion using a continuous gingival region emitted by perception."""
from dataclasses import asdict, replace
from pathlib import Path
from time import perf_counter
import numpy as np
from planning.infrastructure.io import ROOT, dump, fingerprint, body_transform, validate_transform
from planning.infrastructure.robot import Robot
from planning.infrastructure.collision import CollisionChecker, NoCollisionChecker, SelfCollisionChecker
from planning.infrastructure.mount import apply_mount_position
from pipeline.oral import jaw_overrides, load_jaw_settings
from .config import Config, SweepOptions, continuous_path_kind
from perception.regions import PreparedRegion
from .motion_planning.continuous import plan_sweep
from .motion_planning.validation import validate


def run_cycles(cycles, output):
    from .motion_planning.mandibular_cycle import generate, assemble
    from control.hardware.cycle_export import export_preview
    for params in cycles:
        root = output/params['side']
        root.mkdir(parents=True, exist_ok=False)
        print(f"{params['side']}: {params['check_mode']}, simulation only; output: {root}", flush=True)
        dump(root/'cycle_parameters.json', params)
        for region in params['regions']:
            generate(region, root, params)
        if params['check_mode'] == 'full':
            assemble(root, params['side'] == 'inner', params)
            export_preview(root)
        else:
            dump(root/'diagnostic.json', dict(status='diagnostic_only', simulation_only=True,
                 execution_ready=False, robot_execution_allowed=False, cycle=params))
            print(root/'diagnostic.json', 'diagnostic only; no execution or trajectory export', flush=True)


def run(inputs, output, cfg=None, export_geometry_only=False, mount_position_m=None,
        world_from_scan=None, sweep_options=None, model_data=None, jaw_opening_deg=None,
        duration_s=None, session_info=None, jaw_cache=None):
    from pipeline.simulation import create_simulation, DENTAL_MODEL_PATH
    prepared = PreparedRegion.load(inputs) if isinstance(inputs, (str, Path)) else inputs
    if not isinstance(prepared, PreparedRegion):
        raise TypeError('Planning requires a PreparedRegion or perception_region.json; run perception first')
    cfg = cfg or Config(region=prepared.region)
    if cfg.check_mode == 'full' and session_info is not None and session_info.get('opposing_jaw_measured') is not True:
        raise ValueError('Full planning requires both measured jaws in the session')
    if cfg.probes_only and not (cfg.pose_probe_budget and prepared.inputs.jaw == 'mandibular'
                               and cfg.planning_mode == 'local_surface' and cfg.check_mode == 'full'
                               and cfg.tool_contact_policy() is not None and cfg.standoff_mm == 0.):
        raise ValueError('Pose probes require a positive budget and full mandibular local-surface contact checks')
    prepared.validate(cfg.region)
    inputs = prepared.inputs
    if duration_s is not None and (isinstance(duration_s, bool) or not np.isfinite(duration_s) or duration_s <= 0):
        raise ValueError('Target duration must be positive and finite')
    sweep_options = sweep_options or SweepOptions()
    jaw_settings = jaw_overrides(load_jaw_settings(), jaw_opening_deg)
    output = Path(output).resolve()
    if output.exists() and any(output.iterdir()): raise ValueError('Use a new empty output directory')
    output.mkdir(parents=True, exist_ok=True)
    metadata = {'planner': 'planning', 'region': cfg.region, 'config': asdict(cfg),
                'planning_mode': cfg.planning_mode, 'check_mode': cfg.check_mode,
                'jaw_opening_deg': jaw_settings.opening_deg, **cfg.motion_description()}
    request = {**metadata, 'inputs': asdict(inputs), 'target_duration_s': duration_s,
               'scene': fingerprint(DENTAL_MODEL_PATH),
               'robot_model': fingerprint(ROOT/'assets/simulation/robot/ur7e_with_tool.xml'),
               'oral_settings': fingerprint(ROOT/'config/oral_settings.py')}
    if session_info is not None:
        request['perception_session'] = session_info
    request.update(path_kind=continuous_path_kind(cfg.region), sweep_options=asdict(sweep_options))
    dump(output/'request.json', request)
    geometry_started = perf_counter()
    geometry = replace(prepared.geometry, report={**prepared.geometry.report,
        'perception_config': prepared.geometry.report['config'], 'config': metadata['config'].copy()})
    lookup = prepared.lookup
    geometry.save(output)
    np.savez_compressed(output/'tooth_lookup.npz', **lookup)
    dump(output/'perception_reference.json', prepared.reference.record)
    request['perception_reference_file'] = fingerprint(output/'perception_reference.json')
    request['geometry_owner'] = 'perception'
    dump(output/'request.json', request)
    geometry_wall_time_s = perf_counter() - geometry_started
    print(f'Geometry: {len(geometry.strokes)} {cfg.region} strokes; planes '+
          str({t: {'valid': p['valid'], 'rms_mm': p.get('rms_mm')} for t,p in geometry.planes.items()}), flush=True)
    if export_geometry_only:
        report = {**metadata, 'config': metadata['config'].copy(),
                  'status': 'geometry_only', 'execution_ready': False,
                  'geometry_owner': 'perception',
                  'collision_checking_enabled': not cfg.geometry_only,
                  'timings_wall_s': {'geometry_import_s': geometry_wall_time_s}}
        if session_info is not None:
            report['perception_session'] = session_info
        dump(output/'planning_report.json', report)
        return geometry, None, report, None
    planning_setup_started = perf_counter()
    model, data = create_simulation(jaw_settings=jaw_settings) if model_data is None else model_data
    if mount_position_m is not None: apply_mount_position(model, mount_position_m, data)
    supplied_world = prepared.world_from_scan if world_from_scan is None else world_from_scan
    if prepared.world_from_scan is not None and world_from_scan is not None and not np.allclose(
            prepared.world_from_scan, validate_transform(world_from_scan), atol=1e-10, rtol=0):
        raise ValueError('Planning transform differs from registered perception output')
    world = body_transform(model, data, inputs.jaw) if supplied_world is None else validate_transform(supplied_world)
    request.update(selected_robot_mount_position_m=model.body_pos[model.body('robot_mount').id].copy(),
                   world_transform_source='simulation' if supplied_world is None else 'supplied_registration',
                   world_from_scan_m=world)
    dump(output/'request.json', request)
    robot = Robot(model, data)
    target_checker = None
    if cfg.geometry_only:
        # No tooth meshes are loaded: geometry-only runs never query collisions.
        checker = NoCollisionChecker(robot)
        print('Collision checking disabled (check_mode=geometry_only): '
              'poses, IK connectivity and path geometry only', flush=True)
    elif cfg.self_collision_only:
        checker = SelfCollisionChecker(robot)
        print('Checking MuJoCo robot/tool self contacts; dental clearance and dynamics unverified', flush=True)
    else:
        contact_policy = cfg.tool_contact_policy()
        collision_options = {'contact_policy': contact_policy} if contact_policy is not None else {}
        if jaw_cache is not None:
            collision_options['jaw_cache'] = jaw_cache
        checker = CollisionChecker(robot, {inputs.jaw: world}, {inputs.jaw: inputs.scan}, **collision_options)
        if inputs.jaw == 'mandibular' and contact_policy is not None:
            from planning.infrastructure.target_surface import TargetScreen, TargetSurface, TargetCollisionChecker
            checker = TargetCollisionChecker(TargetScreen(checker, TargetSurface(prepared)))
            target_checker = checker
        if contact_policy is not None:
            dump(output/'tool_contact_manifest.json', checker.contact_manifest)
            request['tool_contact_manifest_file'] = fingerprint(output/'tool_contact_manifest.json')
            dump(output/'request.json', request)
    planning_setup_wall_time_s = perf_counter() - planning_setup_started
    motion_planning_started = perf_counter()
    plan, report = plan_sweep(geometry, robot, checker, world, cfg, output, sweep_options,
                              jaw_opening_deg=jaw_settings.opening_deg, duration_s=duration_s,
                              reference=prepared.reference)
    report['geometry_owner'] = 'perception'
    if target_checker is not None:
        report['search_collision_cache'] = target_checker.finish_search()
    report['perception_reference_file'] = request['perception_reference_file']
    report['collision_queries'] = checker.calls
    if session_info is not None:
        report['perception_session'] = session_info
    if 'tool_contact_manifest_file' in request:
        report['tool_contact_manifest_file'] = request['tool_contact_manifest_file']
        report['collision_method'] = 'FCL original meshes with conservative local working-surface contact verification'
    dump(output/'planning_report.json', report)
    motion_planning_wall_time_s = perf_counter() - motion_planning_started
    validation_started = perf_counter()
    plan, report = validate(output, plan, report, robot, checker, cfg)
    report['collision_queries'] = checker.calls
    report['timings_wall_s'] = {
        'geometry_import_s': geometry_wall_time_s,
        'planning_setup_s': planning_setup_wall_time_s,
        'pose_search_and_motion_planning_s': motion_planning_wall_time_s,
        'trajectory_validation_s': perf_counter() - validation_started,
    }
    dump(output/'planning_report.json', report)
    return geometry, plan, report, (model, data, checker)
