"""Shared path, pose-policy and motion parameters; lengths in millimetres."""
from dataclasses import dataclass, asdict
import numpy as np


from perception.regions.config import REGIONS, SweepOptions, continuous_path_kind
PLANNING_MODES = ('continuous', 'simple', 'local_surface')
BOUNDED_PLANNING_MODES = ('simple', 'local_surface')
CONTINUOUS_PATH_KINDS = tuple(f'continuous_{region}_sweep' for region in REGIONS)
# 'full' runs the FCL/MuJoCo collision pipeline end to end. 'geometry_only' skips
# every collision query and only answers "are these poses and paths reachable",
# so its output can never become an executable plan.
CHECK_MODES = ('full', 'geometry_only', 'self_collision')
GEOMETRY_ONLY = 'geometry_only'


def saved_legacy_parameters(values):
    """Validate retired saved metadata without adding it to the runtime Config."""
    defaults = {'simple_angle_deg': -75., 'simple_angle2_deg': -33., 'retreat_mm': 15.}
    legacy = {name: values.get(name, default) for name, default in defaults.items()}
    for name, value in legacy.items():
        if (isinstance(value, (bool, np.bool_))
                or not isinstance(value, (int, float, np.integer, np.floating))
                or not np.isfinite(value) or (name == 'retreat_mm' and value <= 0)):
            raise ValueError(f'Invalid saved {name}; replan')
    if (values.get('planning_mode', 'continuous') in BOUNDED_PLANNING_MODES
            and any(legacy[name] != defaults[name] for name in defaults if name != 'retreat_mm')):
        raise ValueError('The old simple two-angle parameters are retired; use pose_angles_deg and replan')
    return legacy


@dataclass
class Config:
    spacing_mm: float = .25
    pose_spacing_mm: float = .05
    fit_tolerance_mm: float = .15
    plane_band_mm: float = 5.
    plane_rms_limit_mm: float = .8
    assignment_max_distance_mm: float = 2.
    tilt_deg: float = 15.
    standoff_mm: float | None = None
    clearance_mm: float = 0.
    min_stroke_mm: float = 1.5
    min_tooth_coverage: float = .25
    joint_step_rad: float = .15
    max_orientation_step_deg: float = 20.
    sweep_step_rad: float = .004
    interpolation_position_mm: float = .1
    interpolation_angle_deg: float = 1.
    joint_speed_rad_s: float = .3
    joint_accel_rad_s2: float = .8
    orientation_speed_deg_s: float = 15.
    speed_mm_s: float = 3.
    motion_mode: str | None = None
    transfer_speed_mm_s: float = 20.
    return_mode: str = 'straight_tcp'
    start_mode: str = 'capture'
    start_offset_mm: float = 100.
    arm_posture: str = 'any'
    joint_span_limit_deg: float | None = None
    joint_travel_limit_deg: float | None = None
    tilt_azimuth_deg: float = 0.
    region: str = 'outer_front'
    speed_profile: str = 'local'
    orientation_audit: str = 'strict'
    planning_mode: str = 'simple'
    check_mode: str = 'full'
    gravity_world: tuple = (0., 0., -1.)
    working_segment_radius_mm: float = 1.
    contact_tolerance_mm: float | None = .05
    nonworking_clearance_mm: float = 0.
    local_angle_search: bool = True
    adaptive_angle_limit_deg: float = 5.
    adaptive_angle_step_deg: float = 2.5
    pose_probe_budget: int = 0
    probes_only: bool = False
    contact_offset_candidates_mm: tuple = (0., .5, 1., 2., 3.)

    def __post_init__(self):
        continuous_path_kind(self.region)
        if self.planning_mode not in PLANNING_MODES:
            raise ValueError('planning_mode must be continuous, simple or local_surface')
        if self.check_mode not in CHECK_MODES:
            raise ValueError('check_mode must be full, geometry_only or self_collision')
        if self.start_mode not in ('capture', 'front_center'):
            raise ValueError('start_mode must be capture or front_center')
        if self.arm_posture not in ('any', 'elbow_up'):
            raise ValueError('arm_posture must be any or elbow_up')
        if self.start_mode == 'front_center' and (self.region != 'outer_front' or self.planning_mode != 'continuous'):
            raise ValueError('front_center requires continuous outer_front planning')
        if self.return_mode not in ('straight_tcp', 'joint_home'):
            raise ValueError('return_mode must be straight_tcp or joint_home')
        if self.speed_profile != 'local':
            raise ValueError('Only local TOPPRA timing is supported')
        if self.orientation_audit not in ('strict', 'diagnostic'):
            raise ValueError('orientation_audit must be strict or diagnostic')
        # Infer the mode for older saved configurations and --standoff-mm users.
        if self.motion_mode is None:
            self.motion_mode = 'contact' if self.standoff_mm == 0 else 'non-contact'
        if self.motion_mode not in ('non-contact', 'contact'):
            raise ValueError('motion_mode must be non-contact or contact')
        if self.standoff_mm is None:
            self.standoff_mm = 0. if self.motion_mode == 'contact' else 1.5
        for name, value in asdict(self).items():
            if name == 'pose_probe_budget':
                if type(value) is not int or value < 0:
                    raise ValueError('pose_probe_budget must be a nonnegative integer')
                continue
            if name in ('local_angle_search', 'probes_only'):
                if not isinstance(value, bool):
                    raise ValueError(f'{name} must be a boolean')
                continue
            if name in ('adaptive_angle_limit_deg', 'adaptive_angle_step_deg'):
                if (isinstance(value, (bool, np.bool_)) or not isinstance(value, (int, float, np.integer, np.floating))
                        or not np.isfinite(value) or value <= 0):
                    raise ValueError(f'{name} must be positive and finite')
                continue
            if name == 'contact_offset_candidates_mm':
                values = np.asarray(value, float)
                if (values.ndim != 1 or not len(values) or not np.isfinite(values).all()
                        or values[0] != 0. or values[-1] > 3. or np.any(np.diff(values) <= 0)):
                    raise ValueError('contact_offset_candidates_mm must increase from zero through at most 3 mm')
                self.contact_offset_candidates_mm = tuple(float(x) for x in values)
                continue
            if name in ('clearance_mm', 'working_segment_radius_mm', 'contact_tolerance_mm', 'nonworking_clearance_mm'):
                if name == 'contact_tolerance_mm' and value is None:
                    continue
                if (isinstance(value, (bool, np.bool_))
                        or not isinstance(value, (int, float, np.integer, np.floating))
                        or not np.isfinite(value) or value < 0
                        or (name == 'working_segment_radius_mm' and value == 0)):
                    raise ValueError(f'{name} must be finite and '
                                     + ('positive' if name == 'working_segment_radius_mm' else 'nonnegative'))
                continue
            if name == 'gravity_world':
                g = np.asarray(value, float)
                if g.shape != (3,) or not np.isfinite(g).all() or np.linalg.norm(g) < 1e-12:
                    raise ValueError('gravity_world must be a finite nonzero three-vector')
                self.gravity_world = tuple(g/np.linalg.norm(g))
                continue
            if name in ('joint_span_limit_deg', 'joint_travel_limit_deg') and value is None:
                continue
            if name in ('motion_mode', 'region', 'speed_profile', 'orientation_audit',
                        'planning_mode', 'check_mode', 'return_mode', 'start_mode', 'arm_posture'):
                continue
            if name == 'tilt_azimuth_deg':
                if (isinstance(value, (bool, np.bool_))
                        or not isinstance(value, (int, float, np.integer, np.floating))
                        or not np.isfinite(value) or abs(value) > 180):
                    raise ValueError('tilt_azimuth_deg must be finite and within +/-180 degrees')
                continue
            if name == 'tilt_deg':
                if (isinstance(value, (bool, np.bool_)) or not isinstance(value, (int, float, np.integer, np.floating))
                        or not np.isfinite(value) or abs(value) > 180):
                    raise ValueError('tilt_deg (fixed-Z angle) must be finite and within +/-180 degrees')
                continue
            if name == 'standoff_mm':
                if isinstance(value, bool) or not np.isfinite(value) or value < 0:
                    raise ValueError('standoff_mm must be nonnegative and finite')
                continue
            if isinstance(value, bool) or not np.isfinite(value) or value <= 0:
                raise ValueError(f'{name} must be positive and finite')
        if self.min_tooth_coverage > 1:
            raise ValueError('coverage must be at most 1')
        if self.motion_mode == 'non-contact' and self.clearance_mm >= self.standoff_mm:
            raise ValueError('Non-contact standoff must exceed clearance')
        if self.adaptive_angle_step_deg > self.adaptive_angle_limit_deg:
            raise ValueError('adaptive_angle_step_deg must not exceed adaptive_angle_limit_deg')

    @classmethod
    def from_saved(cls, values):
        """Restore configuration; historical timing lives only in the saved trajectory."""
        values = dict(values)
        for name in saved_legacy_parameters(values):
            values.pop(name, None)
        if values.pop('orientation_policy', 'fixed') != 'fixed':
            raise ValueError('Additional orientation policy is retired; select simple, local_surface or continuous and replan')
        # These parameters never changed the three modes under the old fixed policy.
        values.pop('orientation_deviation_deg', None)
        values.pop('wrist_reference_deg', None)
        values.pop('roll_step_deg', None)
        values.setdefault('pose_spacing_mm', values.get('spacing_mm', .25))
        values.setdefault('planning_mode', 'continuous')
        values.setdefault('clearance_mm', .15)
        # Old contact plans rejected the complete tool; do not add permission on load.
        values.setdefault('contact_tolerance_mm', None)
        if values.get('speed_profile', 'local') not in ('local', 'constant'):
            raise ValueError('Unsupported saved speed profile')
        values['speed_profile'] = 'local'
        return cls(**values)

    @property
    def geometry_only(self):
        return self.check_mode == GEOMETRY_ONLY

    @property
    def self_collision_only(self):
        return self.check_mode == 'self_collision'

    def tool_contact_policy(self):
        if self.self_collision_only:
            return None
        if self.motion_mode != 'contact' or self.contact_tolerance_mm is None:
            return None
        from .infrastructure.contact import ContactPolicy
        return ContactPolicy(contact_tolerance_mm=self.contact_tolerance_mm,
                             working_segment_radius_mm=self.working_segment_radius_mm,
                             nonworking_clearance_mm=self.nonworking_clearance_mm)

    def motion_description(self):
        """Zero offset is a geometric target, not a contact-force controller."""
        if self.geometry_only:
            policy = ('Collision checking is disabled by check_mode=geometry_only: '
                      'clearance, clearance_mm, transport speed and plan clearance records are '
                      'diagnostic only and this plan is never execution-ready.')
        elif self.self_collision_only:
            policy = ('MuJoCo robot/tool self contacts only; dental/environment clearance and dynamics '
                      'are unverified and this plan is never execution-ready.')
        elif self.motion_mode == 'contact' and self.contact_tolerance_mm is not None:
            policy = ('Only the TCP-centered working mesh may contact either jaw within '
                      f'{self.contact_tolerance_mm:g} mm numerical tolerance; nonworking parts '
                      f'require separation greater than {self.nonworking_clearance_mm:g} mm. '
                      'Ambiguous local contact geometry is rejected.')
        else:
            policy = ('Full-tool collision rejection remains enabled; '
                      'zero offset does not permit mesh penetration.')
        return {'motion_mode': self.motion_mode, 'standoff_mm': self.standoff_mm,
                'contact_force_control': False, 'contact_policy': policy,
                'working_contact_enabled': (self.check_mode == 'full' and self.motion_mode == 'contact'
                                            and self.contact_tolerance_mm is not None)}


def resolve_pose_angles(pose_angles_deg=None, *, tilt_deg=15., tilt_azimuth_deg=0.,
                        fixed_roll_deg=None):
    """Resolve the fixed-Z angle, fixed-Y azimuth and tool-X flip tuple."""
    if pose_angles_deg is not None:
        if tilt_deg != 15. or tilt_azimuth_deg != 0. or fixed_roll_deg is not None:
            raise ValueError('pose_angles_deg cannot be combined with individual angle overrides')
        try:
            values = tuple(pose_angles_deg)
        except TypeError as error:
            raise ValueError('pose_angles_deg requires three finite numeric angles') from error
        if len(values) != 3 or any(
                isinstance(value, (bool, np.bool_))
                or not isinstance(value, (int, float, np.integer, np.floating))
                or not np.isfinite(value) for value in values):
            raise ValueError('pose_angles_deg requires three finite numeric angles')
        tilt_deg, tilt_azimuth_deg, fixed_roll_deg = map(float, values)
    Config(tilt_deg=tilt_deg, tilt_azimuth_deg=tilt_azimuth_deg)
    if fixed_roll_deg is None:
        fixed_roll_deg = 0.
    SweepOptions(fixed_roll_deg=fixed_roll_deg)
    return tilt_deg, tilt_azimuth_deg, fixed_roll_deg
