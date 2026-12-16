"""Normal admittance in SI units; positive offset points out of the surface."""
from dataclasses import asdict, dataclass

import numpy as np


@dataclass(frozen=True)
class AdmittanceConfig:
    target_force_N: float = 1.
    virtual_mass_kg: float = 5.
    damping_Ns_m: float = 300.
    filter_time_s: float = .005
    target_ramp_s: float = .4
    max_normal_speed_m_s: float = .002
    max_normal_accel_m_s2: float = .05
    max_displacement_m: float = .003
    tangent_slow_N: float = .5
    tangent_stop_N: float = 1.5
    resultant_slow_N: float = 1.8
    soft_force_N: float = 2.5
    release_force_N: float = 2.
    confirm_s: float = .2
    settle_s: float = .2
    unload_target_N: float = .4
    air_return_stiffness_N_m: float = 300.

    def __post_init__(self):
        for name, value in asdict(self).items():
            if name == 'target_force_N' and not isinstance(value, bool) and np.isfinite(value) and value == 0:
                continue
            if isinstance(value, bool) or not np.isfinite(value) or value <= 0:
                raise ValueError(name + ' must be positive and finite')
        if not ((self.target_force_N == 0 or self.unload_target_N < self.target_force_N < self.soft_force_N)
                and self.tangent_slow_N < self.tangent_stop_N
                and self.resultant_slow_N < self.soft_force_N
                and self.unload_target_N < self.release_force_N < self.soft_force_N):
            raise ValueError('Invalid force threshold ordering')


def _smoothstep(u):
    u = np.clip(u, 0., 1.)
    return float(u**3 * (10. - 15.*u + 6.*u*u))


class RealAdmittanceCore:
    """M dv/dt + B v = Fn - target. Caller owns force compensation and safety.

    Fn is signed along the outward normal; Ft is a nonnegative magnitude.
    This core produces no Cartesian direction, IK solution or hardware command.
    """
    def __init__(self, config=None):
        self.config = config or AdmittanceConfig()
        self.reset()

    def reset(self):
        self.offset_m = 0.
        self.velocity_m_s = 0.
        self.filtered_force_N = 0.
        self.target_force_N = self.config.target_force_N
        self.state = 'NORMAL'
        self._ramp_start = self._ramp_end = self.target_force_N
        self._ramp_elapsed = self.config.target_ramp_s
        self._blocked_s = self._settled_s = 0.
        self._recovering = False

    def _ramp_to(self, target):
        self._ramp_start = self.target_force_N
        self._ramp_end = target
        self._ramp_elapsed = 0.

    def engage_bumpless(self, normal_force_N, offset_m=0., velocity_m_s=0.):
        c = self.config
        if (not np.isfinite([normal_force_N, offset_m, velocity_m_s]).all()
                or abs(offset_m) > c.max_displacement_m
                or abs(velocity_m_s) > c.max_normal_speed_m_s):
            raise ValueError('Invalid engagement force, offset or velocity')
        self.reset()
        self.offset_m = float(offset_m)
        self.velocity_m_s = float(velocity_m_s)
        self.filtered_force_N = float(normal_force_N)
        self.target_force_N = float(normal_force_N) if c.target_force_N > 0 else 0.
        self._ramp_to(c.target_force_N)

    def sync_committed_offset(self, offset_m, velocity_m_s):
        """Synchronize to the last accepted command after external limiting."""
        if (not np.isfinite([offset_m, velocity_m_s]).all()
                or abs(offset_m) > self.config.max_displacement_m
                or abs(velocity_m_s) > self.config.max_normal_speed_m_s):
            raise ValueError('Committed offset/velocity outside admittance bounds')
        self.offset_m, self.velocity_m_s = float(offset_m), float(velocity_m_s)

    def step(self, normal_force_N, tangent_force_N, dt):
        if (not np.isfinite([normal_force_N, tangent_force_N, dt]).all()
                or tangent_force_N < 0 or not 0 < dt <= .02):
            raise ValueError('Expected finite signed Fn, nonnegative Ft, and 0 < dt <= 0.02 s')
        c = self.config
        resultant = float(np.hypot(normal_force_N, tangent_force_N))
        self._blocked_s = self._blocked_s + dt if tangent_force_N >= c.tangent_stop_N else 0.
        blocked = c.target_force_N > 0 and (self._blocked_s >= c.confirm_s - 1e-12 or resultant >= c.soft_force_N)
        if blocked and (self.state == 'NORMAL' or self._recovering):
            self.state = 'SOFT_UNLOAD'
            self._recovering = False
            self._settled_s = 0.
            self._ramp_to(c.unload_target_N)
        if self.state == 'SOFT_UNLOAD' and not self._recovering:
            low = tangent_force_N < c.tangent_slow_N and resultant < c.release_force_N
            self._settled_s = self._settled_s + dt if low else 0.
            if (self._settled_s >= c.settle_s - 1e-12
                    and self._ramp_elapsed >= c.target_ramp_s - 1e-12):
                self._recovering = True
                self._ramp_to(c.target_force_N)
        # Interrupt a recovery even for a new load that has not reached confirm time.
        if self._recovering and (tangent_force_N >= c.tangent_slow_N
                                 or resultant >= c.release_force_N):
            self._recovering = False
            self._settled_s = 0.
            self._ramp_to(c.unload_target_N)
        self._ramp_elapsed = min(c.target_ramp_s, self._ramp_elapsed + dt)
        ramp = _smoothstep(self._ramp_elapsed / c.target_ramp_s)
        self.target_force_N = self._ramp_start + (self._ramp_end - self._ramp_start) * ramp
        self.filtered_force_N += -np.expm1(-dt/c.filter_time_s) * (normal_force_N-self.filtered_force_N)
        elastic_force = c.air_return_stiffness_N_m*self.offset_m if c.target_force_N == 0 else 0.
        equilibrium = (self.filtered_force_N-self.target_force_N-elastic_force) / c.damping_Ns_m
        velocity = equilibrium + (self.velocity_m_s-equilibrium)*np.exp(-c.damping_Ns_m*dt/c.virtual_mass_kg)
        velocity = np.clip(velocity, self.velocity_m_s-c.max_normal_accel_m_s2*dt,
                           self.velocity_m_s+c.max_normal_accel_m_s2*dt)
        self.velocity_m_s = float(np.clip(velocity, -c.max_normal_speed_m_s, c.max_normal_speed_m_s))
        proposed = self.offset_m + self.velocity_m_s*dt
        self.offset_m = float(np.clip(proposed, -c.max_displacement_m, c.max_displacement_m))
        if proposed != self.offset_m:
            self.velocity_m_s = 0.
        scale = min(float(np.clip((c.tangent_stop_N-tangent_force_N) /
                                  (c.tangent_stop_N-c.tangent_slow_N), 0, 1)),
                    float(np.clip((c.soft_force_N-resultant) /
                                  (c.soft_force_N-c.resultant_slow_N), 0, 1)))
        if self.state == 'SOFT_UNLOAD':
            scale *= ramp if self._recovering else 0.
            if self._recovering and self._ramp_elapsed >= c.target_ramp_s:
                self.state = 'NORMAL'
                self._recovering = False
                self._settled_s = self._blocked_s = 0.
        return {'offset_m': self.offset_m, 'feed_scale': scale, 'state': self.state,
                'target_force_N': float(self.target_force_N)}
