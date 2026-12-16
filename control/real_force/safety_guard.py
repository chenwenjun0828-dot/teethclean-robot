"""Pre-send guard. All wrench inputs must already be in N and N*m.

E_STOP is a latched software decision, not a physical robot stop operation.
Only force channels enter the force norm; all six channels must be finite.
"""
import numpy as np


class SafetyGuard:
    def __init__(self, emergency_force_N=3.5, max_step_m=.0003, max_force_age_s=.03):
        if any(isinstance(x, bool) or not np.isfinite(x) or x <= 0
               for x in (emergency_force_N, max_step_m, max_force_age_s)):
            raise ValueError('Safety limits must be positive and finite')
        self.emergency_force_N = float(emergency_force_N)
        self.max_step_m = float(max_step_m)
        self.max_force_age_s = float(max_force_age_s)
        self.reset()

    def reset(self):
        """Explicit reset for a new independently authorized experiment only."""
        self._fault = None

    def check_and_limit(self, *, raw_wrench, compensated_wrench, sample_age_s,
                        previous_offset_m, requested_offset_m,
                        previous_position_m, requested_position_m):
        """Validate fresh feedback and jointly scale normal/Cartesian increments.

        previous_* must be the last command actually sent, never an unsent
        request. Returns send_allowed=False on any fault; caller MUST NOT send.
        If the previous command is itself invalid, returned commands are None.
        """
        safe_position = safe_offset = None
        try:
            previous = np.asarray(previous_position_m, dtype=float)
            offset = float(previous_offset_m)
            if previous.shape == (3,) and np.isfinite(previous).all() and np.isfinite(offset):
                safe_position, safe_offset = previous.copy(), offset
            else:
                raise ValueError('Invalid previous command')
            requested = np.asarray(requested_position_m, dtype=float)
            raw = np.asarray(raw_wrench, dtype=float)
            compensated = np.asarray(compensated_wrench, dtype=float)
            age = float(sample_age_s)
            requested_offset = float(requested_offset_m)
            if (raw.shape != (6,) or compensated.shape != (6,) or requested.shape != (3,)
                    or not all(np.isfinite(x).all() for x in
                               (raw, compensated, requested, [age, requested_offset]))):
                raise ValueError('Missing, malformed or nonfinite force/command input')
            if not 0 <= age <= self.max_force_age_s:
                raise ValueError('Force sample age outside watchdog limit')
            if (np.linalg.norm(raw[:3]) > self.emergency_force_N
                    or np.linalg.norm(compensated[:3]) > self.emergency_force_N):
                raise ValueError('Raw or compensated force exceeds emergency_force_N')
            with np.errstate(over='ignore', invalid='ignore'):
                delta = requested-previous
                normal_delta = requested_offset-offset
                distance = float(np.linalg.norm(delta))
            if not np.isfinite([distance, normal_delta]).all():
                raise ValueError('Nonfinite command increment')
        except (ValueError, TypeError, OverflowError) as exc:
            if self._fault is None:
                self._fault = str(exc)
        if self._fault is not None:
            return {'state': 'E_STOP', 'reason': self._fault, 'send_allowed': False,
                    'offset_m': safe_offset, 'position_m': safe_position, 'limited': False}
        scale = min(1., self.max_step_m/max(abs(normal_delta), distance, self.max_step_m))
        return {'state': 'NORMAL', 'reason': '', 'send_allowed': True,
                'offset_m': offset+scale*normal_delta, 'position_m': previous+scale*delta,
                'limited': scale < 1.}
