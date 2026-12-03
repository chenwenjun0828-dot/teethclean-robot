"""One FK-based arm configuration constraint, independent of collision checks."""
import numpy as np


class ArmPosture:
    """Elbow height against gravity, in metres in the planning world frame.

    Body origins identify the shoulder, elbow and first wrist joint. No analytic
    IK branch number, joint sign or modulo angle defines the configuration.
    Disabled constraints need no robot geometry and perform no FK queries.
    """
    def __init__(self, robot, cfg):
        self.robot = robot
        self.mode = getattr(cfg, 'arm_posture', 'any')
        self.enabled = self.mode == 'elbow_up'
        self.step = cfg.sweep_step_rad
        if self.enabled:
            self.up = -np.asarray(cfg.gravity_world, float)
            self.up /= np.linalg.norm(self.up)
            self.ids = [robot.model.body('ur_'+name).id for name in
                        ('upper_arm_link', 'forearm_link', 'wrist_1_link')]

    def margin(self, q=None, *, data=None):
        if not self.enabled:
            return float('inf')
        if data is None:
            self.robot.fk(q)
            data = self.robot.data
        shoulder, elbow, wrist = data.xpos[self.ids] @ self.up
        return float(elbow-max(shoulder, wrist))

    def check(self, q):
        margin = self.margin(q)
        return margin > 0., '' if margin > 0. else f'arm_posture_elbow_up: margin_m={margin:.12g}'

    def edge(self, a, b):
        if not self.enabled:
            return True, ''
        count = max(2, int(np.ceil(np.max(abs(np.asarray(b)-a))/self.step))+1)
        for u in np.linspace(0., 1., count):
            valid, reason = self.check((1-u)*a+u*b)
            if not valid:
                return valid, reason
        return True, ''

    def audit(self, plan):
        """Check actual timed samples, including interiors of free polynomials."""
        minimum, samples = float('inf'), 0
        if self.enabled:
            for i in range(len(plan.phases)):
                for t in plan.interval_times(i, self.step):
                    state = plan.sample(t)
                    margin = self.margin(state['q'])
                    if margin <= 0.:
                        raise RuntimeError(f'arm_posture_elbow_up failed at {t:.9f} s '
                                           f'({state["phase"]}): margin_m={margin:.12g}')
                    minimum = min(minimum, margin)
                    samples += 1
        return self.report(minimum, samples)

    def report(self, minimum, samples):
        return {'mode': self.mode, 'verified': self.enabled, 'samples': samples,
                'minimum_elbow_height_margin_mm': minimum*1000 if self.enabled else None,
                'height_reference': 'against gravity; above both shoulder and first wrist joint',
                'verification_scope': 'sampled actual time interpolant', 'sweep_step_rad': self.step}
