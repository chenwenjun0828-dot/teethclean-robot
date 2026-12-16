"""SI force-control primitives and explicitly connected hardware adapters."""
from .admittance_core import AdmittanceConfig, RealAdmittanceCore
from .safety_guard import SafetyGuard
from .trajectory_loader import TrajectoryLoader
from .ur_rtde_transport import URRTDETransport, RTDEState
from .gravity_comp import GravityCompensator

__all__ = ['AdmittanceConfig', 'RealAdmittanceCore', 'SafetyGuard', 'TrajectoryLoader',
           'URRTDETransport', 'RTDEState', 'GravityCompensator']


def __getattr__(name):
    # Keep python -m ...run_real_force free of eager runpy imports.
    if name in ('RealForceRunner', 'RunnerConfig'):
        from .run_real_force import RealForceRunner, RunnerConfig
        return {'RealForceRunner': RealForceRunner, 'RunnerConfig': RunnerConfig}[name]
    raise AttributeError(name)


__all__ += ['RealForceRunner', 'RunnerConfig']
