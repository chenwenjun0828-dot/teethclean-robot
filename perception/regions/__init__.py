"""Perception region contracts, loaded on demand after lightweight names."""
from importlib import import_module
from .names import REGION_ORDER

REGIONS = REGION_ORDER
__all__ = ['RegionConfig', 'SweepOptions', 'REGIONS', 'REGION_ORDER',
           'PreparedRegion', 'prepare_region', 'prepare_regions']


def __getattr__(name):
    if name not in __all__:
        raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
    module_name = 'config' if name in ('RegionConfig', 'SweepOptions') else 'result'
    value = getattr(import_module(f'.{module_name}', __name__), name)
    globals()[name] = value
    return value
