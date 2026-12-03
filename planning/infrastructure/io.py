"""Compatibility exports for perception-owned input and serialization helpers."""
from perception.regions.io import ROOT, Inputs, dump, fingerprint, body_transform, validate_transform


def verify_fingerprints(value):
    """Verify nested source records without changing any project inputs."""
    if isinstance(value, dict):
        if 'path' in value and 'sha256' in value:
            if fingerprint(value['path'])['sha256'] != value['sha256']:
                raise ValueError('Source changed: '+str(value['path']))
        else:
            for item in value.values():
                verify_fingerprints(item)
    elif isinstance(value, list):
        for item in value:
            verify_fingerprints(item)
