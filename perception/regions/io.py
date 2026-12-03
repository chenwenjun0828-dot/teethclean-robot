"""Explicit inputs, units and reproducible exports for planning."""
from dataclasses import dataclass
from pathlib import Path
import os
from copy import deepcopy
import numpy as np
from perception.infrastructure.transforms import validate_transform
from perception.infrastructure.io import write_json as dump, fingerprint

ROOT = Path(__file__).resolve().parents[2]


def manifest_path(value, folder, path_base=None):
    """Resolve a path stored in a perception manifest.

    Current manifests store paths relative to their own directory; older
    outputs used absolute paths and remain supported.
    """
    if path_base not in (None, 'manifest'):
        raise ValueError(f'Unsupported perception path base: {path_base}')
    path = Path(value)
    if path_base == 'manifest' and not path.is_absolute():
        path = Path(folder) / path
    return path.resolve()


def relative_path(value, folder):
    """Serialize a path relative to its manifest directory, including on Windows."""
    try:
        return Path(os.path.relpath(Path(value).resolve(), Path(folder).resolve())).as_posix()
    except ValueError as error:
        raise ValueError('Manifest paths require inputs and output on the same volume') from error


def relative_geometry_report(report, folder):
    """Copy a runtime report and serialize only its explicit path fields."""
    result = deepcopy(report)
    result['path_base'] = 'manifest'
    for item in result.get('inputs', {}).values():
        item['path'] = relative_path(item['path'], folder)
    metadata = result.get('source_metadata', {})
    if metadata.get('dataset_dir'):
        metadata['dataset_dir'] = relative_path(metadata['dataset_dir'], folder)
    return result


@dataclass
class Inputs:
    jaw: str
    scan: Path
    topology: Path
    prediction: Path

    @classmethod
    def defaults(cls, jaw):
        if jaw not in ('mandibular', 'maxillary'):
            raise ValueError('Unknown jaw')
        return cls(jaw, ROOT / f'assets/source_cad/teeth/{jaw}_scan.ply',
                   ROOT / f'assets/perception/{jaw}/gingival_line_segments.obj',
                   ROOT / f'assets/perception/tooth_segmentation/crosstooth_{jaw}')


def body_transform(model, data, jaw):
    body = model.body('dental_' + jaw).id
    transform = np.eye(4)
    transform[:3, :3] = data.xmat[body].reshape(3, 3)
    transform[:3, 3] = data.xpos[body]
    return transform


def unit(vector):
    vector = np.asarray(vector, float)
    length = np.linalg.norm(vector)
    if not np.isfinite(length) or length < 1e-12:
        raise ValueError('A direction is zero or non-finite')
    return vector / length
