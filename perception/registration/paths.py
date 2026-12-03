"""Load registered gingival chains from scan millimetres into world metres."""
from __future__ import annotations
from dataclasses import dataclass
import json
from pathlib import Path
import numpy as np
from perception.infrastructure.camera_geometry import validate_transform
from perception.infrastructure.io import file_hash
from perception.infrastructure.polylines import read_xyz, read_topology, path_length, ordered_chains

ROOT = Path(__file__).resolve().parents[2]


@dataclass
class RegisteredPaths:
    world_points: np.ndarray
    chains: list[np.ndarray]
    world_from_camera: np.ndarray
    world_from_scan: np.ndarray
    scan_points_mm: np.ndarray
    jaw: str
    camera_name: str
    registration_dir: Path | None
    topology_path: Path


def load_registered_paths(registration_dir: Path, jaw: str, topology_path: Path | None = None) -> RegisteredPaths:
    if jaw not in ('mandibular', 'maxillary'):
        raise ValueError('Jaw must be mandibular or maxillary')
    registration_dir = Path(registration_dir).resolve()
    report = json.loads((registration_dir/'registration_report.json').read_text(encoding='utf-8-sig'))
    if report.get('units') != 'mm' or report.get('transform_name') != 'T_camera_scan':
        raise ValueError('Registration must supply T_camera_scan in mm')
    if report.get('jaw') not in (jaw, 'both'):
        raise ValueError('Registration does not include the requested jaw')
    capture_dir = Path(report['capture_dir'])
    if not capture_dir.is_absolute():
        capture_dir = registration_dir/capture_dir
    capture = json.loads((capture_dir/'capture_metadata.json').read_text(encoding='utf-8-sig'))
    if capture.get('capture_id') != report.get('capture_id'):
        raise ValueError('Registration and capture IDs disagree')
    # Locate the same frozen source line used by registration; avoid importing Open3D.
    source_path = Path(report['config'][jaw+'_line'])
    if not source_path.is_absolute():
        source_path = ROOT/source_path
    expected_hash = report['reference_line_hashes'][jaw]
    if file_hash(source_path) != expected_hash:
        raise ValueError('Reference line hash differs from registration')
    scan_points = read_xyz(source_path)
    topology_path = Path(topology_path) if topology_path else ROOT/'assets/perception'/jaw/'gingival_line_segments.obj'
    vertices, edges = read_topology(topology_path)
    if vertices.shape != scan_points.shape or not np.allclose(vertices, scan_points, rtol=0., atol=1e-6):
        raise ValueError('Topology vertices do not match the registered reference line')
    camera_from_scan_mm = validate_transform(np.load(registration_dir/'T_camera_scan_estimated.npy'))
    world_from_camera = validate_transform(np.asarray(capture['T_world_camera_cv_m'], float))
    camera_from_scan_m = camera_from_scan_mm.copy()
    camera_from_scan_m[:3, 3] /= 1000.
    world_from_scan = world_from_camera @ camera_from_scan_m
    world_points = scan_points/1000. @ world_from_scan[:3, :3].T + world_from_scan[:3, 3]
    chains = ordered_chains(world_points, edges)
    chains = [chain for chain in chains if path_length(chain) >= 0.002]
    if not chains:
        raise ValueError('No continuous gingival chain at least 2 mm long')
    return RegisteredPaths(world_points, chains, world_from_camera, world_from_scan, scan_points, jaw,
                           capture['camera'], registration_dir, topology_path.resolve())
