"""One validated scan/prediction snapshot for one regional preparation call."""
from dataclasses import dataclass
from pathlib import Path
import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree

from perception.tooth_segmentation import load_prediction, clean_instances
from .io import fingerprint


@dataclass(frozen=True)
class RegionalPreprocessing:
    dataset: object
    vertices_m: np.ndarray
    faces: np.ndarray
    labels: np.ndarray
    instances: list
    centers: np.ndarray
    face_normals: np.ndarray
    lengths: np.ndarray
    cloud_ids: np.ndarray
    nearest_faces: object
    scene: object
    arch_fit: np.ndarray
    sources: dict
    report_sources: dict

    def validate_sources(self):
        for item in self.sources.values():
            if fingerprint(item['path'])['sha256'] != item['sha256']:
                raise ValueError('Perception source changed during preparation; rerun perception')


def preprocess_regions(inputs, dataset):
    """Build heavy geometry once, without a cache that survives this invocation."""
    paths = {'scan': inputs.scan, 'prediction': Path(inputs.prediction)/'prediction.npz',
             'prediction_summary': Path(inputs.prediction)/'summary.json',
             'prediction_mesh': Path(inputs.prediction)/'segmentation.ply'}
    report_names = ['scan', 'prediction']
    if dataset.metadata.get('dataset_dir'):
        folder = Path(dataset.metadata['dataset_dir'])
        for name in ('metadata.json', 'regional_chain_candidates_camera_mm.csv', 'T_camera_scan.txt'):
            paths[name] = folder/name
            report_names.append(name)
    sources = {name: fingerprint(path) for name, path in paths.items()}
    if dataset.jaw != inputs.jaw or sources['scan']['sha256'] != dataset.metadata['mesh_sha256']:
        raise ValueError('Regional paths do not belong to the requested scan/jaw')
    mesh = o3d.io.read_triangle_mesh(str(inputs.scan))
    v, f = np.asarray(mesh.vertices)*.001, np.asarray(mesh.triangles)
    raw, _, _ = load_prediction(inputs.prediction, inputs.scan, v*1000, f)
    labels, instances = clean_instances(v*1000, f, raw)
    triangles = v[f]
    centers = triangles.mean(axis=1)
    cross = np.cross(triangles[:, 1]-triangles[:, 0], triangles[:, 2]-triangles[:, 0])
    lengths = np.linalg.norm(cross, axis=1)
    face_normals = cross/np.maximum(lengths[:, None], 1e-20)
    cloud_ids = np.flatnonzero((labels > 0) & (lengths > 1e-14))
    nearest_faces = cKDTree(centers[cloud_ids])
    scene = o3d.t.geometry.RaycastingScene(nthreads=1)
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
    arch_points = np.vstack([c.scan_points_mm[:, [0, 2]] for c in dataset.chains])*.001
    arch_fit = np.linalg.lstsq(np.c_[2*arch_points, np.ones(len(arch_points))],
                              np.sum(arch_points**2, axis=1), rcond=None)[0]
    for array in (v, f, labels, centers, face_normals, lengths, cloud_ids, arch_fit):
        array.setflags(write=False)
    result = RegionalPreprocessing(dataset, v, f, labels, instances, centers, face_normals,
                                  lengths, cloud_ids, nearest_faces, scene, arch_fit, sources,
                                  {name: sources[name] for name in report_names})
    result.validate_sources()
    return result
