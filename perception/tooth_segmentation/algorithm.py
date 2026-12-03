"""Verified CrossTooth predictions and connected tooth-instance cleanup.

Network classes are local instance identifiers, never certified FDI numbers.
"""
from pathlib import Path
import json
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from perception.infrastructure.io import file_hash


def load_prediction(directory, scan_path, vertices_mm, faces):
    """Require identical input bytes AND original vertex/face numbering."""
    import open3d as o3d
    directory = Path(directory)
    summary = json.loads((directory/'summary.json').read_text(encoding='utf-8'))
    digest = file_hash(scan_path)
    if summary['input_sha256'] != digest:
        raise ValueError('CrossTooth input SHA256 differs from the current scan')
    mesh = o3d.io.read_triangle_mesh(str(directory/'segmentation.ply'))
    if (np.asarray(mesh.vertices).shape != np.shape(vertices_mm) or
            not np.allclose(mesh.vertices, vertices_mm, rtol=0, atol=1e-5) or
            not np.array_equal(mesh.triangles, faces)):
        raise ValueError('CrossTooth original vertex/face numbering differs from the scan')
    with np.load(directory/'prediction.npz', allow_pickle=False) as data:
        labels = data['face_labels'].astype(int)
        probabilities = data['face_probabilities'].copy()
    if (labels.shape != (len(faces),) or probabilities.shape != (len(faces), 19) or
            not np.isfinite(probabilities).all() or np.any(probabilities < 0) or
            not np.allclose(probabilities.sum(axis=1), 1, atol=1e-4) or
            np.any((labels < 0) | (labels > 16))):
        raise ValueError('Invalid CrossTooth face labels/probabilities')
    expected = probabilities.argmax(axis=1); expected[expected >= 17] = 0
    if not np.array_equal(expected, labels):
        raise ValueError('CrossTooth labels are inconsistent with probability argmax')
    return labels, probabilities, summary


def face_neighbours(faces):
    edges = np.sort(faces[:, [[0, 1], [1, 2], [2, 0]]].reshape(-1, 2), axis=1)
    owners = np.repeat(np.arange(len(faces)), 3)
    order = np.lexsort((edges[:, 1], edges[:, 0])); edges, owners = edges[order], owners[order]
    starts = np.r_[0, 1+np.flatnonzero(np.any(edges[1:] != edges[:-1], axis=1))]
    counts = np.diff(np.r_[starts, len(edges)])
    starts = starts[counts == 2]  # no open-rim/nonmanifold adjacency
    return np.column_stack((owners[starts], owners[starts+1]))


def clean_instances(vertices_mm, faces, labels, min_faces=100, min_area_mm2=5.):
    """Keep each class's largest area-connected patch; preserve raw labels separately."""
    v, f, labels = np.asarray(vertices_mm), np.asarray(faces), np.asarray(labels)
    tri = v[f]
    areas = np.linalg.norm(np.cross(tri[:, 1]-tri[:, 0], tri[:, 2]-tri[:, 0]), axis=1)/2
    neighbours = face_neighbours(f)
    same = neighbours[(labels[neighbours[:, 0]] == labels[neighbours[:, 1]]) &
                      (labels[neighbours[:, 0]] > 0) &
                      (areas[neighbours] > 1e-10).all(axis=1)]
    graph = coo_matrix((np.ones(len(same)), (same[:, 0], same[:, 1])), shape=(len(f), len(f))).tocsr()
    _, components = connected_components(graph, directed=False)
    clean = np.zeros(len(f), int); records = []
    for label in sorted(set(labels)-{0}):
        ids = np.flatnonzero(labels == label)
        component_area = np.bincount(components[ids], weights=areas[ids])
        biggest = component_area.argmax()
        kept = ids[(components[ids] == biggest) & (areas[ids] > 1e-10)]
        accepted = len(kept) >= min_faces and areas[kept].sum() >= min_area_mm2
        if accepted:
            clean[kept] = label
        records.append(dict(tooth_id=int(label), raw_faces=len(ids), kept_faces=len(kept) if accepted else 0,
                            largest_component_area_mm2=float(areas[kept].sum()), accepted=bool(accepted),
                            reason='' if accepted else 'small_predicted_class'))
    return clean, records
