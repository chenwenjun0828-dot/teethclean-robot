"""Read and measure ordered point/edge polylines in their supplied units."""
from __future__ import annotations
from pathlib import Path
import numpy as np


def read_xyz(path: Path, minimum_points: int = 2) -> np.ndarray:
    values = np.genfromtxt(path, delimiter=',', names=True, encoding='utf-8-sig')
    if not {'x', 'y', 'z'}.issubset(values.dtype.names or ()):
        raise ValueError(f'CSV requires x,y,z columns: {path}')
    points = np.column_stack([np.atleast_1d(values[k]) for k in ('x', 'y', 'z')])
    if len(points) < minimum_points or not np.isfinite(points).all():
        raise ValueError(f'At least {minimum_points} finite gingival points are required')
    return points


def read_topology(path: Path) -> tuple[np.ndarray, list[tuple[int, int]]]:
    vertices, edges = [], []
    for line in path.read_text(encoding='utf-8-sig').splitlines():
        fields = line.split()
        if not fields or fields[0].startswith('#'):
            continue
        if fields[0] == 'v':
            vertices.append([float(x) for x in fields[1:4]])
        elif fields[0] == 'l':
            indices = [int(x.split('/')[0])-1 for x in fields[1:]]
            edges.extend(zip(indices[:-1], indices[1:]))
    points = np.asarray(vertices, float)
    if points.ndim != 2 or points.shape[1] != 3 or not np.isfinite(points).all() or not edges:
        raise ValueError('Topology requires finite OBJ vertices and line edges')
    if any(min(edge) < 0 or max(edge) >= len(points) for edge in edges):
        raise ValueError('Topology edge references a missing vertex')
    return points, edges


def path_length(points: np.ndarray) -> float:
    return float(np.linalg.norm(np.diff(points, axis=0), axis=1).sum())


def polyline_distances(query: np.ndarray, line: np.ndarray) -> np.ndarray:
    """Exact nearest segment distance, in the input coordinate units."""
    query, line = np.asarray(query, float), np.asarray(line, float)
    if (query.ndim != 2 or query.shape[1] != 3 or line.ndim != 2
            or line.shape[1] != 3 or len(line) < 2 or not np.isfinite(query).all()
            or not np.isfinite(line).all()):
        raise ValueError('Distance calculation requires finite Nx3 points and a polyline')
    a, delta = line[:-1], np.diff(line, axis=0)
    denom = np.maximum(np.sum(delta**2, axis=1), 1e-24)
    result = []
    for chunk in np.array_split(query, max(1, int(np.ceil(len(query)/128)))):
        difference = chunk[:, None, :]-a
        fraction = np.clip(np.sum(difference*delta, axis=2)/denom, 0., 1.)
        residual = difference-fraction[:, :, None]*delta
        result.extend(np.sqrt(np.min(np.sum(residual**2, axis=2), axis=1)))
    return np.asarray(result)


def ordered_chains(points: np.ndarray, edges) -> list[np.ndarray]:
    """Split at degree != 2 vertices, preserving every unique undirected edge."""
    points = np.asarray(points, float)
    if points.ndim != 2 or points.shape[1] != 3 or not np.isfinite(points).all():
        raise ValueError('Points must be finite Nx3 coordinates')
    remaining = {tuple(sorted((int(a), int(b)))) for a, b in edges if a != b}
    graph = {}
    for a, b in remaining:
        if a < 0 or b >= len(points):
            raise ValueError('Topology edge references a missing vertex')
        graph.setdefault(a, set()).add(b)
        graph.setdefault(b, set()).add(a)
    result = []

    def walk(start, neighbor):
        indices = [start, neighbor]
        remaining.remove(tuple(sorted((start, neighbor))))
        previous, current = start, neighbor
        while len(graph[current]) == 2 and current != start:
            following = next(x for x in graph[current] if x != previous)
            edge = tuple(sorted((current, following)))
            if edge not in remaining:
                break
            remaining.remove(edge)
            indices.append(following)
            previous, current = current, following
        result.append(points[indices].copy())

    for start in sorted(graph):
        if len(graph[start]) != 2:
            for neighbor in sorted(graph[start]):
                if tuple(sorted((start, neighbor))) in remaining:
                    walk(start, neighbor)
    while remaining:
        a, b = min(remaining)
        walk(a, b)
    return sorted(result, key=path_length, reverse=True)
