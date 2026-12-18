"""Restrict simulated contact to labelled support triangles of one mandibular tooth."""
import numpy as np
import open3d as o3d
import fcl
from functools import lru_cache

from .contact import array_hash
from .collision import bvh, Check


class TargetSurface:
    def __init__(self, prepared):
        if prepared.inputs.jaw != 'mandibular':
            raise ValueError('Expected mandibular region')
        geometry = prepared.geometry
        mesh = o3d.io.read_triangle_mesh(str(prepared.inputs.scan))
        faces = geometry.mesh_faces
        labels = geometry.face_tooth_ids
        if (not np.array_equal(faces, np.asarray(mesh.triangles)) or
                not np.array_equal(geometry.mesh_vertices_m, np.asarray(mesh.vertices)*.001) or
                labels.shape != (len(faces),)):
            raise ValueError('Scan and target face indices do not match')
        self.path = prepared.reference
        self.faces = faces
        self.vertices = geometry.mesh_vertices_m
        self.owner = np.zeros(len(faces), dtype=np.int64)
        side = prepared.region.split('_')[0]
        for tooth, plane in geometry.planes.items():
            ids = np.asarray(plane.get('support_face_ids', []))
            if (tooth <= 0 or not plane.get('valid') or plane.get('side') != side or
                    ids.ndim != 1 or not ids.size or ids.dtype.kind not in 'iu' or
                    np.any(ids < 0) or np.any(ids >= len(faces)) or np.any(labels[ids] != tooth)):
                raise ValueError(f'Unverified {side} support for tooth {tooth}')
            self.owner[ids] = tooth
        self.digest = array_hash(faces, labels, self.owner)
        self.owner.flags.writeable = False

    def tooth_at(self, phase, s):
        """s is the scan path parameter in metres. Zero always means no permission."""
        if phase != 'trace' or s is None or not np.isfinite(s) or not 0 <= s <= self.path.end:
            return 0
        i = self.path.part_index(s)
        part = self.path.parts[i]
        if part['tooth0'] != part['tooth1']:
            return 0
        for j in (i-1, i):
            if (0 <= j < len(self.path.parts)-1 and abs(s-self.path.ends[j]) <= 1e-12 and
                    self.path.parts[j]['tooth1'] != self.path.parts[j+1]['tooth0']):
                return 0
        return self.path.tooth(s)


class TargetScreen:
    """Extra vetoes for diagnostics, never a positive contact certificate."""

    def __init__(self, checker, target):
        self.checker = checker
        self.target = target
        self.jaw = checker.contact_surfaces['mandibular']
        transform = checker.dental_transforms['mandibular']
        if (not np.array_equal(self.jaw.faces, target.faces) or not np.allclose(
                self.jaw.vertices, target.vertices @ transform[:3, :3].T+transform[:3, 3],
                atol=1e-12, rtol=0)):
            raise ValueError('Active jaw differs from labelled target mesh')
        self.tool = fcl.CollisionObject(bvh(checker.working_vertices, checker.working_faces))
        self.forbidden = {}

    def check(self, q, phase, s=None):
        engine = self.checker
        # Reject forbidden intersections before the expensive signed-gap proof.
        engine.robot.fk(q, full=True)
        data, geom = engine.robot.verify_data, engine.working_geom
        self.tool.setTransform(fcl.Transform(data.geom_xmat[geom].reshape(3, 3), data.geom_xpos[geom]))
        tooth = self.target.tooth_at(phase, s)
        for jaw, obj in engine.teeth:
            if jaw == 'mandibular' and tooth:
                if tooth not in self.forbidden:
                    faces = self.jaw.faces[self.target.owner != tooth]
                    self.forbidden[tooth] = fcl.CollisionObject(bvh(self.jaw.vertices, faces))
                obj = self.forbidden[tooth]
            if fcl.collide(self.tool, obj, fcl.CollisionRequest(), fcl.CollisionResult()):
                return Check(False, -1., f'working / forbidden {jaw} ({phase}, target={tooth})')
            distance = fcl.distance(self.tool, obj, fcl.DistanceRequest(), fcl.DistanceResult())
            if not np.isfinite(distance) or distance <= 0:
                return Check(False, distance, f'working / forbidden {jaw} ({phase}, target={tooth})')
        base = engine.check(q)
        if base.valid and not base.contact_verified:
            return Check(False, base.clearance_m, 'contact_unverified')
        return base


class TargetCollisionChecker:
    """CollisionChecker-compatible facade with phase-specific target permissions."""

    def __init__(self, screen):
        self.screen = screen
        self.checker = screen.checker
        self._cached = lru_cache(maxsize=8192)(self._evaluate)

    def __getattr__(self, name):
        return getattr(self.checker, name)

    def check(self, q, clearance_m=0., *, phase='free', s=None):
        return self._cached(np.asarray(q, dtype=float).tobytes(), clearance_m, phase, s)

    def _evaluate(self, joints, clearance_m, phase, s):
        result = self.screen.check(np.frombuffer(joints, dtype=float), phase, s)
        if result.valid and result.clearance_m <= clearance_m:
            return Check(False, result.clearance_m, result.pair,
                         result.working_gap_m, result.contact_verified)
        return result

    def edge(self, q0, q1, clearance_m=0., sweep_step_rad=.004, *, s=None):
        delta = np.asarray(q1)-np.asarray(q0)
        count = max(2, int(np.ceil(np.max(np.abs(delta))/sweep_step_rad)))
        minimum, gap = np.inf, None
        # This grid contains every base edge sample, plus a midpoint on short edges.
        for fraction in np.linspace(0., 1., count+1):
            q = (1.-fraction)*np.asarray(q0)+fraction*np.asarray(q1)
            parameter = ((1.-fraction)*s[0]+fraction*s[1] if isinstance(s, tuple) else s)
            checked = self.check(q, clearance_m, phase='trace' if s is not None else 'free', s=parameter)
            if not checked.valid:
                return checked
            minimum = min(minimum, checked.clearance_m)
            if checked.working_gap_m is not None:
                gap = checked.working_gap_m if gap is None else min(gap, checked.working_gap_m)
        return Check(True, minimum, '', gap, True)

    def finish_search(self):
        info = self._cached.cache_info()
        self._cached.cache_clear()
        self.checker.cache.clear()
        return dict(hits=info.hits, misses=info.misses)
