"""Necessary mesh checks for the installed scaler, never an execution certificate."""
import fcl
import numpy as np
import open3d as o3d

from .collision import bvh, mesh_from_geom
from .contact import array_hash


INSTALLED_MESH = 'd6e378c894e8579a1d5cfc506ccb75f760363f6ce707300aac31334d310a0548'


def tip_faces(vertices, faces, tcp_from_geom):
    if array_hash(vertices, faces) != INSTALLED_MESH:
        raise ValueError('Unrecognized installed scaler mesh')
    mesh = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(vertices),
                                    o3d.utility.Vector3iVector(faces))
    labels, sizes, _ = mesh.cluster_connected_triangles()
    local = vertices @ tcp_from_geom[:3, :3].T + tcp_from_geom[:3, 3]
    near = np.linalg.norm(local, axis=1) <= 1e-6
    ids = np.unique(np.asarray(labels)[near[faces].any(axis=1)])
    if len(ids) != 1 or sizes[ids[0]] != 4742:
        raise ValueError('Cannot identify the TCP-connected component')
    return np.asarray(labels) == ids[0]


def permitted_tooth(target, phase, s):
    if phase != 'trace' or s is None or not 0 < s < target.path.end:
        return 0
    return target.tooth_at(phase, s)


class ScalerScreen:
    """Tool-only veto before IK. Check the rest of the robot separately."""

    def __init__(self, checker, target):
        robot = checker.robot
        self.robot = robot
        geom = robot.model.geom('ur_end_scaler_geom').id
        tcp = robot.fk(robot.home, full=True)
        data = robot.verify_data
        world = np.eye(4)
        world[:3, :3] = data.geom_xmat[geom].reshape(3, 3)
        world[:3, 3] = data.geom_xpos[geom]
        self.tcp_from_geom = np.linalg.inv(tcp) @ world
        vertices, faces = mesh_from_geom(robot.model, geom)
        mask = tip_faces(vertices, faces, self.tcp_from_geom)
        self.parts = [fcl.CollisionObject(bvh(vertices, faces[k])) for k in (mask, ~mask)]
        self.jaws = dict(checker.teeth)
        self.target = target
        self.transform = checker.dental_transforms['mandibular']
        self.last_tooth = None

    def forbidden(self, tooth):
        if not tooth:
            return self.jaws['mandibular']
        if self.last_tooth != tooth:
            faces = self.target.faces[self.target.owner != tooth]
            transform = fcl.Transform(self.transform[:3, :3], self.transform[:3, 3])
            self.excluded = fcl.CollisionObject(bvh(self.target.vertices, faces), transform)
            self.last_tooth = tooth
        return self.excluded

    def veto(self, tcp_world_m, phase, s=None):
        tooth = permitted_tooth(self.target, phase, s)
        world = tcp_world_m @ self.tcp_from_geom
        transform = fcl.Transform(world[:3, :3], world[:3, 3])
        for i, obj in enumerate(self.parts):
            obj.setTransform(transform)
            for jaw, full in self.jaws.items():
                other = self.forbidden(tooth) if i == 0 and jaw == 'mandibular' else full
                if (fcl.collide(obj, other, fcl.CollisionRequest(), fcl.CollisionResult())
                        or not fcl.distance(obj, other, fcl.DistanceRequest(), fcl.DistanceResult()) > 0):
                    return ('tip' if i == 0 else 'body') + ' / ' + jaw
        return None
