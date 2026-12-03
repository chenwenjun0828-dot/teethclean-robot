"""Fit the installed scaler mesh to a flange TCP (mm); preview unless --apply."""
from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import tempfile
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from scipy.spatial import cKDTree

from assets.tools.build_manifest import sha256
from planning.infrastructure.contact import ContactPolicy, partition_working_faces


PROJECT_ROOT = Path(__file__).resolve().parents[2]
ROBOT_REL = Path('assets/simulation/robot/ur7e_with_tool.xml')
MANIFEST_REL = Path('assets/manifest.json')
TOLERANCE_M = 1e-6
ATTRIBUTES = {'scale': ('mesh', 'end_scaler_mesh', 'scale'),
              'geom_pos': ('geom', 'end_scaler_geom', 'pos'),
              'tcp_pos': ('site', 'scaler_tcp', 'pos')}


def parameters_from_xml(content):
    tree = ET.fromstring(content)
    result = {}
    for key, (tag, name, attribute) in ATTRIBUTES.items():
        nodes = tree.findall(f'.//{tag}[@name="{name}"]')
        if len(nodes) != 1:
            raise ValueError(f'Expected exactly one {name}')
        result[key] = np.array([float(v) for v in nodes[0].attrib[attribute].split()])
        if result[key].shape != (3,) or not np.isfinite(result[key]).all():
            raise ValueError(f'Invalid {name}.{attribute}')
    geom = tree.find('.//geom[@name="end_scaler_geom"]')
    quat = np.array([float(v) for v in geom.attrib.get('quat', '').split()])
    if (quat.shape != (4,) or not np.isfinite(quat).all() or np.linalg.norm(quat) == 0
            or not np.allclose(abs(quat/np.linalg.norm(quat)), [0, 1, 0, 0], atol=1e-12)):
        raise ValueError('Only the installed CAD-X half-turn convention is supported')
    return result


def fit_parameters(current, tcp_mm):
    """Compose a uniform fit about flange Z=0; positions internally in metres."""
    target = np.asarray(tcp_mm, dtype=float)*.001
    if target.shape != (3,) or not np.isfinite(target).all() or target[2] <= 0:
        raise ValueError('TCP must contain three finite millimetre values with Z > 0')
    old = current['tcp_pos']
    scale = current['scale']
    if (old[2] <= 0 or not np.isfinite(scale).all() or np.any(scale <= 0)
            or not np.allclose(scale, scale[0], rtol=1e-10, atol=0)):
        raise ValueError('Current TCP Z and uniform mesh scale must be positive')
    if np.allclose(target, old, rtol=0, atol=1e-12):
        return {k: v.copy() for k, v in current.items()}, 1., np.zeros(3)
    ratio = target[2]/old[2]
    shift = target-ratio*old
    shift[2] = 0.
    fitted = {'scale': scale*ratio, 'geom_pos': current['geom_pos']*ratio+shift,
              'tcp_pos': target}
    if not all(np.isfinite(v).all() for v in fitted.values()):
        raise ValueError('Fit overflows model parameters')
    return fitted, float(ratio), shift


def compile_robot(path, parameters=None):
    spec = mujoco.MjSpec.from_file(str(path))
    if parameters is not None:
        next(x for x in spec.meshes if x.name == 'end_scaler_mesh').scale[:] = parameters['scale']
        next(x for x in spec.geoms if x.name == 'end_scaler_geom').pos[:] = parameters['geom_pos']
        next(x for x in spec.sites if x.name == 'scaler_tcp').pos[:] = parameters['tcp_pos']
    return spec.compile()


def inspect_tool(model):
    data = mujoco.MjData(model)
    if model.nkey:
        mujoco.mj_resetDataKeyframe(model, data, model.key('home').id)
    mujoco.mj_forward(model, data)
    body = model.body('end_scaler_link').id
    flange = model.site('attachment_site').id
    geom = model.geom('end_scaler_geom').id
    tcp = model.site('scaler_tcp').id
    if (model.body_parentid[body] != model.body('wrist_3_link').id
            or model.geom_bodyid[geom] != body or model.site_bodyid[tcp] != body
            or not np.allclose(data.xpos[body], data.site_xpos[flange], rtol=0, atol=1e-12)
            or not np.allclose(data.xmat[body], data.site_xmat[flange], rtol=0, atol=1e-12)):
        raise ValueError('Tool body must coincide with the wrist attachment flange')
    mesh = model.geom_dataid[geom]
    a, n = model.mesh_vertadr[mesh], model.mesh_vertnum[mesh]
    b, count = model.mesh_faceadr[mesh], model.mesh_facenum[mesh]
    vertices = model.mesh_vert[a:a+n].astype(float)
    faces = model.mesh_face[b:b+count].copy()
    world = vertices @ data.geom_xmat[geom].reshape(3, 3).T+data.geom_xpos[geom]
    rotation = data.site_xmat[flange].reshape(3, 3)
    local = (world-data.site_xpos[flange]) @ rotation
    tip = (data.site_xpos[tcp]-data.site_xpos[flange]) @ rotation
    error = float(np.linalg.norm(local-tip, axis=1).min())
    plane = float(abs(local[:, 2].min()))
    if error > TOLERANCE_M or abs(local[:, 2].max()-tip[2]) > TOLERANCE_M:
        raise ValueError('Current TCP is not on the distal maximum-Z mesh tip')
    if plane > TOLERANCE_M:
        raise ValueError('Current mounting plane is not flange Z=0')
    tcp_from_geom = np.eye(4)
    tcp_rotation = data.site_xmat[tcp].reshape(3, 3)
    tcp_from_geom[:3, :3] = tcp_rotation.T @ data.geom_xmat[geom].reshape(3, 3)
    tcp_from_geom[:3, 3] = tcp_rotation.T @ (data.geom_xpos[geom]-data.site_xpos[tcp])
    _, working, forbidden, mixed = partition_working_faces(
        vertices, faces, tcp_from_geom, ContactPolicy(.05))
    if not len(working) or not len(forbidden):
        raise ValueError('Fit must preserve nonempty working and forbidden face sets')
    summary = {'tcp_flange_mm': (tip*1000).tolist(), 'tip_vertex_error_m': error,
               'mount_plane_error_m': plane, 'triangles': int(count),
               'working_faces': len(working), 'nonworking_faces': len(forbidden),
               'mixed_forbidden_faces': len(mixed)}
    return local, faces, summary


def validate_candidate(old_model, new_model, ratio, shift, target_m):
    before, faces, _ = inspect_tool(old_model)
    after, new_faces, summary = inspect_tool(new_model)
    if len(faces) != len(new_faces):
        raise ValueError('Fit changed the triangle count')
    expected = before*ratio+shift
    error = max(cKDTree(expected).query(after)[0].max(), cKDTree(after).query(expected)[0].max())
    if error > TOLERANCE_M or not np.allclose(summary['tcp_flange_mm'], target_m*1000, rtol=0, atol=1e-7):
        raise ValueError('Loaded candidate does not match the requested fit')
    for field in ('body_pos', 'body_quat', 'body_mass', 'body_ipos', 'body_iquat', 'body_inertia',
                  'jnt_pos', 'jnt_axis', 'jnt_range', 'cam_pos', 'cam_quat', 'site_quat'):
        if not np.allclose(getattr(old_model, field), getattr(new_model, field), rtol=0, atol=1e-12):
            raise ValueError(f'Fit changed unrelated model data: {field}')
    tcp = old_model.site('scaler_tcp').id
    mask = np.arange(old_model.nsite) != tcp
    if not np.array_equal(old_model.site_pos[mask], new_model.site_pos[mask]):
        raise ValueError('Fit moved a non-TCP reference site')
    summary['whole_mesh_fit_error_m'] = float(error)
    return before, after, faces, summary


def patch_xml(content, parameters):
    text = content.decode('utf-8')
    for key, (tag, name, attr) in ATTRIBUTES.items():
        pattern = rf'<{tag}\b[^>]*\bname="{re.escape(name)}"[^>]*>'
        matches = list(re.finditer(pattern, text))
        if len(matches) != 1:
            raise ValueError(f'Cannot uniquely patch {name}')
        match = matches[0]
        value = ' '.join(format(float(x), '.17g') for x in parameters[key])
        block, count = re.subn(rf'(\b{attr}=")[^"]*"', lambda m: m[1]+value+'"', match[0])
        if count != 1:
            raise ValueError(f'Missing or repeated {name}.{attr}')
        text = text[:match.start()]+block+text[match.end():]
    payload = text.encode('utf-8')
    for key, value in parameters_from_xml(payload).items():
        if not np.array_equal(value, parameters[key]):
            raise ValueError('XML patch did not preserve the candidate values')
    return payload


def patch_manifest(content, robot_content):
    text = content.decode('utf-8')
    relative = ROBOT_REL.relative_to('assets').as_posix()
    pattern = r'\{[^{}]*"path": "'+re.escape(relative)+r'"[^{}]*\}'
    matches = list(re.finditer(pattern, text))
    if len(matches) != 1:
        raise ValueError('Robot must have exactly one manifest entry')
    match = matches[0]
    digest = hashlib.sha256(robot_content).hexdigest()
    block, n = re.subn(r'("sha256": ")[^"]+', lambda m: m[1]+digest, match[0])
    block, k = re.subn(r'("size_bytes": )\d+', lambda m: m[1]+str(len(robot_content)), block)
    if n != 1 or k != 1:
        raise ValueError('Invalid robot manifest entry')
    result = (text[:match.start()]+block+text[match.end():]).encode('utf-8')
    json.loads(result)
    return result


def atomic_write(path, payload):
    """Replace one file using a sibling staging file; always remove our staging file."""
    fd, name = tempfile.mkstemp(prefix='.tcp-fit-', dir=path.parent)
    try:
        with os.fdopen(fd, 'wb') as stream:
            stream.write(payload)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(name, path)
    finally:
        Path(name).unlink(missing_ok=True)


def apply_transaction(robot_path, manifest_path, original, replacement, verify):
    paths = (robot_path, manifest_path)
    if any(p.read_bytes() != raw for p, raw in zip(paths, original)):
        raise ValueError('Model or manifest changed concurrently; reload and retry')
    written = []
    with tempfile.TemporaryDirectory(prefix='tcp-fit-rollback-') as folder:
        for index, raw in enumerate(original):
            (Path(folder)/str(index)).write_bytes(raw)
        try:
            for index, (path, payload) in enumerate(zip(paths, replacement)):
                if path.read_bytes() != original[index]:
                    raise ValueError('Model or manifest changed concurrently during apply')
                atomic_write(path, payload)
                written.append(index)
            verify()
        except BaseException:
            for index in reversed(written):
                # Do not overwrite an unrelated edit arriving during validation.
                if paths[index].read_bytes() != replacement[index]:
                    raise RuntimeError(f'Concurrent edit prevents rollback of {paths[index]}')
                atomic_write(paths[index], (Path(folder)/str(index)).read_bytes())
            raise


def save_preview(path, before, after, faces, target):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.collections import PolyCollection
    fig, axes = plt.subplots(1, 2, figsize=(10, 7), layout='constrained')
    for ax, horizontal in zip(axes, (0, 1)):
        for vertices, colour in ((before, '#aab5bf'), (after, '#398da6')):
            ax.add_collection(PolyCollection(vertices[faces][:, :, [horizontal, 2]]*1000,
                                            facecolors=colour, edgecolors='none', alpha=.35))
        ax.axhline(0, color='black', linewidth=1)
        ax.plot(target[horizontal]*1000, target[2]*1000, 'rx', ms=9, label='Target TCP')
        ax.autoscale_view()
        ax.invert_yaxis()
        ax.set_aspect('equal')
        ax.set_xlabel(('Flange X' if horizontal == 0 else 'Flange Y')+' / mm')
        ax.set_ylabel('Flange Z / mm')
        ax.grid(alpha=.2)
        ax.legend(loc='upper right')
    fig.suptitle('TCP fit: grey=current, blue=proposed; mounting plane Z=0')
    fig.savefig(path, dpi=130)
    plt.close(fig)


def run_fit(root, tcp_mm, output, *, apply=False):
    root, output = Path(root).resolve(), Path(output).resolve()
    if output.exists() and (not output.is_dir() or any(output.iterdir())):
        raise ValueError('Output must be a new or empty directory')
    output.mkdir(parents=True, exist_ok=True)
    report = {'status': 'failed', 'applied': False}
    try:
        robot_path, manifest_path = root/ROBOT_REL, root/MANIFEST_REL
        original = (robot_path.read_bytes(), manifest_path.read_bytes())
        mesh_path = robot_path.parent/'assets/end_scaler.stl'
        mesh_digest = sha256(mesh_path)
        current = parameters_from_xml(original[0])
        fitted, ratio, shift = fit_parameters(current, tcp_mm)
        old_model = compile_robot(robot_path)
        new_model = compile_robot(robot_path, fitted)
        before, after, faces, summary = validate_candidate(old_model, new_model, ratio, shift, fitted['tcp_pos'])
        changed = any(not np.array_equal(current[k], fitted[k]) for k in current)
        replacement = original if not changed else (patch_xml(original[0], fitted), None)
        if changed:
            replacement = (replacement[0], patch_manifest(original[1], replacement[0]))
        # Render before touching inputs, so output errors cannot leave an unreported apply.
        save_preview(output/'comparison.png', before, after, faces, fitted['tcp_pos'])
        if apply and changed:
            def verify():
                if sha256(mesh_path) != mesh_digest:
                    raise ValueError('Source mesh changed concurrently during apply')
                actual = compile_robot(robot_path)
                validate_candidate(old_model, actual, ratio, shift, fitted['tcp_pos'])
                if manifest_path.read_bytes() != replacement[1]:
                    raise ValueError('Written manifest differs from the validated candidate')
            apply_transaction(robot_path, manifest_path, original, replacement, verify)
        report.update(status='applied' if apply and changed else ('unchanged' if apply else 'preview'),
                      applied=bool(apply and changed), changed=changed, target_tcp_mm=list(map(float, tcp_mm)),
                      scale_ratio=ratio, planar_shift_mm=(shift*1000).tolist(),
                      previous={k:v.tolist() for k,v in current.items()},
                      proposed={k:v.tolist() for k,v in fitted.items()}, validation=summary,
                      robot_sha256_before=hashlib.sha256(original[0]).hexdigest(),
                      robot_sha256_proposed=hashlib.sha256(replacement[0]).hexdigest(),
                      robot_sha256_after=sha256(robot_path),
                      source_mesh_sha256=mesh_digest,
                      physical_calibration_verified=False, collision_motion_validated=False)
    except Exception as error:
        report['error'] = str(error)
        raise
    finally:
        (output/'report.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n', encoding='utf-8')
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--tcp-mm', type=float, nargs=3, required=True, metavar=('X', 'Y', 'Z'))
    parser.add_argument('--out', type=Path, required=True, help='New/empty report directory')
    parser.add_argument('--apply', action='store_true', help='Write the validated fit into MJCF and its manifest')
    parser.add_argument('--root', type=Path, default=PROJECT_ROOT, help='Project root (default: installed repository)')
    args = parser.parse_args(argv)
    try:
        report = run_fit(args.root, args.tcp_mm, args.out, apply=args.apply)
    except (ValueError, OSError, RuntimeError) as error:
        parser.exit(1, f'TCP fit failed: {error}\n')
    print(json.dumps({'status': report['status'], 'target_tcp_mm': report['target_tcp_mm'],
                      'report': str(args.out.resolve()/'report.json')}))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
