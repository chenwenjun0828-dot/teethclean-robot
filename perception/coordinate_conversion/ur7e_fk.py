"""Offline UR7e nominal FK; no ROS, simulator or robot connection required."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from perception.infrastructure.io import ensure_empty_directory, write_json

PARAMETERS_SOURCE = "https://github.com/UniversalRobots/Universal_Robots_ROS2_Description/blob/rolling/config/ur7e/default_kinematics.yaml"
CHAIN_SOURCE = "https://github.com/UniversalRobots/Universal_Robots_ROS2_Description/blob/rolling/urdf/ur_macro.xacro"
ROBOT_JOINT_NAMES = (
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
)


def pose(xyz=(0, 0, 0), rpy=(0, 0, 0)):
    result = np.eye(4)
    result[:3, :3] = Rotation.from_euler("xyz", rpy).as_matrix()
    result[:3, 3] = xyz
    return result


def fk(q):
    """UR7e nominal URDF forward kinematics from ROS ``base_link`` to ``wrist_3_link`` (m)."""
    q = np.asarray(q, dtype=float)
    if q.shape != (6,) or not np.isfinite(q).all():
        raise ValueError("Provide six finite joint angles in radians")
    origins = [
        ((0, 0, 0.1625), (0, 0, 0)),
        ((0, 0, 0), (1.570796327, 0, 0)),
        ((-0.425, 0, 0), (0, 0, 0)),
        ((-0.3922, 0, 0.1333), (0, 0, 0)),
        ((0, -0.0997, -2.044881182297852e-11), (1.570796327, 0, 0)),
        (
            (0, 0.09959999999999999, -2.042830148012698e-11),
            (1.570796326589793, np.pi, np.pi),
        ),
    ]
    # ROS base_link differs from controller base by 180 degrees around Z.
    transform = pose(rpy=(0, 0, np.pi))
    for angle, (xyz, rpy) in zip(q, origins):
        transform = transform @ pose(xyz, rpy) @ pose(rpy=(0, 0, angle))
    return transform


def dh_fk(q):
    """Independent standard DH computation in controller base coordinates (m)."""
    transform = np.eye(4)
    for angle, a, d, alpha in zip(
        q,
        [0, -0.425, -0.3922, 0, 0, 0],
        [0.1625, 0, 0, 0.1333, 0.0997, 0.0996],
        [np.pi / 2, 0, 0, np.pi / 2, -np.pi / 2, 0],
    ):
        transform = (
            transform
            @ pose(rpy=(0, 0, angle))
            @ pose((0, 0, d))
            @ pose((a, 0, 0))
            @ pose(rpy=(alpha, 0, 0))
        )
    return transform


def _extract_joints(observation):
    names = observation.get("joint_names")
    if names is not None and tuple(names) != ROBOT_JOINT_NAMES:
        raise ValueError(f"Expected joint order {ROBOT_JOINT_NAMES}, got {tuple(names)}")
    deg = observation.get("joint_positions_deg")
    rad = observation.get("joint_positions_rad")
    if deg is None and rad is None:
        raise ValueError("Joint observation must provide joint_positions_deg or joint_positions_rad")
    q = (
        np.deg2rad(np.asarray(deg, dtype=float))
        if rad is None
        else np.asarray(rad, dtype=float)
    )
    if q.shape != (6,) or not np.isfinite(q).all():
        raise ValueError("Joint positions must contain six finite values")
    if deg is not None:
        deg_arr = np.asarray(deg, dtype=float)
        if deg_arr.shape != (6,) or not np.isfinite(deg_arr).all():
            raise ValueError("joint_positions_deg must contain six finite values")
        if not np.allclose(np.deg2rad(deg_arr), q, atol=1e-10, rtol=0):
            raise ValueError("joint_positions_deg and joint_positions_rad disagree")
        deg_list = deg_arr.tolist()
    else:
        deg_list = np.rad2deg(q).tolist()
    return q, deg_list


def calculate(joint_observation, output):
    """Compute UR7e nominal FK matrices and report from a joint observation JSON."""
    observation = json.loads(Path(joint_observation).read_text(encoding="utf-8-sig"))
    q, deg_list = _extract_joints(observation)
    wrist = fk(q)
    wrist_to_tool0 = pose(rpy=(0, -np.pi / 2, -np.pi / 2)) @ pose(rpy=(np.pi / 2, 0, np.pi / 2))
    base_to_base_link = pose(rpy=(0, 0, -np.pi))
    controller_wrist = base_to_base_link @ wrist
    controller_tool0 = controller_wrist @ wrist_to_tool0
    np.testing.assert_allclose(fk(q + 2 * np.pi * np.array([1, -1, 0, 1, 0, -1])), wrist, atol=1e-10)
    np.testing.assert_allclose(controller_tool0, dh_fk(q), atol=1e-8)
    out = ensure_empty_directory(output)
    matrices = dict(
        T_base_link_wrist3_nominal_m=wrist,
        T_controller_base_wrist3_nominal_m=controller_wrist,
        T_controller_base_tool0_nominal_m=controller_tool0,
    )
    for name, matrix in matrices.items():
        np.testing.assert_allclose(matrix[:3, :3].T @ matrix[:3, :3], np.eye(3), atol=1e-12)
        if not np.isclose(np.linalg.det(matrix[:3, :3]), 1.0):
            raise ValueError(f"Non-proper FK rotation: {name}")
        np.save(out / (name + ".npy"), matrix)
        np.savetxt(
            out / (name + ".txt"),
            matrix,
            fmt="%.12f",
            header="NOMINAL MODEL; translation=m; " + name,
        )
    report = dict(
        robot="UR7e",
        status="nominal_model_only",
        robot_execution_allowed=False,
        factory_calibration_applied=False,
        translation_unit="m",
        joint_positions_deg=deg_list,
        joint_positions_rad=q.tolist(),
        sources=[PARAMETERS_SOURCE, CHAIN_SOURCE],
        matrix_convention="p_parent = R @ p_child + t",
        T_base_link_wrist3_nominal_m=wrist.tolist(),
        T_controller_base_wrist3_nominal_m=controller_wrist.tolist(),
        T_controller_base_tool0_nominal_m=controller_tool0.tolist(),
        wrist_position_in_base_link_mm=(1000.0 * wrist[:3, 3]).tolist(),
        wrist_quaternion_xyzw_in_base_link=Rotation.from_matrix(wrist[:3, :3]).as_quat().tolist(),
        controller_tool0_pose_xyz_m_rotvec_rad=np.r_[
            controller_tool0[:3, 3],
            Rotation.from_matrix(controller_tool0[:3, :3]).as_rotvec(),
        ].tolist(),
        checks=[
            "URDF FK agrees with independent standard DH FK within 1e-8",
            "2pi joint wrapping invariant",
            "proper orthonormal rotations",
        ],
        note=(
            "No active TCP offset applied. Controller base and ROS base_link differ by Rz(pi). "
            "Capture-time alignment depends on robot remaining stationary."
        ),
    )
    write_json(out / "fk_report.json", report)
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--joint-observation",
        type=Path,
        required=True,
        help="JSON containing six joint_positions_deg (or joint_positions_rad) in UR joint order",
    )
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args(argv)
    out = calculate(args.joint_observation, args.out)
    print(f"Saved UR7e nominal FK to {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
