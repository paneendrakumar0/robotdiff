"""Independent floating-base comparison against Pinocchio 4.x and MuJoCo 4.x.

Run: uv run --offline --with mujoco --with pin python validation/compare_floating_base.py

Measures 100 deterministic randomized SE(3) base + articulated joint configurations
per robot:
  - Moving floating-base FK link positions and rotations
  - Full 6x(6+N) floating-base + joint geometric Jacobians
    * Pinocchio FreeFlyer LOCAL_WORLD_ALIGNED -> base_velocity_frame='body'
    * MuJoCo freejoint mj_jacBody -> base_velocity_frame='mixed'
  - World-frame composite 3x3 inertia tensor under arbitrary 3D base rotations
  - Static gravity loads under tilted world-Z gravity ([0, 0, -9.80665] m/s^2)
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import mujoco
import numpy as np
import pinocchio as pin
from scipy.spatial.transform import Rotation

from robotdiff.analysis import compute_jacobian, find_default_ee_link
from robotdiff.kinematics import compute_kinematics, se3_from_xyz_rpy
from robotdiff.models import JointType, RobotModel
from robotdiff.parsers.loader import load_robot

ROOT = Path(__file__).resolve().parent.parent
UNITREE_COMMIT = "743b282fe037feace1e4a4b7e3439fbbdb16c4b6"
MENAGERIE_COMMIT = "c78175e250ba36b0c131b8886bdce64eb77bb22a"
SEED = 20261225
CONFIGS = 100

TOLERANCES = {
    "mass_error_kg": 1e-8,
    "com_error_m": 1e-8,
    "fk_position_max_error_m": 1e-8,
    "fk_rotation_max_element_error": 1e-8,
    "composite_inertia_max_element_error_kg_m2": 1e-8,
    "floating_base_jacobian_max_element_error": 1e-8,
    "gravity_load_max_error_nm": 1e-8,
}


def _find_cache_root() -> Path:
    for cand in (
        ROOT / "validation/.model-cache",
        ROOT.parent / "urdfdiff/validation/.model-cache",
    ):
        if cand.is_dir():
            return cand
    raise FileNotFoundError("Could not locate validation/.model-cache directory")


def _summarize(rows: list[dict[str, float]], keys: list[str]) -> dict[str, dict[str, float]]:
    summary: dict[str, dict[str, float]] = {}
    for key in keys:
        vals = np.array([row[key] for row in rows], dtype=np.float64)
        summary[key] = {
            "maximum": float(np.max(vals)),
            "mean": float(np.mean(vals)),
            "rms": float(np.sqrt(np.mean(np.square(vals)))),
        }
    return summary


def _sample_base_se3(rng: np.random.Generator) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    pos = rng.uniform([-1.5, -1.5, -0.5], [1.5, 1.5, 1.5])
    quat_xyzw = Rotation.random(random_state=rng).as_quat()
    rot = Rotation.from_quat(quat_xyzw).as_matrix()
    t_mat = np.eye(4, dtype=np.float64)
    t_mat[:3, :3] = rot
    t_mat[:3, 3] = pos
    return t_mat, pos, quat_xyzw


def _sample_joint_positions(robot: RobotModel, rng: np.random.Generator) -> dict[str, float]:
    positions: dict[str, float] = {}
    for name, joint in robot.joints.items():
        if joint.joint_type not in (JointType.REVOLUTE, JointType.CONTINUOUS, JointType.PRISMATIC):
            continue
        if joint.mimic_joint is not None:
            continue
        if joint.lower is not None and joint.upper is not None and joint.upper > joint.lower:
            mid = 0.5 * (joint.lower + joint.upper)
            half = 0.4 * (joint.upper - joint.lower)
            positions[name] = float(rng.uniform(mid - half, mid + half))
        elif joint.joint_type == JointType.PRISMATIC:
            positions[name] = float(rng.uniform(-0.1, 0.1))
        else:
            positions[name] = float(rng.uniform(-math.pi / 2.0, math.pi / 2.0))
    return positions


def compare_pinocchio_floating_base(path: Path, *, label: str) -> dict[str, object]:
    robot = load_robot(path)
    model = pin.buildModelFromUrdf(str(path), pin.JointModelFreeFlyer())
    model.gravity.linear[:] = [0.0, 0.0, -9.80665]
    data = model.createData()
    ee = find_default_ee_link(robot)
    if ee is None:
        raise ValueError(f"No actuated EE link for {label}")

    rng = np.random.default_rng(SEED)
    rows: list[dict[str, float]] = []
    for _ in range(CONFIGS):
        t_base, p_base, quat_xyzw = _sample_base_se3(rng)
        positions = _sample_joint_positions(robot, rng)

        q = pin.neutral(model)
        q[:3] = p_base
        q[3:7] = quat_xyzw
        for jname, val in positions.items():
            jid = model.getJointId(jname)
            q[model.idx_qs[jid]] = val

        pin.computeJointJacobians(model, data, q)
        pin.framesForwardKinematics(model, data, q)
        pin_com = pin.centerOfMass(model, data, q)
        pin.ccrba(model, data, q, np.zeros(model.nv))
        pin_inertia = np.asarray(data.Ig.inertia, dtype=np.float64)
        pin_grav = pin.computeGeneralizedGravity(model, data, q)
        pin_jac = pin.getFrameJacobian(
            model, data, model.getFrameId(ee), pin.ReferenceFrame.LOCAL_WORLD_ALIGNED
        )

        kin = compute_kinematics(robot, joint_positions=positions, base_transform=t_base)
        jac = compute_jacobian(
            robot,
            ee_link=ee,
            kinematics=kin,
            include_floating_base=True,
            base_velocity_frame="body",
        )
        if jac is None:
            raise ValueError(f"No RobotDiff Jacobian for {ee}")

        pos_errs = []
        rot_errs = []
        for lname, xform in kin.link_transforms.items():
            fid = model.getFrameId(lname)
            ref = data.oMf[fid]
            pos_errs.append(float(np.linalg.norm(xform[:3, 3] - ref.translation)))
            rot_errs.append(float(np.max(np.abs(xform[:3, :3] - ref.rotation))))

        cols = [0, 1, 2, 3, 4, 5] + [
            model.idx_vs[model.getJointId(jname)] for jname in jac.active_joints[6:]
        ]
        jac_err = float(np.max(np.abs(jac.jacobian - pin_jac[:, cols])))
        grav_errs = [
            abs(load.torque_nm + float(pin_grav[model.idx_vs[model.getJointId(jname)]]))
            for jname, load in kin.gravity_loads.items()
        ]
        rows.append(
            {
                "mass_error_kg": abs(kin.total_mass_kg - float(pin.computeTotalMass(model))),
                "com_error_m": float(np.linalg.norm(kin.com_world_m - pin_com)),
                "fk_position_max_error_m": float(max(pos_errs)),
                "fk_rotation_max_element_error": float(max(rot_errs)),
                "composite_inertia_max_element_error_kg_m2": float(
                    np.max(np.abs(kin.inertia_total_3x3 - pin_inertia))
                ),
                "floating_base_jacobian_max_element_error": jac_err,
                "gravity_load_max_error_nm": float(max(grav_errs)),
            }
        )

    keys = list(TOLERANCES.keys())
    summary = _summarize(rows, keys)
    return {
        "model": label,
        "format": "urdf",
        "reference": "Pinocchio",
        "reference_version": pin.__version__,
        "seed": SEED,
        "configuration_count": len(rows),
        "base_pose": "randomized SE(3) position and orientation",
        "base_velocity_convention": (
            "body-frame twist (RobotDiff base_velocity_frame='body' matches Pinocchio "
            "JointModelFreeFlyer LOCAL_WORLD_ALIGNED)"
        ),
        "tolerances": TOLERANCES,
        "summary": summary,
        "passed": all(summary[k]["maximum"] <= TOLERANCES[k] for k in keys),
    }


def _mujoco_composite_inertia(m: mujoco.MjModel, d: mujoco.MjData, com_w: np.ndarray) -> np.ndarray:
    """Compute world-frame 3x3 composite inertia at total CoM from MuJoCo body inertias."""
    total = np.zeros((3, 3), dtype=np.float64)
    ident = np.eye(3, dtype=np.float64)
    for bid in range(1, m.nbody):
        mass = float(m.body_mass[bid])
        if mass <= 0.0:
            continue
        rot_i = d.ximat[bid].reshape(3, 3)
        inertia_world = rot_i @ np.diag(m.body_inertia[bid]) @ rot_i.T
        r = d.xipos[bid] - com_w
        total += inertia_world + mass * (float(np.dot(r, r)) * ident - np.outer(r, r))
    return 0.5 * (total + total.T)


def compare_mujoco_floating_base(path: Path, *, label: str) -> dict[str, object]:
    robot = load_robot(path)
    m = mujoco.MjModel.from_xml_path(str(path))
    m.opt.gravity[:] = [0.0, 0.0, -9.80665]
    d = mujoco.MjData(m)
    ee = find_default_ee_link(robot)
    if ee is None:
        raise ValueError(f"No actuated EE link for {label}")

    free_jids = [i for i in range(m.njnt) if m.jnt_type[i] == mujoco.mjtJoint.mjJNT_FREE]
    if not free_jids:
        raise ValueError(f"Expected MJCF freejoint in {label}")
    free_jid = free_jids[0]
    qpos_adr = int(m.jnt_qposadr[free_jid])
    dof_adr = int(m.jnt_dofadr[free_jid])
    fj_model = next(j for j in robot.joints.values() if j.joint_type == JointType.FLOATING)
    inv_fj_origin = np.linalg.inv(se3_from_xyz_rpy(fj_model.origin_xyz, fj_model.origin_rpy))

    rng = np.random.default_rng(SEED)
    rows: list[dict[str, float]] = []
    for _ in range(CONFIGS):
        t_base, p_base, quat_xyzw = _sample_base_se3(rng)
        positions = _sample_joint_positions(robot, rng)

        d.qpos[:] = m.qpos0
        d.qpos[qpos_adr : qpos_adr + 3] = p_base
        d.qpos[qpos_adr + 3 : qpos_adr + 7] = [
            quat_xyzw[3],
            quat_xyzw[0],
            quat_xyzw[1],
            quat_xyzw[2],
        ]
        for jname, val in positions.items():
            jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, jname)
            d.qpos[int(m.jnt_qposadr[jid])] = val
        mujoco.mj_forward(m, d)

        kin = compute_kinematics(
            robot, joint_positions=positions, base_transform=t_base @ inv_fj_origin
        )
        jac = compute_jacobian(
            robot,
            ee_link=ee,
            kinematics=kin,
            include_floating_base=True,
            base_velocity_frame="mixed",
        )
        if jac is None:
            raise ValueError(f"No RobotDiff Jacobian for {ee}")

        pos_errs = []
        rot_errs = []
        for lname, xform in kin.link_transforms.items():
            bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, lname)
            if bid <= 0:
                continue
            pos_errs.append(float(np.linalg.norm(xform[:3, 3] - d.xpos[bid])))
            rot_errs.append(float(np.max(np.abs(xform[:3, :3] - d.xmat[bid].reshape(3, 3)))))

        ee_bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, ee)
        jacp = np.zeros((3, m.nv), dtype=np.float64)
        jacr = np.zeros((3, m.nv), dtype=np.float64)
        mujoco.mj_jacBody(m, d, jacp, jacr, ee_bid)
        mj_full_jac = np.vstack([jacp, jacr])
        cols = list(range(dof_adr, dof_adr + 6)) + [
            int(m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, jname)])
            for jname in jac.active_joints[6:]
        ]
        jac_err = float(np.max(np.abs(jac.jacobian - mj_full_jac[:, cols])))

        mj_com = d.subtree_com[0].copy()
        mj_inertia = _mujoco_composite_inertia(m, d, mj_com)
        grav_errs = [
            abs(
                load.torque_nm
                + float(
                    d.qfrc_bias[
                        int(m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, jname)])
                    ]
                )
            )
            for jname, load in kin.gravity_loads.items()
        ]
        rows.append(
            {
                "mass_error_kg": abs(kin.total_mass_kg - float(m.body_mass.sum())),
                "com_error_m": float(np.linalg.norm(kin.com_world_m - mj_com)),
                "fk_position_max_error_m": float(max(pos_errs)),
                "fk_rotation_max_element_error": float(max(rot_errs)),
                "composite_inertia_max_element_error_kg_m2": float(
                    np.max(np.abs(kin.inertia_total_3x3 - mj_inertia))
                ),
                "floating_base_jacobian_max_element_error": jac_err,
                "gravity_load_max_error_nm": float(max(grav_errs)),
            }
        )

    keys = list(TOLERANCES.keys())
    summary = _summarize(rows, keys)
    return {
        "model": label,
        "format": "mjcf",
        "reference": "MuJoCo",
        "reference_version": mujoco.__version__,
        "seed": SEED,
        "configuration_count": len(rows),
        "base_pose": "randomized SE(3) freejoint position and orientation",
        "base_velocity_convention": (
            "mixed world-linear / body-angular twist (RobotDiff base_velocity_frame='mixed' "
            "matches MuJoCo mjJNT_FREE qvel)"
        ),
        "tolerances": TOLERANCES,
        "summary": summary,
        "passed": all(summary[k]["maximum"] <= TOLERANCES[k] for k in keys),
    }


def main() -> int:
    cache = _find_cache_root()
    unitree = cache / f"unitreerobotics_unitree_ros-{UNITREE_COMMIT}"
    menagerie = cache / f"google-deepmind_mujoco_menagerie-{MENAGERIE_COMMIT}"

    results = [
        compare_pinocchio_floating_base(
            ROOT / "examples/six_dof_arm/v1.urdf", label="examples/six_dof_arm/v1.urdf"
        ),
        compare_pinocchio_floating_base(
            unitree / "robots/go2_description/urdf/go2_description.urdf",
            label="unitree_ros/go2_description.urdf",
        ),
        compare_pinocchio_floating_base(
            unitree / "robots/g1_description/g1_23dof.urdf",
            label="unitree_ros/g1_23dof.urdf",
        ),
        compare_mujoco_floating_base(
            menagerie / "anybotics_anymal_b/anymal_b.xml",
            label="mujoco_menagerie/anybotics_anymal_b/anymal_b.xml",
        ),
        compare_mujoco_floating_base(
            menagerie / "boston_dynamics_spot/spot.xml",
            label="mujoco_menagerie/boston_dynamics_spot/spot.xml",
        ),
    ]
    out_path = Path(__file__).with_name("numerical_floating_base_results.json")
    out_path.write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8")
    for item in results:
        print(f"{item['model']} ({item['reference']}): {'PASS' if item['passed'] else 'FAIL'}")
    return 0 if all(item["passed"] for item in results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
