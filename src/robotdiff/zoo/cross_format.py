"""Cross-format correspondence analysis and optional MuJoCo/Pinocchio verification."""

from __future__ import annotations

import importlib.util
import math
import re
from typing import Any

import numpy as np

from robotdiff.analysis import compute_jacobian, find_default_ee_link
from robotdiff.coordinates import JointCoordinateMap, build_joint_coordinate_map
from robotdiff.kinematics import compute_kinematics
from robotdiff.models import JointType, RobotModel
from robotdiff.zoo.cache import CachedModel, load_cached_robot

_ACTUATED_TYPES = frozenset({JointType.REVOLUTE, JointType.CONTINUOUS, JointType.PRISMATIC})
_NORM_STRIP_RE = re.compile(r"(?:_link|_joint|_body|link_|joint_)+")


def _project_reference_jacobian(
    physical: np.ndarray,
    independent: list[str],
    coordinates: JointCoordinateMap,
    columns: dict[str, int],
) -> np.ndarray:
    projected = np.zeros((physical.shape[0], len(independent)), dtype=np.float64)
    for col, root in enumerate(independent):
        for name, mapped_root in coordinates.roots.items():
            if mapped_root == root and name in columns:
                projected[:, col] += coordinates.multipliers[name] * physical[:, columns[name]]
    return projected


def _project_reference_gravity(
    name: str,
    coordinates: JointCoordinateMap,
    columns: dict[str, int],
    physical: np.ndarray,
) -> float:
    if name != coordinates.roots.get(name):
        return float(physical[columns[name]]) if name in columns else 0.0
    return sum(
        coordinates.multipliers[joint] * float(physical[index])
        for joint, index in columns.items()
        if coordinates.roots.get(joint) == name
    )


def _canon_name(raw: str) -> str:
    lower = raw.lower()
    if "::" in lower:
        lower = lower.split("::")[-1]
    stripped = _NORM_STRIP_RE.sub("_", lower).strip("_")
    return re.sub(r"[^a-z0-9]+", "", stripped) or re.sub(r"[^a-z0-9]+", "", lower)


def match_names(
    names_a: list[str], names_b: list[str]
) -> tuple[list[tuple[str, str]], list[str], list[str]]:
    """Establish explicit 1-to-1 link or joint correspondence across format naming conventions."""
    pairs: list[tuple[str, str]] = []
    used_a: set[str] = set()
    used_b: set[str] = set()

    set_b = set(names_b)
    for name_a in names_a:
        if name_a in set_b and name_a not in used_b:
            pairs.append((name_a, name_a))
            used_a.add(name_a)
            used_b.add(name_a)

    canon_b: dict[str, list[str]] = {}
    for name_b in names_b:
        if name_b not in used_b:
            canon_b.setdefault(_canon_name(name_b), []).append(name_b)

    for name_a in names_a:
        if name_a in used_a:
            continue
        key = _canon_name(name_a)
        candidates = [c for c in canon_b.get(key, []) if c not in used_b]
        if candidates:
            chosen = candidates[0]
            pairs.append((name_a, chosen))
            used_a.add(name_a)
            used_b.add(chosen)

    unmatched_a = [n for n in names_a if n not in used_a]
    unmatched_b = [n for n in names_b if n not in used_b]
    return pairs, unmatched_a, unmatched_b


def _rotation_geodesic_deg(r1: np.ndarray, r2: np.ndarray) -> float:
    trace = float(np.trace(r1.T @ r2))
    cos_theta = max(-1.0, min(1.0, 0.5 * (trace - 1.0)))
    return float(math.degrees(math.acos(cos_theta)))


def compare_robot_models(
    model_a: RobotModel,
    model_b: RobotModel,
    *,
    robot_id: str,
    rep_a_id: str,
    rep_b_id: str,
    seed: int = 20261223,
) -> dict[str, Any]:
    """Compare structure, coordinates, units, and kinematics across two format representations."""
    link_pairs, only_links_a, only_links_b = match_names(
        list(model_a.links.keys()),
        list(model_b.links.keys()),
    )
    joint_pairs, only_joints_a, only_joints_b = match_names(
        list(model_a.joints.keys()),
        list(model_b.joints.keys()),
    )

    act_a = {n: j for n, j in model_a.joints.items() if j.joint_type in _ACTUATED_TYPES}
    act_b = {n: j for n, j in model_b.joints.items() if j.joint_type in _ACTUATED_TYPES}

    kin_a0 = compute_kinematics(model_a)
    kin_b0 = compute_kinematics(model_b)

    mass_a = float(kin_a0.total_mass_kg)
    mass_b = float(kin_b0.total_mass_kg)
    mass_delta = mass_b - mass_a
    mass_rel_pct = (abs(mass_delta) / mass_a * 100.0) if mass_a > 1e-9 else None

    com_delta_m = float(np.linalg.norm(kin_b0.com_world_m - kin_a0.com_world_m))

    # Build a deterministic matched pose over paired actuated joints whose axes/limits align.
    rng = np.random.default_rng(seed)
    pose_a: dict[str, float] = {}
    pose_b: dict[str, float] = {}
    limit_diffs: list[float] = []
    matched_actuated: list[tuple[str, str]] = []
    sampled_independent: list[tuple[str, str]] = []
    for ja_name, jb_name in joint_pairs:
        ja = model_a.joints[ja_name]
        jb = model_b.joints[jb_name]
        if ja.joint_type in _ACTUATED_TYPES and jb.joint_type in _ACTUATED_TYPES:
            matched_actuated.append((ja_name, jb_name))
            if (
                ja.lower is not None
                and ja.upper is not None
                and jb.lower is not None
                and jb.upper is not None
            ):
                limit_diffs.append(max(abs(ja.lower - jb.lower), abs(ja.upper - jb.upper)))
            if ja.mimic_joint is not None or jb.mimic_joint is not None:
                continue
            sampled_independent.append((ja_name, jb_name))
            if (
                ja.lower is not None and ja.upper is not None
                and jb.lower is not None and jb.upper is not None
            ):
                lo = max(ja.lower, jb.lower)
                hi = min(ja.upper, jb.upper)
                val = (
                    float(rng.uniform(lo + 0.1 * (hi - lo), hi - 0.1 * (hi - lo)))
                    if hi > lo else 0.0
                )
            else:
                val = float(rng.uniform(-0.3, 0.3))
            pose_a[ja_name] = val
            pose_b[jb_name] = val

    kin_ap = compute_kinematics(model_a, joint_positions=pose_a)
    kin_bp = compute_kinematics(model_b, joint_positions=pose_b)

    fk_pos_diffs_zero: list[float] = []
    fk_rot_diffs_zero: list[float] = []
    fk_pos_diffs_pose: list[float] = []
    fk_rot_diffs_pose: list[float] = []
    for la, lb in link_pairs:
        t0_a = kin_a0.link_transforms.get(la)
        t0_b = kin_b0.link_transforms.get(lb)
        if t0_a is not None and t0_b is not None:
            fk_pos_diffs_zero.append(float(np.linalg.norm(t0_a[:3, 3] - t0_b[:3, 3])))
            fk_rot_diffs_zero.append(_rotation_geodesic_deg(t0_a[:3, :3], t0_b[:3, :3]))
        tp_a = kin_ap.link_transforms.get(la)
        tp_b = kin_bp.link_transforms.get(lb)
        if tp_a is not None and tp_b is not None:
            fk_pos_diffs_pose.append(float(np.linalg.norm(tp_a[:3, 3] - tp_b[:3, 3])))
            fk_rot_diffs_pose.append(_rotation_geodesic_deg(tp_a[:3, :3], tp_b[:3, :3]))

    gravity_diffs: list[float] = []
    for ja_name, jb_name in sampled_independent:
        ga = kin_ap.gravity_loads.get(ja_name)
        gb = kin_bp.gravity_loads.get(jb_name)
        if ga is not None and gb is not None:
            gravity_diffs.append(abs(ga.torque_nm - gb.torque_nm))

    differences: list[str] = []
    if only_links_a or only_links_b:
        differences.append(
            f"Unmatched links: {len(only_links_a)} in {model_a.source_format}, "
            f"{len(only_links_b)} in {model_b.source_format}"
        )
    if len(act_a) != len(act_b):
        differences.append(
            f"Actuated DOF differs upstream ({model_a.source_format}={len(act_a)} vs "
            f"{model_b.source_format}={len(act_b)}; e.g. gripper/mimic or floating joints)"
        )
    if mass_rel_pct is not None and mass_rel_pct > 1.0:
        differences.append(
            f"Upstream inertial mass differs by {mass_delta:+.4f} kg ({mass_rel_pct:.2f}%)"
        )
    max_pos_pose = max(fk_pos_diffs_pose, default=0.0)
    if max_pos_pose > 0.01:
        differences.append(
            f"Base mount or frame convention offset up to {max_pos_pose:.4f} m on matched links"
        )

    return {
        "robot_id": robot_id,
        "rep_a": rep_a_id,
        "rep_b": rep_b_id,
        "format_a": str(model_a.source_format),
        "format_b": str(model_b.source_format),
        "correspondence": {
            "matched_links": link_pairs,
            "unmatched_links_a": only_links_a,
            "unmatched_links_b": only_links_b,
            "matched_joints": joint_pairs,
            "unmatched_joints_a": only_joints_a,
            "unmatched_joints_b": only_joints_b,
            "units_and_conventions": {
                "length": "meter",
                "angle": "radian",
                "mass": "kilogram",
                "root_a": model_a.root_link,
                "root_b": model_b.root_link,
            },
        },
        "physical_comparison": {
            "total_mass_a_kg": round(mass_a, 6),
            "total_mass_b_kg": round(mass_b, 6),
            "mass_delta_kg": round(mass_delta, 6),
            "mass_rel_diff_pct": round(mass_rel_pct, 4) if mass_rel_pct is not None else None,
            "com_zero_pose_delta_m": round(com_delta_m, 6),
            "actuated_dof_a": len(act_a),
            "actuated_dof_b": len(act_b),
            "matched_actuated_joints": len(matched_actuated),
            "sampled_independent_joint_pairs": len(sampled_independent),
            "joint_limit_max_diff": round(max(limit_diffs), 6) if limit_diffs else None,
            "fk_zero_pose_max_pos_diff_m": round(max(fk_pos_diffs_zero, default=0.0), 6),
            "fk_zero_pose_max_rot_diff_deg": round(max(fk_rot_diffs_zero, default=0.0), 4),
            "fk_sampled_pose_max_pos_diff_m": round(max_pos_pose, 6),
            "fk_sampled_pose_max_rot_diff_deg": round(max(fk_rot_diffs_pose, default=0.0), 4),
            "gravity_torque_max_diff_nm": round(max(gravity_diffs), 6) if gravity_diffs else None,
        },
        "intentional_differences": differences,
    }


def compare_cached_representations(
    cached_a: CachedModel,
    cached_b: CachedModel,
    *,
    robot_id: str,
) -> dict[str, Any]:
    """Load two cached representations and run cross-format correspondence comparison."""
    model_a = load_cached_robot(cached_a)
    model_b = load_cached_robot(cached_b)
    return compare_robot_models(
        model_a,
        model_b,
        robot_id=robot_id,
        rep_a_id=cached_a.representation_id,
        rep_b_id=cached_b.representation_id,
    )


def verify_against_mujoco(
    cached: CachedModel,
    *,
    num_poses: int = 25,
    seed: int = 20261223,
    tolerance: float = 1e-8,
) -> dict[str, Any]:
    """Verify an MJCF CachedModel against MuJoCo when the optional mujoco package is installed."""
    if importlib.util.find_spec("mujoco") is None:
        return {"available": False, "reference": "MuJoCo", "reason": "mujoco not installed"}
    if cached.format != "mjcf":
        return {"available": True, "reference": "MuJoCo", "skipped": "Requires MJCF representation"}

    import mujoco

    robot = load_cached_robot(cached)
    mj_model = mujoco.MjModel.from_xml_path(str(cached.entry_path))
    mj_model.opt.gravity[:] = [0.0, 0.0, -9.80665]
    mj_data = mujoco.MjData(mj_model)
    rng = np.random.default_rng(seed)

    mass_errs: list[float] = []
    com_errs: list[float] = []
    fk_pos_errs: list[float] = []
    fk_rot_errs: list[float] = []
    jac_errs: list[float] = []
    grav_errs: list[float] = []

    actuated = [
        n for n, j in robot.joints.items()
        if j.joint_type in _ACTUATED_TYPES and j.mimic_joint is None
    ]
    reference_columns = {
        name: mj_model.jnt_dofadr[jid]
        for name, joint in robot.joints.items()
        if joint.joint_type in _ACTUATED_TYPES
        and (jid := mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_JOINT, name)) >= 0
    }
    missing_mimic = [
        name for name, joint in robot.joints.items()
        if joint.mimic_joint is not None and name not in reference_columns
    ]
    if missing_mimic:
        return {
            "available": True, "reference": "MuJoCo",
            "skipped": f"Mimic joints absent from reference coordinates: {missing_mimic}",
        }
    ee = find_default_ee_link(robot)

    for _ in range(num_poses):
        positions: dict[str, float] = {}
        mj_data.qpos[:] = mj_model.qpos0
        for jname in actuated:
            jnt = robot.joints[jname]
            if jnt.lower is not None and jnt.upper is not None and jnt.upper > jnt.lower:
                mid = 0.5 * (jnt.lower + jnt.upper)
                half = 0.4 * (jnt.upper - jnt.lower)
                val = float(rng.uniform(mid - half, mid + half))
            elif jnt.joint_type == JointType.PRISMATIC:
                val = float(rng.uniform(-0.1, 0.1))
            else:
                val = float(rng.uniform(-math.pi / 2.0, math.pi / 2.0))
            positions[jname] = val
        coordinates = build_joint_coordinate_map(robot, positions)
        for jname, val in coordinates.positions.items():
            jid = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_JOINT, jname)
            if jid >= 0 and jname in reference_columns:
                mj_data.qpos[mj_model.jnt_qposadr[jid]] = val

        mujoco.mj_forward(mj_model, mj_data)
        kin = compute_kinematics(robot, joint_positions=positions)
        mass_errs.append(abs(kin.total_mass_kg - float(mj_model.body_mass.sum())))
        com_errs.append(float(np.linalg.norm(kin.com_world_m - mj_data.subtree_com[0])))

        for lname, xform in kin.link_transforms.items():
            bid = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_BODY, lname)
            if bid >= 0:
                fk_pos_errs.append(float(np.linalg.norm(xform[:3, 3] - mj_data.xpos[bid])))
                rot_diff = xform[:3, :3] - mj_data.xmat[bid].reshape(3, 3)
                fk_rot_errs.append(float(np.max(np.abs(rot_diff))))

        if ee is not None:
            bid = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_BODY, ee)
            jac = compute_jacobian(robot, ee_link=ee, joint_positions=positions, kinematics=kin)
            if bid >= 0 and jac is not None:
                lin = np.zeros((3, mj_model.nv))
                ang = np.zeros((3, mj_model.nv))
                mujoco.mj_jacBody(mj_model, mj_data, lin, ang, bid)
                if all(name in reference_columns for name in jac.active_joints):
                    ref_jac = _project_reference_jacobian(
                        np.vstack((lin, ang)), jac.active_joints,
                        coordinates, reference_columns,
                    )
                    jac_errs.append(float(np.max(np.abs(jac.jacobian - ref_jac))))

        for jname in actuated:
            load = kin.gravity_loads.get(jname)
            if load is not None and jname in reference_columns:
                ref_load = _project_reference_gravity(
                    jname, coordinates, reference_columns, mj_data.qfrc_bias
                )
                grav_errs.append(abs(load.torque_nm + ref_load))

    metrics = {
        "mass_error_kg_max": max(mass_errs, default=0.0),
        "com_error_m_max": max(com_errs, default=0.0),
        "fk_position_error_m_max": max(fk_pos_errs, default=0.0),
        "fk_rotation_error_max": max(fk_rot_errs, default=0.0),
        "jacobian_error_max": max(jac_errs, default=0.0),
        "gravity_load_error_max": max(grav_errs, default=0.0),
    }
    error_samples = {
        "mass_error_kg": mass_errs,
        "com_error_m": com_errs,
        "fk_position_error_m": fk_pos_errs,
        "fk_rotation_error": fk_rot_errs,
        "jacobian_error": jac_errs,
        "gravity_load_error": grav_errs,
    }
    return {
        "available": True,
        "reference": "MuJoCo",
        "reference_version": str(mujoco.__version__),
        "configuration_count": num_poses,
        "tolerance": tolerance,
        "metrics": metrics,
        "mean_errors": {key: float(np.mean(values)) if values else 0.0
                        for key, values in error_samples.items()},
        "rms_errors": {key: float(np.sqrt(np.mean(np.square(values)))) if values else 0.0
                       for key, values in error_samples.items()},
        "passed": all(v <= tolerance for v in metrics.values()),
    }


def _pin_body_frame_id(pin_model: Any, pin: Any, name: str) -> int:
    """Select the link body frame when a fixed joint shares its name."""
    return int(pin_model.getFrameId(name, pin.FrameType.BODY))


def verify_against_pinocchio(
    cached: CachedModel,
    *,
    num_poses: int = 25,
    seed: int = 20261223,
    tolerance: float = 1e-8,
) -> dict[str, Any]:
    """Verify a URDF CachedModel against Pinocchio when the optional pin package is installed."""
    if importlib.util.find_spec("pinocchio") is None:
        return {"available": False, "reference": "Pinocchio", "reason": "pinocchio not installed"}
    if cached.format != "urdf":
        return {
            "available": True,
            "reference": "Pinocchio",
            "skipped": "Requires URDF representation",
        }

    import pinocchio as pin

    robot = load_cached_robot(cached)
    pin_model = pin.buildModelFromUrdf(str(cached.entry_path), pin.JointModelFreeFlyer())
    pin_model.gravity.linear[:] = [0.0, 0.0, -9.80665]
    pin_data = pin_model.createData()
    rng = np.random.default_rng(seed)

    mass_errs: list[float] = []
    com_errs: list[float] = []
    fk_pos_errs: list[float] = []
    fk_rot_errs: list[float] = []
    jac_errs: list[float] = []
    grav_errs: list[float] = []

    actuated = [
        n
        for n, j in robot.joints.items()
        if j.joint_type in (JointType.REVOLUTE, JointType.PRISMATIC)
        and j.mimic_joint is None
    ]
    reference_columns = {
        name: pin_model.idx_vs[pin_model.getJointId(name)]
        for name, joint in robot.joints.items()
        if joint.joint_type in (JointType.REVOLUTE, JointType.PRISMATIC)
        and pin_model.existJointName(name)
    }
    missing_mimic = [
        name for name, joint in robot.joints.items()
        if joint.mimic_joint is not None and name not in reference_columns
    ]
    if missing_mimic:
        return {
            "available": True, "reference": "Pinocchio",
            "skipped": f"Mimic joints absent from reference coordinates: {missing_mimic}",
        }
    ee = find_default_ee_link(robot)

    for _ in range(num_poses):
        q = pin.neutral(pin_model)
        positions: dict[str, float] = {}
        for jname in actuated:
            jnt = robot.joints[jname]
            if jnt.lower is not None and jnt.upper is not None and jnt.upper > jnt.lower:
                mid = 0.5 * (jnt.lower + jnt.upper)
                half = 0.4 * (jnt.upper - jnt.lower)
                val = float(rng.uniform(mid - half, mid + half))
            elif jnt.joint_type == JointType.PRISMATIC:
                val = float(rng.uniform(-0.05, 0.05))
            else:
                val = float(rng.uniform(-math.pi / 2.0, math.pi / 2.0))
            positions[jname] = val
        coordinates = build_joint_coordinate_map(robot, positions)
        for jname, val in coordinates.positions.items():
            if jname not in reference_columns:
                continue
            jid = pin_model.getJointId(jname)
            if jid > 0 and pin_model.joints[jid].nq == 1:
                q[pin_model.idx_qs[jid]] = val

        pin.computeJointJacobians(pin_model, pin_data, q)
        pin.framesForwardKinematics(pin_model, pin_data, q)
        pin_com = pin.centerOfMass(pin_model, pin_data, q)
        pin_grav = pin.computeGeneralizedGravity(pin_model, pin_data, q)
        kin = compute_kinematics(robot, joint_positions=positions)

        mass_errs.append(abs(kin.total_mass_kg - float(pin.computeTotalMass(pin_model))))
        com_errs.append(float(np.linalg.norm(kin.com_world_m - pin_com)))

        for lname, xform in kin.link_transforms.items():
            fid = _pin_body_frame_id(pin_model, pin, lname)
            if fid < pin_model.nframes:
                ref = pin_data.oMf[fid]
                fk_pos_errs.append(float(np.linalg.norm(xform[:3, 3] - ref.translation)))
                fk_rot_errs.append(float(np.max(np.abs(xform[:3, :3] - ref.rotation))))

        if ee is not None and _pin_body_frame_id(pin_model, pin, ee) < pin_model.nframes:
            jac = compute_jacobian(robot, ee_link=ee, joint_positions=positions, kinematics=kin)
            if jac is not None:
                ref_jac = pin.getFrameJacobian(
                    pin_model,
                    pin_data,
                    _pin_body_frame_id(pin_model, pin, ee),
                    pin.ReferenceFrame.LOCAL_WORLD_ALIGNED,
                )
                if all(name in reference_columns for name in jac.active_joints):
                    projected = _project_reference_jacobian(
                        ref_jac, jac.active_joints, coordinates, reference_columns
                    )
                    jac_errs.append(float(np.max(np.abs(jac.jacobian - projected))))

        for jname, load in kin.gravity_loads.items():
            if jname in reference_columns:
                ref_load = _project_reference_gravity(
                    jname, coordinates, reference_columns, pin_grav
                )
                grav_errs.append(abs(load.torque_nm + ref_load))

    metrics = {
        "mass_error_kg_max": max(mass_errs, default=0.0),
        "com_error_m_max": max(com_errs, default=0.0),
        "fk_position_error_m_max": max(fk_pos_errs, default=0.0),
        "fk_rotation_error_max": max(fk_rot_errs, default=0.0),
        "jacobian_error_max": max(jac_errs, default=0.0),
        "gravity_load_error_max": max(grav_errs, default=0.0),
    }
    error_samples = {
        "mass_error_kg": mass_errs,
        "com_error_m": com_errs,
        "fk_position_error_m": fk_pos_errs,
        "fk_rotation_error": fk_rot_errs,
        "jacobian_error": jac_errs,
        "gravity_load_error": grav_errs,
    }
    return {
        "available": True,
        "reference": "Pinocchio",
        "reference_version": str(pin.__version__),
        "configuration_count": num_poses,
        "tolerance": tolerance,
        "metrics": metrics,
        "mean_errors": {
            key: float(np.mean(values)) if values else 0.0
            for key, values in error_samples.items()
        },
        "rms_errors": {
            key: float(np.sqrt(np.mean(np.square(values)))) if values else 0.0
            for key, values in error_samples.items()
        },
        "passed": all(v <= tolerance for v in metrics.values()),
    }
