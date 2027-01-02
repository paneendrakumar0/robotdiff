"""Isolated Phase 3 reference worker comparing one cached model vs Pinocchio, MuJoCo, and Coal."""

from __future__ import annotations

import argparse
import json
import math
import os
import time
import warnings
from copy import copy
from pathlib import Path
from typing import Any

if os.name == "posix":
    import resource

for _blas_env in (
    "OPENBLAS_NUM_THREADS",
    "OMP_NUM_THREADS",
    "MKL_NUM_THREADS",
    "NUMEXPR_NUM_THREADS",
):
    os.environ.setdefault(_blas_env, "1")

import numpy as np  # noqa: E402
from lxml import etree  # noqa: E402
from scipy.spatial import ConvexHull, QhullError  # noqa: E402

from robotdiff.analysis import compute_jacobian, find_default_ee_link, sweep_workspace  # noqa: E402
from robotdiff.collision import (  # noqa: E402
    _adjacent_and_fixed_cluster_pairs,
    check_self_collisions,
)
from robotdiff.coordinates import build_joint_coordinate_map  # noqa: E402
from robotdiff.kinematics import (  # noqa: E402
    compute_kinematics,
    geometry_to_trimesh,
    rotation_matrix_to_rpy,
    se3_from_xyz_rpy,
)
from robotdiff.models import GeometryKind, Joint, JointType, Link, RobotModel  # noqa: E402
from robotdiff.parsers.xacro_parser import _expand_xacro_file  # noqa: E402
from robotdiff.zoo.cache import (  # noqa: E402
    CachedModel,
    ModelCache,
    load_cached_robot,
    scoped_model_environment,
)
from robotdiff.zoo.registry import ZooModelEntry, load_registry  # noqa: E402
from robotdiff.zoo.schema import ModelRepresentation  # noqa: E402

_ACTUATED_1DOF = (JointType.REVOLUTE, JointType.CONTINUOUS, JointType.PRISMATIC)
_DEFAULT_GRAVITY = np.array([0.0, 0.0, -9.80665], dtype=np.float64)
_FLOATING_CATEGORIES = frozenset(
    {
        "humanoid",
        "quadruped",
        "legged_wheeled",
        "drone",
        "mobile_robot",
        "simulation_benchmark",
    }
)


def _rotation_geodesic_rad(r_a: np.ndarray, r_b: np.ndarray) -> float:
    """Compute SO(3) geodesic angle via atan2 to avoid arccos(1 - eps) precision loss."""
    rel = r_a.T @ r_b
    vee = 0.5 * np.array(
        [rel[2, 1] - rel[1, 2], rel[0, 2] - rel[2, 0], rel[1, 0] - rel[0, 1]],
        dtype=np.float64,
    )
    return float(math.atan2(float(np.linalg.norm(vee)), 0.5 * (float(np.trace(rel)) - 1.0)))


def _apply_memory_limit(memory_mib: int) -> None:
    if memory_mib <= 0 or os.name != "posix":
        return
    limit_bytes = memory_mib * 1024 * 1024
    try:
        soft, hard = resource.getrlimit(resource.RLIMIT_AS)
        if hard == resource.RLIM_INFINITY or hard >= limit_bytes:
            resource.setrlimit(resource.RLIMIT_AS, (limit_bytes, hard))
        elif soft > hard:
            resource.setrlimit(resource.RLIMIT_AS, (hard, hard))
    except (OSError, ValueError):
        pass


def _err_stats(values: list[float]) -> dict[str, float | int | None]:
    if not values:
        return {"count": 0, "max": None, "mean": None, "rms": None}
    arr = np.asarray(values, dtype=np.float64)
    return {
        "count": int(arr.size),
        "max": float(np.max(arr)),
        "mean": float(np.mean(arr)),
        "rms": float(math.sqrt(float(np.mean(arr * arr)))),
    }


def _make_quantity(
    values: list[float],
    *,
    tolerance: float,
    unit: str,
    passed_override: bool | None = None,
    note: str | None = None,
) -> dict[str, Any]:
    stats = _err_stats(values)
    if not values and passed_override is None:
        return {
            "status": "not_applicable",
            "unit": unit,
            "tolerance": tolerance,
            **stats,
            **({"note": note} if note else {}),
        }
    passed = (
        passed_override
        if passed_override is not None
        else bool(stats["max"] is not None and stats["max"] <= tolerance)
    )
    out: dict[str, Any] = {
        "status": "passed" if passed else "failed",
        "unit": unit,
        "tolerance": tolerance,
        **stats,
    }
    if note:
        out["note"] = note
    return out


def _sample_configurations(
    robot: RobotModel,
    *,
    num_poses: int,
    rng: np.random.Generator,
) -> tuple[list[Joint], list[dict[str, float]]]:
    actuated = [
        joint
        for joint in robot.joints.values()
        if joint.joint_type in _ACTUATED_1DOF and joint.mimic_joint is None
    ]
    actuated.sort(key=lambda j: j.name)
    if not actuated:
        return actuated, [{}]

    poses: list[dict[str, float]] = []
    for _ in range(num_poses):
        pose: dict[str, float] = {}
        for joint in actuated:
            lo, hi = joint.lower, joint.upper
            if lo is not None and hi is not None and math.isfinite(lo) and math.isfinite(hi):
                if hi > lo:
                    margin = 0.1 * (hi - lo)
                    val = float(rng.uniform(lo + margin, hi - margin))
                else:
                    val = float(lo)
            elif joint.joint_type == JointType.PRISMATIC:
                val = float(rng.uniform(-0.1, 0.1))
            else:
                val = float(rng.uniform(-math.pi / 2.0, math.pi / 2.0))
            pose[joint.name] = val
        poses.append(pose)
    return actuated, poses


def _resolve_mimic_pose(robot: RobotModel, pose: dict[str, float]) -> dict[str, float]:
    full = dict(pose)
    for _ in range(len(robot.joints)):
        changed = False
        for name, joint in robot.joints.items():
            if name in full or joint.mimic_joint is None:
                continue
            if joint.mimic_joint in full:
                full[name] = joint.mimic_multiplier * full[joint.mimic_joint] + joint.mimic_offset
                changed = True
        if not changed:
            break
    return full


def _project_pin_jacobian(
    robot: RobotModel, pin_model: Any, full_jacobian: np.ndarray,
    independent_joints: list[str],
) -> np.ndarray:
    """Compare independent coordinates by applying the physical mimic velocity map."""
    mapping = build_joint_coordinate_map(robot)
    projected = np.zeros((full_jacobian.shape[0], len(independent_joints)))
    for column, root in enumerate(independent_joints):
        for name, mapped_root in mapping.roots.items():
            if mapped_root != root or not pin_model.existJointName(name):
                continue
            if robot.joints[name].joint_type not in _ACTUATED_1DOF:
                continue
            index = pin_model.idx_vs[pin_model.getJointId(name)]
            projected[:, column] += mapping.multipliers[name] * full_jacobian[:, index]
    return projected


def _pin_gravity_load(
    robot: RobotModel, pin_model: Any, physical_gravity: np.ndarray, name: str,
) -> float:
    """Return a generalized master load or the physical load of a follower."""
    mapping = build_joint_coordinate_map(robot)
    if robot.joints[name].mimic_joint is None:
        return sum(
            -mapping.multipliers[jname]
            * float(physical_gravity[pin_model.idx_vs[pin_model.getJointId(jname)]])
            for jname, root in mapping.roots.items()
            if root == name and pin_model.existJointName(jname)
            and robot.joints[jname].joint_type in _ACTUATED_1DOF
        )
    index = pin_model.idx_vs[pin_model.getJointId(name)]
    return -float(physical_gravity[index])


def _random_se3_pose(rng: np.random.Generator) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    xyz = rng.uniform(-1.5, 1.5, size=3).astype(np.float64)
    quat_xyzw = rng.normal(size=4).astype(np.float64)
    norm = float(np.linalg.norm(quat_xyzw))
    if norm < 1e-12:
        quat_xyzw = np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64)
    else:
        quat_xyzw /= norm
    qx, qy, qz, qw = quat_xyzw
    rot = np.array(
        [
            [1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qz * qw), 2.0 * (qx * qz + qy * qw)],
            [2.0 * (qx * qy + qz * qw), 1.0 - 2.0 * (qx * qx + qz * qz), 2.0 * (qy * qz - qx * qw)],
            [2.0 * (qx * qz - qy * qw), 2.0 * (qy * qz + qx * qw), 1.0 - 2.0 * (qx * qx + qy * qy)],
        ],
        dtype=np.float64,
    )
    return xyz, quat_xyzw, rot


def _copy_with_virtual_root_pose(
    robot: RobotModel, xyz: np.ndarray, rot: np.ndarray
) -> RobotModel:
    if robot.root_link is None:
        return robot
    cloned = copy(robot)
    cloned.links = dict(robot.links)
    cloned.joints = dict(robot.joints)
    world_name = "__rd_phase3_world__"
    while world_name in cloned.links:
        world_name += "_"
    jname = "__rd_phase3_root_pose__"
    while jname in cloned.joints:
        jname += "_"
    cloned.links[world_name] = Link(name=world_name)
    cloned.joints[jname] = Joint(
        name=jname,
        parent=world_name,
        child=robot.root_link,
        joint_type=JointType.FIXED,
        origin_xyz=xyz.copy(),
        origin_rpy=rotation_matrix_to_rpy(rot),
    )
    cloned.root_link = world_name
    return cloned


def _copy_with_mjcf_freejoint_pose(
    robot: RobotModel, joint_name: str, xyz: np.ndarray, rot: np.ndarray
) -> RobotModel:
    cloned = copy(robot)
    cloned.joints = dict(robot.joints)
    orig = cloned.joints[joint_name]
    updated = copy(orig)
    updated.origin_xyz = xyz.copy()
    updated.origin_rpy = rotation_matrix_to_rpy(rot)
    cloned.joints[joint_name] = updated
    return cloned


def _hull_volume(points: list[np.ndarray]) -> float | None:
    if len(points) < 4:
        return None
    pts = np.asarray(points, dtype=np.float64)
    if np.max(np.ptp(pts, axis=0)) < 1e-6:
        return None
    try:
        hull = ConvexHull(pts, qhull_options="QJ")
    except QhullError:
        return None
    return float(hull.volume) if math.isfinite(hull.volume) and hull.volume > 1e-12 else None


def _compare_workspace(
    rd_ee: list[np.ndarray],
    rd_base: list[np.ndarray],
    ref_ee: list[np.ndarray],
    ref_base: list[np.ndarray],
    *,
    robot: RobotModel,
    tolerance: float,
) -> dict[str, Any]:
    if not rd_ee or len(rd_ee) != len(ref_ee):
        return {"status": "not_applicable", "unit": "m", "tolerance": tolerance}
    pts_rd = np.asarray(rd_ee, dtype=np.float64)
    pts_ref = np.asarray(ref_ee, dtype=np.float64)
    base_rd = np.asarray(rd_base, dtype=np.float64)
    base_ref = np.asarray(ref_base, dtype=np.float64)

    bbox_min_err = float(np.max(np.abs(np.min(pts_rd, axis=0) - np.min(pts_ref, axis=0))))
    bbox_max_err = float(np.max(np.abs(np.max(pts_rd, axis=0) - np.max(pts_ref, axis=0))))
    reach_rd = float(np.max(np.linalg.norm(pts_rd - base_rd, axis=1)))
    reach_ref = float(np.max(np.linalg.norm(pts_ref - base_ref, axis=1)))
    reach_err = abs(reach_rd - reach_ref)

    vol_rd = _hull_volume(rd_ee)
    vol_ref = _hull_volume(ref_ee)
    vol_rel_err: float | None = None
    if vol_rd is not None and vol_ref is not None and vol_ref > 1e-12:
        vol_rel_err = abs(vol_rd - vol_ref) / vol_ref

    sweep_ok = True
    sweep_vol = None
    try:
        ws = sweep_workspace(robot, samples=min(50, max(10, len(rd_ee))), seed=20261228)
        sweep_vol = ws.hull_volume_m3
        if not math.isfinite(ws.max_reach_mm):
            sweep_ok = False
    except Exception:
        sweep_ok = False

    passed = (
        bbox_min_err <= tolerance
        and bbox_max_err <= tolerance
        and reach_err <= tolerance
        and (vol_rel_err is None or vol_rel_err <= 1e-6)
        and sweep_ok
    )
    return {
        "status": "passed" if passed else "failed",
        "unit": "m",
        "tolerance": tolerance,
        "samples": len(rd_ee),
        "bbox_min_error_m": bbox_min_err,
        "bbox_max_error_m": bbox_max_err,
        "reach_error_m": reach_err,
        "hull_volume_rel_error": vol_rel_err,
        "sweep_workspace_api_ok": sweep_ok,
        "sweep_workspace_hull_volume_m3": sweep_vol,
    }


def _build_pinocchio_model(
    cached: CachedModel, rep: ModelRepresentation, *, floating_base: bool
) -> Any:
    import pinocchio as pin

    if cached.format == "urdf":
        if floating_base:
            model = pin.buildModelFromUrdf(str(cached.entry_path), pin.JointModelFreeFlyer())
        else:
            model = pin.buildModelFromUrdf(str(cached.entry_path))
    elif cached.format == "xacro":
        xacro_args = dict(cached.xacro_args)
        with scoped_model_environment(cached):
            expanded_root = _expand_xacro_file(
                cached.entry_path, xacro_args=xacro_args or None
            )
        expanded_xml = etree.tostring(expanded_root, encoding="unicode")
        if floating_base:
            model = pin.buildModelFromXML(expanded_xml, pin.JointModelFreeFlyer())
        else:
            model = pin.buildModelFromXML(expanded_xml)
    else:
        raise ValueError(f"Unsupported Pinocchio format: {cached.format}")
    model.gravity.linear[:] = _DEFAULT_GRAVITY
    return model


def _set_pin_q_from_pose(
    pin_m: Any, q: np.ndarray, robot: RobotModel, pose: dict[str, float]
) -> None:
    full_pose = _resolve_mimic_pose(robot, pose)
    for jname, val in full_pose.items():
        if not pin_m.existJointName(jname):
            continue
        jid = pin_m.getJointId(jname)
        iq = pin_m.idx_qs[jid]
        nq = pin_m.nqs[jid]
        if nq == 1:
            q[iq] = val
        elif nq == 2:
            q[iq] = math.cos(val)
            q[iq + 1] = math.sin(val)


def _run_pinocchio_check(
    robot: RobotModel,
    cached: CachedModel,
    rep: ModelRepresentation,
    *,
    category: str,
    poses: list[dict[str, float]],
    kins: list[Any],
    tolerance: float = 1e-8,
) -> dict[str, Any]:
    import pinocchio as pin

    pin_m = _build_pinocchio_model(cached, rep, floating_base=True)
    pin_d = pin_m.createData()

    matched_links = [
        name
        for name in robot.links
        if pin_m.existFrame(name, pin.FrameType.BODY)
    ]
    body_fids = {name: pin_m.getFrameId(name, pin.FrameType.BODY) for name in matched_links}
    matched_1dof = [
        j
        for j in robot.joints.values()
        if j.joint_type in _ACTUATED_1DOF and pin_m.existJointName(j.name)
    ]

    limit_errs: list[float] = []
    for j in matched_1dof:
        jid = pin_m.getJointId(j.name)
        iq = pin_m.idx_qs[jid]
        nq = pin_m.nqs[jid]
        if nq == 1:
            lo_pin = float(pin_m.lowerPositionLimit[iq])
            hi_pin = float(pin_m.upperPositionLimit[iq])
            if j.lower is not None and math.isfinite(lo_pin) and abs(lo_pin) < 1e8:
                limit_errs.append(abs(float(j.lower) - lo_pin))
            if j.upper is not None and math.isfinite(hi_pin) and abs(hi_pin) < 1e8:
                limit_errs.append(abs(float(j.upper) - hi_pin))

    ee_jac_link = find_default_ee_link(robot)
    ee_ws_link = find_default_ee_link(robot, min_actuated_dofs=1) or robot.root_link

    mass_errs: list[float] = []
    com_errs: list[float] = []
    inertia_errs: list[float] = []
    fk_pos_errs: list[float] = []
    fk_rot_errs_rad: list[float] = []
    fk_rot_errs_deg: list[float] = []
    jac_errs: list[float] = []
    grav_errs: list[float] = []
    axis_errs: list[float] = []

    rd_ws_ee: list[np.ndarray] = []
    rd_ws_base: list[np.ndarray] = []
    ref_ws_ee: list[np.ndarray] = []
    ref_ws_base: list[np.ndarray] = []

    for pose, kin in zip(poses, kins, strict=True):
        q = pin.neutral(pin_m)
        _set_pin_q_from_pose(pin_m, q, robot, pose)
        pin.forwardKinematics(pin_m, pin_d, q)
        pin.computeJointJacobians(pin_m, pin_d, q)
        pin.updateFramePlacements(pin_m, pin_d)
        pin.centerOfMass(pin_m, pin_d, q)
        pin.ccrba(pin_m, pin_d, q, np.zeros(pin_m.nv))
        pin.computeGeneralizedGravity(pin_m, pin_d, q)

        mass_pin = float(pin_d.mass[0])
        mass_errs.append(abs(kin.total_mass_kg - mass_pin))
        com_errs.append(float(np.linalg.norm(kin.com_world_m - pin_d.com[0])))

        inertia_pin = np.asarray(pin_d.Ig.inertia, dtype=np.float64)
        inertia_scale = max(1.0, float(np.max(np.abs(inertia_pin))))
        inertia_errs.append(
            float(np.max(np.abs(kin.inertia_total_3x3 - inertia_pin))) / inertia_scale
        )

        for lname in matched_links:
            if lname not in kin.link_transforms:
                continue
            tf_rd = kin.link_transforms[lname]
            omf = pin_d.oMf[body_fids[lname]]
            fk_pos_errs.append(float(np.linalg.norm(tf_rd[:3, 3] - omf.translation)))
            rad = _rotation_geodesic_rad(tf_rd[:3, :3], omf.rotation)
            fk_rot_errs_rad.append(rad)
            fk_rot_errs_deg.append(math.degrees(rad))

        for j in matched_1dof:
            if j.parent not in kin.link_transforms:
                continue
            anorm = float(np.linalg.norm(j.axis))
            if anorm < 1e-12:
                continue
            jid = pin_m.getJointId(j.name)
            iv = pin_m.idx_vs[jid]
            j_loc = pin.getJointJacobian(pin_m, pin_d, jid, pin.ReferenceFrame.LOCAL)[:, iv]
            ax_local = j_loc[0:3] if j.joint_type == JointType.PRISMATIC else j_loc[3:6]
            ax_pin = pin_d.oMi[jid].rotation @ ax_local
            t_j = kin.link_transforms[j.parent] @ se3_from_xyz_rpy(j.origin_xyz, j.origin_rpy)
            ax_rd = t_j[:3, :3] @ (j.axis / anorm)
            axis_errs.append(float(np.linalg.norm(ax_rd - ax_pin)))

        if ee_jac_link and ee_jac_link in body_fids:
            jac_rd = compute_jacobian(robot, ee_link=ee_jac_link, kinematics=kin)
            if jac_rd is not None and jac_rd.active_joints:
                full_j_pin = pin.getFrameJacobian(
                    pin_m,
                    pin_d,
                    body_fids[ee_jac_link],
                    pin.ReferenceFrame.LOCAL_WORLD_ALIGNED,
                )
                j_pin = _project_pin_jacobian(
                    robot, pin_m, full_j_pin, jac_rd.active_joints
                )
                jac_errs.append(float(np.max(np.abs(jac_rd.jacobian - j_pin))))

        for jname, gl in kin.gravity_loads.items():
            if not pin_m.existJointName(jname):
                continue
            tau_pin = _pin_gravity_load(robot, pin_m, pin_d.g, jname)
            scale = max(1.0, abs(tau_pin))
            grav_errs.append(abs(gl.torque_nm - tau_pin) / scale)

        if (
            ee_ws_link
            and ee_ws_link in body_fids
            and robot.root_link in body_fids
            and ee_ws_link in kin.link_transforms
            and robot.root_link in kin.link_transforms
        ):
            rd_ws_ee.append(kin.link_transforms[ee_ws_link][:3, 3].copy())
            rd_ws_base.append(kin.link_transforms[robot.root_link][:3, 3].copy())
            ref_ws_ee.append(pin_d.oMf[body_fids[ee_ws_link]].translation.copy())
            ref_ws_base.append(pin_d.oMf[body_fids[robot.root_link]].translation.copy())

    fb_result: dict[str, Any] = {"status": "not_applicable", "reason": "fixed-base category"}
    is_floating = category in _FLOATING_CATEGORIES or any(
        j.joint_type in (JointType.FLOATING, JointType.BALL) for j in robot.joints.values()
    )
    if is_floating and robot.root_link is not None:
        pin_ff = pin_m
        pd_ff = pin_d
        ff_fids = body_fids
        ff_rng = np.random.default_rng(20261229)
        fb_com: list[float] = []
        fb_inertia: list[float] = []
        fb_fk_pos: list[float] = []
        fb_fk_rot: list[float] = []
        fb_jac: list[float] = []
        fb_grav: list[float] = []
        for pose in poses:
            xyz, quat_xyzw, rot = _random_se3_pose(ff_rng)
            q_ff = pin.neutral(pin_ff)
            q_ff[0:3] = xyz
            q_ff[3:7] = quat_xyzw
            _set_pin_q_from_pose(pin_ff, q_ff, robot, pose)
            pin.forwardKinematics(pin_ff, pd_ff, q_ff)
            pin.computeJointJacobians(pin_ff, pd_ff, q_ff)
            pin.updateFramePlacements(pin_ff, pd_ff)
            pin.centerOfMass(pin_ff, pd_ff, q_ff)
            pin.ccrba(pin_ff, pd_ff, q_ff, np.zeros(pin_ff.nv))
            pin.computeGeneralizedGravity(pin_ff, pd_ff, q_ff)

            mv_robot = _copy_with_virtual_root_pose(robot, xyz, rot)
            mv_kin = compute_kinematics(mv_robot, joint_positions=pose)
            fb_com.append(float(np.linalg.norm(mv_kin.com_world_m - pd_ff.com[0])))
            inert_ff = np.asarray(pd_ff.Ig.inertia, dtype=np.float64)
            isc = max(1.0, float(np.max(np.abs(inert_ff))))
            fb_inertia.append(float(np.max(np.abs(mv_kin.inertia_total_3x3 - inert_ff))) / isc)
            for lname, fid_ff in ff_fids.items():
                if lname not in mv_kin.link_transforms:
                    continue
                tf_rd = mv_kin.link_transforms[lname]
                omf = pd_ff.oMf[fid_ff]
                fb_fk_pos.append(float(np.linalg.norm(tf_rd[:3, 3] - omf.translation)))
                fb_fk_rot.append(_rotation_geodesic_rad(tf_rd[:3, :3], omf.rotation))
            if ee_jac_link and ee_jac_link in ff_fids:
                jac_rd = compute_jacobian(mv_robot, ee_link=ee_jac_link, kinematics=mv_kin)
                if jac_rd is not None and jac_rd.active_joints:
                    full_j_ff = pin.getFrameJacobian(
                        pin_ff,
                        pd_ff,
                        ff_fids[ee_jac_link],
                        pin.ReferenceFrame.LOCAL_WORLD_ALIGNED,
                    )
                    j_ff = _project_pin_jacobian(
                        mv_robot, pin_ff, full_j_ff, jac_rd.active_joints
                    )
                    fb_jac.append(float(np.max(np.abs(jac_rd.jacobian - j_ff))))
            for jname, gl in mv_kin.gravity_loads.items():
                if not pin_ff.existJointName(jname):
                    continue
                tau_ff = _pin_gravity_load(mv_robot, pin_ff, pd_ff.g, jname)
                fb_grav.append(abs(gl.torque_nm - tau_ff) / max(1.0, abs(tau_ff)))

        all_fb = fb_com + fb_inertia + fb_fk_pos + fb_fk_rot + fb_jac + fb_grav
        fb_result = {
            "status": "passed" if (all_fb and max(all_fb) <= tolerance) else "failed",
            "configurations": len(poses),
            "tolerance": tolerance,
            "com_m": _err_stats(fb_com),
            "inertia_3x3_rel": _err_stats(fb_inertia),
            "fk_translation_m": _err_stats(fb_fk_pos),
            "fk_orientation_rad": _err_stats(fb_fk_rot),
            "jacobian_6xn": _err_stats(fb_jac),
            "gravity_loads_rel": _err_stats(fb_grav),
        }

    quantities = {
        "total_mass": _make_quantity(mass_errs, tolerance=tolerance, unit="kg"),
        "com": _make_quantity(com_errs, tolerance=tolerance, unit="m"),
        "inertia_3x3": _make_quantity(
            inertia_errs,
            tolerance=tolerance,
            unit="rel_kg_m2",
            note="Normalized by max(1.0, max(|I_ref|))",
        ),
        "fk_translation": _make_quantity(fk_pos_errs, tolerance=tolerance, unit="m"),
        "fk_orientation": _make_quantity(
            fk_rot_errs_rad,
            tolerance=tolerance,
            unit="rad",
            note=f"max_deg={max(fk_rot_errs_deg):.3e}" if fk_rot_errs_deg else None,
        ),
        "jacobian_6xn": _make_quantity(
            jac_errs,
            tolerance=tolerance,
            unit="max_abs",
            note=None if jac_errs else "No non-empty active EE chain",
        ),
        "gravity_loads": _make_quantity(
            grav_errs,
            tolerance=tolerance,
            unit="rel_Nm_or_N",
        ),
        "joint_limits": _make_quantity(
            limit_errs,
            tolerance=tolerance,
            unit="rad_or_m",
            note=None if limit_errs else "No finite Pinocchio bounds matched",
        ),
        "joint_axes": _make_quantity(axis_errs, tolerance=tolerance, unit="unit_vec_norm"),
        "workspace_sampled": _compare_workspace(
            rd_ws_ee,
            rd_ws_base,
            ref_ws_ee,
            ref_ws_base,
            robot=robot,
            tolerance=tolerance,
        ),
        "floating_base_se3": fb_result,
    }
    applicable = [q for q in quantities.values() if q["status"] != "not_applicable"]
    failed_names = [k for k, v in quantities.items() if v["status"] == "failed"]
    return {
        "reference": "Pinocchio",
        "reference_version": pin.__version__,
        "convention": (
            "World-frame Pinocchio FK, JointModelFreeFlyer for 6-DOF floating-base tests, "
            "LOCAL_WORLD_ALIGNED 6xN Jacobian, CCRBA composite inertia around total CoM, "
            "gravity=[0,0,-9.80665] compared against negative generalized gravity"
        ),
        "configurations": len(poses),
        "tolerance": tolerance,
        "all_applicable_passed": bool(applicable) and not failed_names,
        "failed_quantities": failed_names,
        "quantities": quantities,
    }


def _run_mujoco_check(
    robot: RobotModel,
    cached: CachedModel,
    *,
    poses: list[dict[str, float]],
    kins: list[Any],
    tolerance: float = 1e-8,
) -> dict[str, Any]:
    import mujoco

    mj_m = mujoco.MjModel.from_xml_path(str(cached.entry_path))
    mj_m.opt.gravity[:] = _DEFAULT_GRAVITY
    mj_d = mujoco.MjData(mj_m)

    body_ids: dict[str, int] = {}
    for lname in robot.links:
        bid = mujoco.mj_name2id(mj_m, mujoco.mjtObj.mjOBJ_BODY, lname)
        if bid > 0:
            body_ids[lname] = bid

    matched_1dof: list[tuple[Joint, int]] = []
    limit_errs: list[float] = []
    for j in robot.joints.values():
        if j.joint_type not in _ACTUATED_1DOF:
            continue
        jid = mujoco.mj_name2id(mj_m, mujoco.mjtObj.mjOBJ_JOINT, j.name)
        if jid >= 0:
            matched_1dof.append((j, jid))
            if bool(mj_m.jnt_limited[jid]):
                lo_mj, hi_mj = float(mj_m.jnt_range[jid, 0]), float(mj_m.jnt_range[jid, 1])
                if j.lower is not None:
                    limit_errs.append(abs(float(j.lower) - lo_mj))
                if j.upper is not None:
                    limit_errs.append(abs(float(j.upper) - hi_mj))

    has_equality = mj_m.neq > 0
    ee_jac_link = find_default_ee_link(robot)
    ee_ws_link = find_default_ee_link(robot, min_actuated_dofs=1) or robot.root_link

    mass_errs: list[float] = []
    com_errs: list[float] = []
    inertia_errs: list[float] = []
    fk_pos_errs: list[float] = []
    fk_rot_errs_rad: list[float] = []
    fk_rot_errs_deg: list[float] = []
    jac_errs: list[float] = []
    grav_errs: list[float] = []
    axis_errs: list[float] = []

    rd_ws_ee: list[np.ndarray] = []
    rd_ws_base: list[np.ndarray] = []
    ref_ws_ee: list[np.ndarray] = []
    ref_ws_base: list[np.ndarray] = []

    jacp = np.zeros((3, mj_m.nv), dtype=np.float64)
    jacr = np.zeros((3, mj_m.nv), dtype=np.float64)
    rne_out = np.zeros(mj_m.nv, dtype=np.float64)

    for pose, kin in zip(poses, kins, strict=True):
        mj_d.qpos[:] = mj_m.qpos0
        mj_d.qvel[:] = 0.0
        mj_d.qacc[:] = 0.0
        for j, jid in matched_1dof:
            if j.name in pose:
                mj_d.qpos[mj_m.jnt_qposadr[jid]] = pose[j.name]
        mujoco.mj_kinematics(mj_m, mj_d)
        mujoco.mj_comPos(mj_m, mj_d)
        mujoco.mj_rne(mj_m, mj_d, 0, rne_out)

        mass_mj = float(np.sum(mj_m.body_mass[1:]))
        mass_errs.append(abs(kin.total_mass_kg - mass_mj))
        com_mj = np.asarray(mj_d.subtree_com[0], dtype=np.float64)
        com_errs.append(float(np.linalg.norm(kin.com_world_m - com_mj)))

        inert_mj = np.zeros((3, 3), dtype=np.float64)
        for bid in range(1, mj_m.nbody):
            bm = float(mj_m.body_mass[bid])
            if bm <= 0.0:
                continue
            r_bi = mj_d.ximat[bid].reshape(3, 3)
            i_local = np.diag(mj_m.body_inertia[bid])
            i_world = r_bi @ i_local @ r_bi.T
            delta = mj_d.xipos[bid] - com_mj
            inert_mj += i_world + bm * (
                float(np.dot(delta, delta)) * np.eye(3) - np.outer(delta, delta)
            )
        inertia_errs.append(
            float(np.max(np.abs(kin.inertia_total_3x3 - inert_mj)))
            / max(1.0, float(np.max(np.abs(inert_mj))))
        )

        for lname, bid in body_ids.items():
            if lname not in kin.link_transforms:
                continue
            tf_rd = kin.link_transforms[lname]
            p_mj = mj_d.xpos[bid]
            r_mj = mj_d.xmat[bid].reshape(3, 3)
            fk_pos_errs.append(float(np.linalg.norm(tf_rd[:3, 3] - p_mj)))
            rad = _rotation_geodesic_rad(tf_rd[:3, :3], r_mj)
            fk_rot_errs_rad.append(rad)
            fk_rot_errs_deg.append(math.degrees(rad))

        for j, jid in matched_1dof:
            if j.parent not in kin.link_transforms:
                continue
            anorm = float(np.linalg.norm(j.axis))
            if anorm < 1e-12:
                continue
            ax_mj = np.asarray(mj_d.xaxis[jid], dtype=np.float64)
            ax_norm = float(np.linalg.norm(ax_mj))
            if ax_norm < 1e-12:
                continue
            ax_mj /= ax_norm
            t_j = kin.link_transforms[j.parent] @ se3_from_xyz_rpy(j.origin_xyz, j.origin_rpy)
            ax_rd = t_j[:3, :3] @ (j.axis / anorm)
            axis_errs.append(float(np.linalg.norm(ax_rd - ax_mj)))

        if ee_jac_link and ee_jac_link in body_ids:
            jac_rd = compute_jacobian(robot, ee_link=ee_jac_link, kinematics=kin)
            if jac_rd is not None and jac_rd.active_joints:
                bid_ee = body_ids[ee_jac_link]
                mujoco.mj_jac(mj_m, mj_d, jacp, jacr, mj_d.xpos[bid_ee], bid_ee)
                cols = [
                    mj_m.jnt_dofadr[mujoco.mj_name2id(mj_m, mujoco.mjtObj.mjOBJ_JOINT, jn)]
                    for jn in jac_rd.active_joints
                ]
                j_mj = np.vstack([jacp[:, cols], jacr[:, cols]])
                jac_errs.append(float(np.max(np.abs(jac_rd.jacobian - j_mj))))

        for jname, gl in kin.gravity_loads.items():
            jid = mujoco.mj_name2id(mj_m, mujoco.mjtObj.mjOBJ_JOINT, jname)
            if jid >= 0:
                dof = mj_m.jnt_dofadr[jid]
                tau_mj = float(-rne_out[dof])
                grav_errs.append(abs(gl.torque_nm - tau_mj) / max(1.0, abs(tau_mj)))

        if ee_ws_link and ee_ws_link in body_ids:
            bid_ws = body_ids[ee_ws_link]
            base_name = robot.root_link
            if (
                base_name in body_ids
                and ee_ws_link in kin.link_transforms
                and base_name in kin.link_transforms
            ):
                rd_ws_ee.append(kin.link_transforms[ee_ws_link][:3, 3].copy())
                rd_ws_base.append(kin.link_transforms[base_name][:3, 3].copy())
                ref_ws_ee.append(mj_d.xpos[bid_ws].copy())
                ref_ws_base.append(mj_d.xpos[body_ids[base_name]].copy())
            elif robot.root_link == "world" and ee_ws_link in kin.link_transforms:
                rd_ws_ee.append(kin.link_transforms[ee_ws_link][:3, 3].copy())
                rd_ws_base.append(np.zeros(3, dtype=np.float64))
                ref_ws_ee.append(mj_d.xpos[bid_ws].copy())
                ref_ws_base.append(np.zeros(3, dtype=np.float64))

    fb_result: dict[str, Any] = {"status": "not_applicable", "reason": "no MJCF freejoint"}
    free_jts = [j for j in robot.joints.values() if j.joint_type == JointType.FLOATING]
    if len(free_jts) == 1:
        fj = free_jts[0]
        fj_id = mujoco.mj_name2id(mj_m, mujoco.mjtObj.mjOBJ_JOINT, fj.name)
        if fj_id >= 0 and mj_m.jnt_type[fj_id] == mujoco.mjtJoint.mjJNT_FREE:
            adr = mj_m.jnt_qposadr[fj_id]
            ff_rng = np.random.default_rng(20261229)
            fb_com, fb_inertia, fb_fk_pos, fb_fk_rot, fb_jac, fb_grav = [], [], [], [], [], []
            for pose in poses:
                xyz, quat_xyzw, rot = _random_se3_pose(ff_rng)
                mj_d.qpos[:] = mj_m.qpos0
                mj_d.qpos[adr : adr + 3] = xyz
                mj_d.qpos[adr + 3 : adr + 7] = [
                    quat_xyzw[3],
                    quat_xyzw[0],
                    quat_xyzw[1],
                    quat_xyzw[2],
                ]
                for j, jid in matched_1dof:
                    if j.name in pose:
                        mj_d.qpos[mj_m.jnt_qposadr[jid]] = pose[j.name]
                mj_d.qvel[:] = 0.0
                mj_d.qacc[:] = 0.0
                mujoco.mj_kinematics(mj_m, mj_d)
                mujoco.mj_comPos(mj_m, mj_d)
                mujoco.mj_rne(mj_m, mj_d, 0, rne_out)

                mv_robot = _copy_with_mjcf_freejoint_pose(robot, fj.name, xyz, rot)
                mv_kin = compute_kinematics(mv_robot, joint_positions=pose)
                com_mj = np.asarray(mj_d.subtree_com[0], dtype=np.float64)
                fb_com.append(float(np.linalg.norm(mv_kin.com_world_m - com_mj)))
                inert_mj = np.zeros((3, 3), dtype=np.float64)
                for bid in range(1, mj_m.nbody):
                    bm = float(mj_m.body_mass[bid])
                    if bm <= 0.0:
                        continue
                    r_bi = mj_d.ximat[bid].reshape(3, 3)
                    delta = mj_d.xipos[bid] - com_mj
                    inert_mj += (
                        r_bi @ np.diag(mj_m.body_inertia[bid]) @ r_bi.T
                        + bm * (float(np.dot(delta, delta)) * np.eye(3) - np.outer(delta, delta))
                    )
                fb_inertia.append(
                    float(np.max(np.abs(mv_kin.inertia_total_3x3 - inert_mj)))
                    / max(1.0, float(np.max(np.abs(inert_mj))))
                )
                for lname, bid in body_ids.items():
                    if lname not in mv_kin.link_transforms:
                        continue
                    tf_rd = mv_kin.link_transforms[lname]
                    fb_fk_pos.append(float(np.linalg.norm(tf_rd[:3, 3] - mj_d.xpos[bid])))
                    fb_fk_rot.append(
                        _rotation_geodesic_rad(tf_rd[:3, :3], mj_d.xmat[bid].reshape(3, 3))
                    )
                if ee_jac_link and ee_jac_link in body_ids:
                    jac_rd = compute_jacobian(mv_robot, ee_link=ee_jac_link, kinematics=mv_kin)
                    if jac_rd is not None and jac_rd.active_joints:
                        bid_ee = body_ids[ee_jac_link]
                        mujoco.mj_jac(mj_m, mj_d, jacp, jacr, mj_d.xpos[bid_ee], bid_ee)
                        cols = [
                            mj_m.jnt_dofadr[
                                mujoco.mj_name2id(mj_m, mujoco.mjtObj.mjOBJ_JOINT, jn)
                            ]
                            for jn in jac_rd.active_joints
                        ]
                        j_mj = np.vstack([jacp[:, cols], jacr[:, cols]])
                        fb_jac.append(float(np.max(np.abs(jac_rd.jacobian - j_mj))))
                for jname, gl in mv_kin.gravity_loads.items():
                    jid = mujoco.mj_name2id(mj_m, mujoco.mjtObj.mjOBJ_JOINT, jname)
                    if jid >= 0:
                        tau_mj = float(-rne_out[mj_m.jnt_dofadr[jid]])
                        fb_grav.append(abs(gl.torque_nm - tau_mj) / max(1.0, abs(tau_mj)))

            all_fb = fb_com + fb_inertia + fb_fk_pos + fb_fk_rot + fb_jac + fb_grav
            fb_result = {
                "status": "passed" if (all_fb and max(all_fb) <= tolerance) else "failed",
                "configurations": len(poses),
                "tolerance": tolerance,
                "com_m": _err_stats(fb_com),
                "inertia_3x3_rel": _err_stats(fb_inertia),
                "fk_translation_m": _err_stats(fb_fk_pos),
                "fk_orientation_rad": _err_stats(fb_fk_rot),
                "jacobian_6xn": _err_stats(fb_jac),
                "gravity_loads_rel": _err_stats(fb_grav),
            }

    quantities = {
        "total_mass": _make_quantity(mass_errs, tolerance=tolerance, unit="kg"),
        "com": _make_quantity(com_errs, tolerance=tolerance, unit="m"),
        "inertia_3x3": _make_quantity(inertia_errs, tolerance=tolerance, unit="rel_kg_m2"),
        "fk_translation": _make_quantity(fk_pos_errs, tolerance=tolerance, unit="m"),
        "fk_orientation": _make_quantity(
            fk_rot_errs_rad,
            tolerance=tolerance,
            unit="rad",
            note=f"max_deg={max(fk_rot_errs_deg):.3e}" if fk_rot_errs_deg else None,
        ),
        "jacobian_6xn": _make_quantity(jac_errs, tolerance=tolerance, unit="max_abs"),
        "gravity_loads": _make_quantity(grav_errs, tolerance=tolerance, unit="rel_Nm_or_N"),
        "joint_limits": _make_quantity(limit_errs, tolerance=tolerance, unit="rad_or_m"),
        "joint_axes": _make_quantity(axis_errs, tolerance=tolerance, unit="unit_vec_norm"),
        "workspace_sampled": _compare_workspace(
            rd_ws_ee,
            rd_ws_base,
            ref_ws_ee,
            ref_ws_base,
            robot=robot,
            tolerance=tolerance,
        ),
        "floating_base_se3": fb_result,
    }
    applicable = [q for q in quantities.values() if q["status"] != "not_applicable"]
    failed_names = [k for k, v in quantities.items() if v["status"] == "failed"]
    return {
        "reference": "MuJoCo",
        "reference_version": mujoco.__version__,
        "convention": (
            "World-frame MuJoCo mj_kinematics/mj_comPos, parallel-axis composite inertia around "
            "subtree_com[0], mj_jac at body origin, mj_rne(flg_acc=0) pure gravity bias at "
            "gravity=[0,0,-9.80665]; MJCF freejoint tested across 100 SE(3) poses when present"
        ),
        "configurations": len(poses),
        "has_equality_constraints": has_equality,
        "equality_constraint_count": int(mj_m.neq),
        "tolerance": tolerance,
        "all_applicable_passed": bool(applicable) and not failed_names,
        "failed_quantities": failed_names,
        "quantities": quantities,
    }


def _coal_shape(geom: Any, *, convex_only: bool) -> tuple[Any | None, int, bool]:
    import coal

    if geom.kind == GeometryKind.BOX and geom.size is not None:
        return coal.Box(*map(float, geom.size)), 12, True
    if geom.kind == GeometryKind.SPHERE and geom.radius is not None:
        return coal.Sphere(float(geom.radius)), 0, True
    if geom.kind == GeometryKind.CYLINDER and geom.radius is not None and geom.length is not None:
        return coal.Cylinder(float(geom.radius), float(geom.length)), 0, True
    if geom.kind == GeometryKind.CAPSULE and geom.radius is not None and geom.length is not None:
        return coal.Capsule(float(geom.radius), float(geom.length)), 0, True
    if geom.kind == GeometryKind.MESH:
        try:
            tm = geometry_to_trimesh(geom)
        except Exception:
            return None, 0, False
        if tm is None or len(tm.vertices) == 0 or len(tm.faces) == 0:
            return None, 0, False
        mesh_obj = tm.convex_hull if convex_only else tm
        sv = coal.StdVec_Vec3s()
        sv.extend([np.asarray(v, dtype=np.float64) for v in mesh_obj.vertices])
        st = coal.StdVec_Triangle()
        st.extend([coal.Triangle(int(a), int(b), int(c)) for a, b, c in mesh_obj.faces])
        if convex_only:
            return coal.Convex(sv, st), len(mesh_obj.faces), False
        bvh = coal.BVHModelOBBRSS()
        bvh.beginModel(len(mesh_obj.faces), len(mesh_obj.vertices))
        bvh.addSubModel(sv, st)
        bvh.endModel()
        return bvh, len(mesh_obj.faces), False
    return None, 0, False


def _run_coal_check(
    robot: RobotModel, *, poses: list[dict[str, float]], kins: list[Any]
) -> dict[str, Any]:
    import coal

    adjacent_pairs = _adjacent_and_fixed_cluster_pairs(robot)
    link_hulls: dict[str, list[tuple[Any, np.ndarray]]] = {}
    link_bvh: dict[str, list[tuple[Any, np.ndarray]]] = {}
    total_mesh_tris = 0
    skipped_meshes = 0

    for lname, link in robot.links.items():
        geoms = link.collisions or link.visuals
        h_list: list[tuple[Any, np.ndarray]] = []
        for g in geoms:
            sh, tris, _ = _coal_shape(g, convex_only=True)
            total_mesh_tris += tris
            if sh is not None:
                h_list.append((sh, se3_from_xyz_rpy(g.origin_xyz, g.origin_rpy)))
            elif g.kind == GeometryKind.MESH:
                skipped_meshes += 1
        if h_list:
            link_hulls[lname] = h_list

    if len(link_hulls) < 2:
        return {
            "reference": "Coal",
            "reference_version": coal.__version__,
            "status": "not_applicable",
            "reason": (
                "fewer than 2 links with readable collision/visual geometry"
                if not skipped_meshes
                else (
                    f"skipped {skipped_meshes} unreadable meshes "
                    "(e.g. DAE without pycollada)"
                )
            ),
        }

    # Check if there is at least one non-adjacent pair
    names = sorted(link_hulls)
    checked_pair_list = [
        (names[i], names[j])
        for i in range(len(names))
        for j in range(i + 1, len(names))
        if (
            (names[i], names[j])
            if names[i] <= names[j]
            else (names[j], names[i])
        )
        not in adjacent_pairs
    ]
    if not checked_pair_list:
        return {
            "reference": "Coal",
            "reference_version": coal.__version__,
            "status": "not_applicable",
            "reason": "0 non-adjacent collision pairs",
        }

    # Exact triangle BVH for conservativeness quantification when mesh budget is reasonable
    bvh_enabled = total_mesh_tris <= 120000
    if bvh_enabled:
        for lname in names:
            geoms = robot.links[lname].collisions or robot.links[lname].visuals
            b_list: list[tuple[Any, np.ndarray]] = []
            for g in geoms:
                sh, _, _ = _coal_shape(g, convex_only=False)
                if sh is not None:
                    b_list.append((sh, se3_from_xyz_rpy(g.origin_xyz, g.origin_rpy)))
            if b_list:
                link_bvh[lname] = b_list

    # Retain the predeclared 2e-4 m boundary band for comparison with prior
    # runs. Primitive shrink can shift separation by up to 2e-5 m; the stricter
    # GJK stopping rule may reduce, but has not independently bounded, the rest.
    clearance_tol = 2.0e-4

    req_dist = coal.DistanceRequest()
    req_col = coal.CollisionRequest()

    clearance_errs: list[float] = []
    bvh_vs_hull_deltas: list[float] = []
    pair_exact_matches = 0
    pair_non_boundary_matches = 0
    non_boundary_total = 0

    for idx, (_pose, kin) in enumerate(zip(poses, kins, strict=True)):
        rd_col = check_self_collisions(robot, kinematics=kin, compute_clearance=True)
        rd_pairs = {p.pair_key for p in rd_col.colliding_pairs}

        coal_pairs: set[tuple[str, str]] = set()
        coal_min_signed = float("inf")
        coal_pair_signed: dict[tuple[str, str], float] = {}

        tfs: dict[str, list[tuple[Any, Any]]] = {}
        for lname in names:
            if lname not in kin.link_transforms:
                continue
            lt = kin.link_transforms[lname]
            tfs[lname] = [
                (sh, coal.Transform3s((lt @ org)[:3, :3], (lt @ org)[:3, 3]))
                for sh, org in link_hulls[lname]
            ]

        for a, b in checked_pair_list:
            if a not in tfs or b not in tfs:
                continue
            pair = (a, b) if a <= b else (b, a)
            hit = False
            pair_min = float("inf")
            for s1, tf1 in tfs[a]:
                for s2, tf2 in tfs[b]:
                    if coal.collide(s1, tf1, s2, tf2, req_col, coal.CollisionResult()):
                        hit = True
                    d = float(coal.distance(s1, tf1, s2, tf2, req_dist, coal.DistanceResult()))
                    if d < pair_min:
                        pair_min = d
            if hit:
                coal_pairs.add(pair)
            coal_pair_signed[pair] = pair_min
            if pair_min < coal_min_signed:
                coal_min_signed = pair_min

        if rd_pairs == coal_pairs:
            pair_exact_matches += 1
        sym_diff = rd_pairs ^ coal_pairs
        # Ignore boundary grazing disagreements strictly within the tessellation/margin band
        boundary_only = bool(sym_diff) and all(
            abs(coal_pair_signed.get(p, 0.0)) <= clearance_tol for p in sym_diff
        )
        if not sym_diff or boundary_only:
            pair_non_boundary_matches += 1
        non_boundary_total += 1

        if rd_col.min_clearance_m is not None and math.isfinite(coal_min_signed):
            coal_clamped = max(0.0, coal_min_signed)
            clearance_errs.append(abs(float(rd_col.min_clearance_m) - coal_clamped))

        # Check raw triangle BVH vs ConvexHull delta on first 10 poses
        if bvh_enabled and idx < 10:
            tfs_bvh: dict[str, list[tuple[Any, Any]]] = {}
            for lname in names:
                if lname not in kin.link_transforms or lname not in link_bvh:
                    continue
                lt = kin.link_transforms[lname]
                tfs_bvh[lname] = [
                    (sh, coal.Transform3s((lt @ org)[:3, :3], (lt @ org)[:3, 3]))
                    for sh, org in link_bvh[lname]
                ]
            bvh_min = float("inf")
            for a, b in checked_pair_list:
                if a not in tfs_bvh or b not in tfs_bvh:
                    continue
                for s1, tf1 in tfs_bvh[a]:
                    for s2, tf2 in tfs_bvh[b]:
                        d = float(coal.distance(s1, tf1, s2, tf2, req_dist, coal.DistanceResult()))
                        if d < bvh_min:
                            bvh_min = d
            if math.isfinite(bvh_min) and math.isfinite(coal_min_signed):
                bvh_vs_hull_deltas.append(max(0.0, bvh_min) - max(0.0, coal_min_signed))

    clear_q = _make_quantity(
        clearance_errs,
        tolerance=clearance_tol,
        unit="m",
        note="Predeclared conservative 2e-4 m boundary band; includes primitive shrink",
    )
    pair_passed = pair_non_boundary_matches == non_boundary_total
    return {
        "reference": "Coal",
        "reference_version": coal.__version__,
        "convention": (
            "Unshrunk Coal Box/Sphere/Cylinder/Capsule/Convex vs RobotDiff check_self_collisions "
            "(clamping signed distance at >= 0.0 for penetrating pairs)"
        ),
        "configurations": len(poses),
        "checked_pairs": len(checked_pair_list),
        "skipped_unreadable_meshes": skipped_meshes,
        "all_applicable_passed": pair_passed and clear_q["status"] == "passed",
        "quantities": {
            "collision_detection": {
                "status": "passed" if pair_passed else "failed",
                "exact_pair_set_matches": pair_exact_matches,
                "non_boundary_matches": pair_non_boundary_matches,
                "configurations": len(poses),
                "boundary_band_m": clearance_tol,
            },
            "clearance": clear_q,
            "bvh_vs_convex_hull_delta": _make_quantity(
                bvh_vs_hull_deltas,
                tolerance=1.0,
                unit="m",
                passed_override=True if bvh_vs_hull_deltas else None,
                note="Informational conservative gap (raw triangle BVH minus ConvexHull)",
            ),
        },
    }


def evaluate_representation(
    model: ZooModelEntry,
    rep: ModelRepresentation,
    *,
    cache: ModelCache,
    num_poses: int = 100,
    seed: int = 20261228,
    offline: bool = False,
) -> dict[str, Any]:
    t0 = time.monotonic()
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        cached = cache.fetch(model, rep, offline=offline, verify_integrity=True)
        robot = load_cached_robot(cached)

    rng = np.random.default_rng(seed)
    actuated, poses = _sample_configurations(robot, num_poses=num_poses, rng=rng)
    kins = [compute_kinematics(robot, joint_positions=pose) for pose in poses]

    checks: list[dict[str, Any]] = []
    if rep.format in ("urdf", "xacro"):
        checks.append(
            _run_pinocchio_check(
                robot,
                cached,
                rep,
                category=model.category,
                poses=poses,
                kins=kins,
                tolerance=1e-8,
            )
        )
    elif rep.format == "mjcf":
        checks.append(_run_mujoco_check(robot, cached, poses=poses, kins=kins, tolerance=1e-8))

    checks.append(_run_coal_check(robot, poses=poses, kins=kins))

    elapsed_s = round(time.monotonic() - t0, 3)
    rss_kb = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
    peak_rss_mb = round(rss_kb / 1024.0, 2) if os.name == "posix" else None

    return {
        "model_id": model.id,
        "representation_id": rep.id,
        "format": rep.format,
        "category": model.category,
        "manufacturer": model.manufacturer,
        "license": rep.license,
        "revision": rep.revision,
        "entry_sha256": cached.entry_sha256,
        "links": len(robot.links),
        "joints": len(robot.joints),
        "actuated_1dof_joints": len(actuated),
        "configurations": len(poses),
        "elapsed_s": elapsed_s,
        "peak_rss_mb": peak_rss_mb,
        "reference_checks": checks,
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--rep-id", required=True)
    parser.add_argument("--cache-dir", type=Path, required=True)
    parser.add_argument("--max-cache-mb", type=int, default=8192)
    parser.add_argument("--num-poses", type=int, default=100)
    parser.add_argument("--seed", type=int, default=20261228)
    parser.add_argument("--memory-mib", type=int, default=3584)
    parser.add_argument("--offline", action="store_true")
    args = parser.parse_args()

    _apply_memory_limit(args.memory_mib)
    reg = load_registry()
    model, rep = next(
        (m, r) for m in reg.models for r in m.representations if r.id == args.rep_id
    )
    cache = ModelCache(
        cache_dir=args.cache_dir,
        max_cache_mb=args.max_cache_mb,
        allow_restricted_downloads=False,
    )
    payload = evaluate_representation(
        model,
        rep,
        cache=cache,
        num_poses=args.num_poses,
        seed=args.seed,
        offline=args.offline,
    )
    print(json.dumps(payload, allow_nan=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
