"""Geometric Jacobian, Yoshikawa manipulability, singularity, and workspace sweep analysis."""

from __future__ import annotations

import math
from collections import deque
from collections.abc import Iterable, Mapping
from dataclasses import dataclass, field
from typing import Literal

import numpy as np
from numpy.typing import ArrayLike, NDArray
from scipy.spatial import ConvexHull, QhullError
from scipy.spatial.transform import Rotation

from robotdiff.coordinates import build_joint_coordinate_map
from robotdiff.exceptions import RobotDiffError
from robotdiff.kinematics import (
    GRAVITY_VECTOR,
    KinematicsSummary,
    collect_subtree,
    compute_kinematics,
    se3_from_xyz_rpy,
)
from robotdiff.models import Joint, JointType, RobotModel

_TOL = 1e-12
_ACTUATED_1DOF = frozenset({JointType.REVOLUTE, JointType.CONTINUOUS, JointType.PRISMATIC})
SINGULARITY_SIGMA_MIN_THRESHOLD = 1e-3
SINGULARITY_DROP_RATIO = 0.5


@dataclass(slots=True)
class JacobianMetrics:
    """Geometric Jacobian and manipulability metrics at a robot configuration."""

    ee_link: str
    active_joints: list[str]
    jacobian: NDArray[np.float64]
    manipulability_trans: float
    manipulability_full: float | None
    condition_number: float
    sigma_min: float
    sigma_max: float
    singular_values: list[float]


@dataclass(slots=True)
class JacobianDiff:
    """Comparison of end-effector Jacobian, manipulability, and conditioning."""

    old_metrics: JacobianMetrics | None = None
    new_metrics: JacobianMetrics | None = None
    manipulability_trans_old: float | None = None
    manipulability_trans_new: float | None = None
    manipulability_trans_delta_pct: float | None = None
    manipulability_full_old: float | None = None
    manipulability_full_new: float | None = None
    condition_number_old: float | None = None
    condition_number_new: float | None = None
    sigma_min_old: float | None = None
    sigma_min_new: float | None = None
    sigma_min_ratio: float | None = None


@dataclass(slots=True)
class JointSweepPeak:
    """Worst-case static gravity load discovered for an actuated joint across a sweep."""

    joint_name: str
    joint_type: str
    unit: str
    peak_abs_torque: float
    signed_peak_torque: float
    effort_limit: float | None
    peak_utilization_pct: float | None
    worst_pose: dict[str, float] = field(default_factory=dict)


@dataclass(slots=True)
class JointSweepPeakDiff:
    """Comparison of worst-case swept gravity torque between old and new models."""

    joint_name: str
    unit: str
    peak_old: float | None
    peak_new: float | None
    peak_delta: float | None
    effort_new: float | None
    utilization_old_pct: float | None
    utilization_new_pct: float | None
    worst_pose_new: dict[str, float] = field(default_factory=dict)


@dataclass(slots=True)
class WorkspaceSweepSummary:
    """Workspace volume and worst-case gravity torque summary across sampled poses."""

    samples: int
    seed: int
    ee_link: str | None
    bbox_min_m: NDArray[np.float64]
    bbox_max_m: NDArray[np.float64]
    bbox_volume_m3: float
    hull_volume_m3: float
    max_reach_mm: float
    joint_peaks: dict[str, JointSweepPeak] = field(default_factory=dict)


@dataclass(slots=True)
class WorkspaceSweepDiff:
    """Comparison of Monte Carlo workspace hull volumes and worst-case joint torques."""

    samples: int
    seed: int
    old_summary: WorkspaceSweepSummary
    new_summary: WorkspaceSweepSummary
    hull_volume_old_m3: float
    hull_volume_new_m3: float
    hull_volume_delta_m3: float
    hull_volume_delta_pct: float | None
    bbox_volume_old_m3: float
    bbox_volume_new_m3: float
    max_reach_old_mm: float
    max_reach_new_mm: float
    joint_peaks: list[JointSweepPeakDiff] = field(default_factory=list)


def _bfs_tree(
    model: RobotModel,
) -> tuple[dict[str, tuple[str, Joint]], dict[str, list[str]]]:
    if not model.links or model.root_link is None or model.root_link not in model.links:
        return {}, {}

    children_joints: dict[str, list[Joint]] = {name: [] for name in model.links}
    for joint in model.joints.values():
        if joint.parent in children_joints:
            children_joints[joint.parent].append(joint)

    parent_of: dict[str, tuple[str, Joint]] = {}
    tree_children: dict[str, list[str]] = {name: [] for name in model.links}
    visited = {model.root_link}
    queue: deque[str] = deque([model.root_link])
    while queue:
        curr = queue.popleft()
        for joint in children_joints.get(curr, ()):
            if joint.child in visited or joint.child not in model.links:
                continue
            visited.add(joint.child)
            parent_of[joint.child] = (curr, joint)
            tree_children[curr].append(joint.child)
            queue.append(joint.child)

    return parent_of, tree_children


def _chain_to_link(
    model: RobotModel,
    target_link: str,
    *,
    parent_of: dict[str, tuple[str, Joint]] | None = None,
) -> list[Joint]:
    if model.root_link is None or model.root_link not in model.links:
        raise RobotDiffError(f"Model '{model.name}' has no valid root link")
    if target_link not in model.links:
        raise RobotDiffError(
            f"End-effector link '{target_link}' does not exist in model '{model.name}'"
        )
    if target_link == model.root_link:
        return []

    parents = parent_of if parent_of is not None else _bfs_tree(model)[0]
    if target_link not in parents:
        raise RobotDiffError(
            f"End-effector link '{target_link}' is unreachable from root '{model.root_link}' "
            f"in model '{model.name}'"
        )

    chain: list[Joint] = []
    curr = target_link
    while curr != model.root_link:
        prev, joint = parents[curr]
        chain.append(joint)
        curr = prev
    chain.reverse()
    return chain


def find_default_ee_link(
    model: RobotModel,
    *,
    min_actuated_dofs: int = 2,
) -> str | None:
    """Identify the deepest leaf link reachable via at least min_actuated_dofs joints."""
    if not model.links or model.root_link is None or model.root_link not in model.links:
        return None

    parent_of, tree_children = _bfs_tree(model)
    reachable_links = {model.root_link, *parent_of}
    leaves = [name for name in model.links if name in reachable_links and not tree_children[name]]
    if not leaves:
        leaves = [name for name in model.links if name in reachable_links]

    best_link: str | None = None
    best_score: tuple[int, int, float] = (-1, -1, -1.0)
    for idx, lname in enumerate(leaves):
        chain = _chain_to_link(model, lname, parent_of=parent_of)
        actuated = sum(
            1
            for j in chain
            if j.joint_type in _ACTUATED_1DOF and j.mimic_joint is None
        )
        if actuated < min_actuated_dofs:
            continue
        span = sum(float(np.linalg.norm(j.origin_xyz)) for j in chain)
        score = (actuated, len(chain), span + 1e-9 * idx)
        if score > best_score:
            best_score = score
            best_link = lname

    return best_link


def compute_jacobian(
    model: RobotModel,
    *,
    ee_link: str | None = None,
    joint_positions: Mapping[str, float] | None = None,
    kinematics: KinematicsSummary | None = None,
    base_transform: ArrayLike | None = None,
    include_floating_base: bool = False,
    base_velocity_frame: Literal["world", "body", "mixed"] = "world",
) -> JacobianMetrics | None:
    """Compute the 6xN world-frame geometric Jacobian and manipulability metrics."""
    if base_velocity_frame not in ("world", "body", "mixed"):
        raise ValueError(
            f"Unsupported base_velocity_frame '{base_velocity_frame}'; "
            "expected 'world', 'body', or 'mixed'"
        )
    target_ee = ee_link if ee_link is not None else find_default_ee_link(model)
    if target_ee is None:
        return None

    parent_of, _ = _bfs_tree(model)
    chain = _chain_to_link(model, target_ee, parent_of=parent_of)
    kin = (
        kinematics
        if kinematics is not None
        else compute_kinematics(
            model, joint_positions=joint_positions, base_transform=base_transform
        )
    )
    if target_ee not in kin.link_transforms:
        raise RobotDiffError(
            f"End-effector link '{target_ee}' has no FK transform in model '{model.name}'"
        )

    p_ee = kin.link_transforms[target_ee][:3, 3]
    active_joints: list[str] = []
    cols: list[NDArray[np.float64]] = []

    if include_floating_base:
        floating_joint = next(
            (joint for joint in chain if joint.joint_type == JointType.FLOATING),
            None,
        )
        base_link = floating_joint.child if floating_joint is not None else model.root_link
        if base_link is None or base_link not in kin.link_transforms:
            raise RobotDiffError(
                f"Base link '{base_link}' has no FK transform in model '{model.name}'"
            )
        t_base = kin.link_transforms[base_link]
        p_base = t_base[:3, 3]
        r_base = t_base[:3, :3]
        r_vec = p_ee - p_base
        skew_r = np.array(
            [
                [0.0, -r_vec[2], r_vec[1]],
                [r_vec[2], 0.0, -r_vec[0]],
                [-r_vec[1], r_vec[0], 0.0],
            ],
            dtype=np.float64,
        )
        lin_block = r_base if base_velocity_frame == "body" else np.eye(3, dtype=np.float64)
        rot_map = np.eye(3, dtype=np.float64) if base_velocity_frame == "world" else r_base
        base_jac = np.vstack(
            [
                np.hstack([lin_block, -skew_r @ rot_map]),
                np.hstack([np.zeros((3, 3), dtype=np.float64), rot_map]),
            ]
        )
        active_joints.extend(
            [
                "floating_base_tx",
                "floating_base_ty",
                "floating_base_tz",
                "floating_base_rx",
                "floating_base_ry",
                "floating_base_rz",
            ]
        )
        cols.extend(base_jac[:, col_i] for col_i in range(6))

    coordinates = build_joint_coordinate_map(model, joint_positions)
    column_by_root: dict[str, int] = {}
    for joint in chain:
        if joint.joint_type not in _ACTUATED_1DOF:
            continue
        axis_norm = float(np.linalg.norm(joint.axis))
        if axis_norm < _TOL:
            continue
        t_parent = kin.link_transforms[joint.parent]
        t_joint_origin = t_parent @ se3_from_xyz_rpy(joint.origin_xyz, joint.origin_rpy)
        p_i = t_joint_origin[:3, 3]
        z_i = t_joint_origin[:3, :3] @ (joint.axis / axis_norm)

        if joint.joint_type == JointType.PRISMATIC:
            col = np.concatenate([z_i, np.zeros(3, dtype=np.float64)])
        else:
            col = np.concatenate([np.cross(z_i, p_ee - p_i), z_i])
        root = coordinates.roots[joint.name]
        multiplier = coordinates.multipliers[joint.name]
        if root not in column_by_root:
            column_by_root[root] = len(cols)
            active_joints.append(root)
            cols.append(np.zeros(6, dtype=np.float64))
        cols[column_by_root[root]] += multiplier * col

    if not cols:
        return JacobianMetrics(
            ee_link=target_ee,
            active_joints=[],
            jacobian=np.zeros((6, 0), dtype=np.float64),
            manipulability_trans=0.0,
            manipulability_full=None,
            condition_number=math.inf,
            sigma_min=0.0,
            sigma_max=0.0,
            singular_values=[],
        )

    jac = np.column_stack(cols).astype(np.float64)
    jac_v = jac[:3, :]
    w_trans = math.sqrt(max(0.0, float(np.linalg.det(jac_v @ jac_v.T))))
    w_full = (
        math.sqrt(max(0.0, float(np.linalg.det(jac @ jac.T))))
        if jac.shape[1] >= 6
        else None
    )

    s_full = np.linalg.svd(jac, compute_uv=False)
    sigma_max = float(s_full[0])
    sigma_min = float(s_full[-1])
    kappa = float(sigma_max / sigma_min) if sigma_min > _TOL else math.inf

    return JacobianMetrics(
        ee_link=target_ee,
        active_joints=active_joints,
        jacobian=jac,
        manipulability_trans=w_trans,
        manipulability_full=w_full,
        condition_number=kappa,
        sigma_min=sigma_min,
        sigma_max=sigma_max,
        singular_values=[float(v) for v in s_full],
    )


def diff_jacobians(
    old_model: RobotModel,
    new_model: RobotModel,
    *,
    ee_link: str | None = None,
    joint_positions: Mapping[str, float] | None = None,
    old_kinematics: KinematicsSummary | None = None,
    new_kinematics: KinematicsSummary | None = None,
) -> tuple[JacobianDiff | None, list[tuple[str, str, str]]]:
    """Compare end-effector Jacobians and return JacobianDiff + (code, target, msg) warnings."""
    old_metrics = compute_jacobian(
        old_model,
        ee_link=ee_link,
        joint_positions=joint_positions,
        kinematics=old_kinematics,
    )
    new_metrics = compute_jacobian(
        new_model,
        ee_link=ee_link,
        joint_positions=joint_positions,
        kinematics=new_kinematics,
    )

    if old_metrics is None and new_metrics is None:
        return None, []

    w_t_old = old_metrics.manipulability_trans if old_metrics is not None else None
    w_t_new = new_metrics.manipulability_trans if new_metrics is not None else None
    w_t_pct: float | None = None
    if w_t_old is not None and w_t_new is not None and abs(w_t_old) > _TOL:
        w_t_pct = (w_t_new - w_t_old) / w_t_old * 100.0

    sig_old = old_metrics.sigma_min if old_metrics is not None else None
    sig_new = new_metrics.sigma_min if new_metrics is not None else None
    sig_ratio: float | None = None
    if sig_old is not None and sig_new is not None and sig_old > _TOL:
        sig_ratio = sig_new / sig_old

    warnings_out: list[tuple[str, str, str]] = []
    if new_metrics is not None:
        dropped_below_abs = new_metrics.sigma_min < SINGULARITY_SIGMA_MIN_THRESHOLD and (
            old_metrics is None or old_metrics.sigma_min >= SINGULARITY_SIGMA_MIN_THRESHOLD
        )
        dropped_by_ratio = (
            old_metrics is not None
            and old_metrics.sigma_min > _TOL
            and new_metrics.sigma_min < old_metrics.sigma_min * SINGULARITY_DROP_RATIO
        )
        if dropped_below_abs or dropped_by_ratio:
            old_s = f"{old_metrics.sigma_min:.4g}" if old_metrics is not None else "n/a"
            warnings_out.append(
                (
                    "singularity_regression",
                    new_metrics.ee_link,
                    f"Jacobian sigma_min at '{new_metrics.ee_link}' degraded "
                    f"({old_s} -> {new_metrics.sigma_min:.4g})",
                )
            )

    jdiff = JacobianDiff(
        old_metrics=old_metrics,
        new_metrics=new_metrics,
        manipulability_trans_old=w_t_old,
        manipulability_trans_new=w_t_new,
        manipulability_trans_delta_pct=w_t_pct,
        manipulability_full_old=(
            old_metrics.manipulability_full if old_metrics is not None else None
        ),
        manipulability_full_new=(
            new_metrics.manipulability_full if new_metrics is not None else None
        ),
        condition_number_old=old_metrics.condition_number if old_metrics is not None else None,
        condition_number_new=new_metrics.condition_number if new_metrics is not None else None,
        sigma_min_old=sig_old,
        sigma_min_new=sig_new,
        sigma_min_ratio=sig_ratio,
    )
    return jdiff, warnings_out


def sweep_workspace(
    model: RobotModel,
    *,
    samples: int,
    seed: int = 42,
    ee_link: str | None = None,
    ignore_links: Iterable[str] = (),
) -> WorkspaceSweepSummary:
    """Sample joint limits to estimate convex workspace volume and peak gravity loads."""
    if samples <= 0:
        raise RobotDiffError(f"Sweep sample count must be positive, got {samples}")

    ignored = set(ignore_links)
    target_ee = (
        ee_link
        if ee_link is not None
        else (find_default_ee_link(model, min_actuated_dofs=1) or model.root_link)
    )
    parent_of, tree_children = _bfs_tree(model)
    if target_ee is not None and target_ee not in model.links:
        raise RobotDiffError(
            f"End-effector link '{target_ee}' does not exist in model '{model.name}'"
        )

    # Topological joint traversal order starting at root_link
    traversed_joints: list[Joint] = []
    if model.root_link is not None and model.root_link in model.links:
        q_bfs: deque[str] = deque([model.root_link])
        while q_bfs:
            p = q_bfs.popleft()
            for child in tree_children.get(p, ()):
                traversed_joints.append(parent_of[child][1])
                q_bfs.append(child)

    # Precompute origin SE(3), normalized axis, subtree descendant links, and sampling bounds
    joint_origin_mats = [se3_from_xyz_rpy(j.origin_xyz, j.origin_rpy) for j in traversed_joints]
    joint_child_origin_mats = [
        se3_from_xyz_rpy(j.child_origin_xyz, j.child_origin_rpy)
        if (np.any(j.child_origin_xyz) or np.any(j.child_origin_rpy))
        else None
        for j in traversed_joints
    ]
    joint_axes: list[NDArray[np.float64] | None] = []
    for j in traversed_joints:
        anorm = float(np.linalg.norm(j.axis))
        joint_axes.append((j.axis / anorm) if anorm > _TOL else None)

    subtree_cache: dict[str, list[str]] = {}

    sampled_indices: list[int] = []
    lows: list[float] = []
    highs: list[float] = []
    for idx, j in enumerate(traversed_joints):
        if j.joint_type in _ACTUATED_1DOF and j.mimic_joint is None:
            lo, hi = _joint_sample_bounds(j)
            sampled_indices.append(idx)
            lows.append(lo)
            highs.append(hi)

    actuated_entries: list[tuple[int, Joint, NDArray[np.float64], list[str]]] = []
    for idx, (j, ax) in enumerate(zip(traversed_joints, joint_axes, strict=True)):
        if j.joint_type in _ACTUATED_1DOF and ax is not None:
            desc = [
                ln
                for ln in collect_subtree(j.child, tree_children, subtree_cache)
                if ln not in ignored
            ]
            actuated_entries.append((idx, j, ax, desc))

    rng = np.random.default_rng(seed)
    if sampled_indices:
        low_arr = np.asarray(lows, dtype=np.float64)
        high_arr = np.asarray(highs, dtype=np.float64)
        q_matrix = rng.uniform(low_arr, high_arr, size=(samples, len(sampled_indices)))
    else:
        q_matrix = np.zeros((samples, 0), dtype=np.float64)

    joint_index_by_name = {j.name: idx for idx, j in enumerate(traversed_joints)}
    coordinates = build_joint_coordinate_map(model)

    ee_points = np.zeros((samples, 3), dtype=np.float64)
    base_pos = np.zeros(3, dtype=np.float64)
    max_reach_m = 0.0

    independent_entries = [entry for entry in actuated_entries if entry[1].mimic_joint is None]
    peak_abs_map: dict[str, float] = {j.name: -1.0 for _, j, _, _ in independent_entries}
    signed_peak_map: dict[str, float] = {j.name: 0.0 for _, j, _, _ in independent_entries}
    worst_pose_map: dict[str, dict[str, float]] = {
        j.name: {} for _, j, _, _ in independent_entries
    }

    root_link = model.root_link or ""
    eye4 = np.eye(4, dtype=np.float64)

    for s_idx in range(samples):
        q_row = q_matrix[s_idx]
        q_by_joint = [j.default_q for j in traversed_joints]
        pose_dict: dict[str, float] = {}
        for col, j_idx in enumerate(sampled_indices):
            val = float(q_row[col])
            q_by_joint[j_idx] = val
            pose_dict[traversed_joints[j_idx].name] = val

        for j_idx, j in enumerate(traversed_joints):
            if j.mimic_joint is not None:
                root = coordinates.roots[j.name]
                root_q = (
                    q_by_joint[joint_index_by_name[root]]
                    if root in joint_index_by_name
                    else coordinates.positions[root]
                )
                q_by_joint[j_idx] = coordinates.multipliers[j.name] * root_q + (
                    coordinates.offsets[j.name]
                )

        link_tf: dict[str, NDArray[np.float64]] = {root_link: eye4} if root_link else {}
        joint_origin_tf: list[NDArray[np.float64]] = [eye4] * len(traversed_joints)

        for j_idx, j in enumerate(traversed_joints):
            t_p = link_tf[j.parent]
            t_j_orig = t_p @ joint_origin_mats[j_idx]
            joint_origin_tf[j_idx] = t_j_orig
            ax = joint_axes[j_idx]
            q_val = q_by_joint[j_idx]
            if ax is not None and q_val != 0.0:
                if j.joint_type == JointType.PRISMATIC:
                    t_c = t_j_orig.copy()
                    t_c[:3, 3] = t_j_orig[:3, 3] + t_j_orig[:3, :3] @ (ax * q_val)
                elif j.joint_type in (JointType.REVOLUTE, JointType.CONTINUOUS):
                    t_c = t_j_orig.copy()
                    t_c[:3, :3] = t_j_orig[:3, :3] @ Rotation.from_rotvec(ax * q_val).as_matrix()
                else:
                    t_c = t_j_orig
            else:
                t_c = t_j_orig
            child_offset = joint_child_origin_mats[j_idx]
            if child_offset is not None:
                t_c = t_c @ child_offset
            link_tf[j.child] = t_c

        if target_ee and target_ee in link_tf:
            ee_pos = link_tf[target_ee][:3, 3]
            ee_points[s_idx] = ee_pos
            max_reach_m = max(max_reach_m, float(np.linalg.norm(ee_pos - base_pos)))

        for ln, t_w in link_tf.items():
            if ln in ignored:
                continue
            max_reach_m = max(max_reach_m, float(np.linalg.norm(t_w[:3, 3] - base_pos)))

        link_com_w = {
            ln: t_w[:3, :3] @ model.links[ln].com_local + t_w[:3, 3]
            for ln, t_w in link_tf.items()
        }

        generalized_torques: dict[str, float] = {name: 0.0 for name in peak_abs_map}
        for j_idx, j, ax, desc in actuated_entries:
            if not desc:
                continue
            t_j_orig = joint_origin_tf[j_idx]
            p_j = t_j_orig[:3, 3]
            axis_w = t_j_orig[:3, :3] @ ax
            if j.joint_type == JointType.PRISMATIC:
                tau = sum(
                    float(np.dot(model.links[ln].mass * GRAVITY_VECTOR, axis_w))
                    for ln in desc
                )
            else:
                tau = sum(
                    float(
                        np.dot(
                            np.cross(link_com_w[ln] - p_j, model.links[ln].mass * GRAVITY_VECTOR),
                            axis_w,
                        )
                    )
                    for ln in desc
                )
            root = coordinates.roots[j.name]
            if root in generalized_torques:
                generalized_torques[root] += coordinates.multipliers[j.name] * tau

        for name, tau in generalized_torques.items():
            abs_tau = abs(tau)
            if abs_tau > peak_abs_map[name]:
                peak_abs_map[name] = abs_tau
                signed_peak_map[name] = tau
                worst_pose_map[name] = dict(pose_dict)

    if len(ee_points) > 0:
        bbox_min = ee_points.min(axis=0)
        bbox_max = ee_points.max(axis=0)
        spans = np.maximum(bbox_max - bbox_min, 0.0)
        bbox_vol = float(spans[0] * spans[1] * spans[2])
    else:
        bbox_min = np.zeros(3, dtype=np.float64)
        bbox_max = np.zeros(3, dtype=np.float64)
        bbox_vol = 0.0

    hull_vol = 0.0
    if len(ee_points) >= 4:
        try:
            hull_vol = float(ConvexHull(ee_points).volume)
        except (QhullError, ValueError):
            hull_vol = 0.0

    peaks: dict[str, JointSweepPeak] = {}
    coupled_mass_roots = {
        coordinates.roots[dependent.name]
        for _, dependent, _, dependent_desc in actuated_entries
        if dependent.mimic_joint is not None
        and any(model.links[ln].mass > 1e-9 for ln in dependent_desc)
    }
    for _, j, _, desc in independent_entries:
        downstream_mass = sum(model.links[ln].mass for ln in desc)
        if (
            downstream_mass <= 1e-9
            and j.name not in coupled_mass_roots
        ) or peak_abs_map[j.name] < 0.0:
            continue
        peak_abs = peak_abs_map[j.name]
        util = (
            (peak_abs / j.effort * 100.0)
            if (j.effort is not None and j.effort > 0.0)
            else None
        )
        peaks[j.name] = JointSweepPeak(
            joint_name=j.name,
            joint_type=str(j.joint_type),
            unit="N" if j.joint_type == JointType.PRISMATIC else "Nm",
            peak_abs_torque=float(peak_abs),
            signed_peak_torque=float(signed_peak_map[j.name]),
            effort_limit=j.effort,
            peak_utilization_pct=float(util) if util is not None else None,
            worst_pose=worst_pose_map[j.name],
        )

    return WorkspaceSweepSummary(
        samples=samples,
        seed=seed,
        ee_link=target_ee,
        bbox_min_m=bbox_min,
        bbox_max_m=bbox_max,
        bbox_volume_m3=bbox_vol,
        hull_volume_m3=hull_vol,
        max_reach_mm=max_reach_m * 1000.0,
        joint_peaks=peaks,
    )


def _joint_sample_bounds(joint: Joint) -> tuple[float, float]:
    if (
        joint.lower is not None
        and joint.upper is not None
        and math.isfinite(joint.lower)
        and math.isfinite(joint.upper)
        and joint.lower <= joint.upper
    ):
        return float(joint.lower), float(joint.upper)
    if joint.joint_type == JointType.PRISMATIC:
        return -0.5, 0.5
    return -math.pi, math.pi


def diff_workspace_sweeps(
    old_model: RobotModel,
    new_model: RobotModel,
    *,
    samples: int,
    seed: int = 42,
    ee_link: str | None = None,
    ignore_links: Iterable[str] = (),
) -> WorkspaceSweepDiff:
    """Compare seeded Monte Carlo workspace volumes and peak gravity torques across two models."""
    old_sum = sweep_workspace(
        old_model, samples=samples, seed=seed, ee_link=ee_link, ignore_links=ignore_links
    )
    new_sum = sweep_workspace(
        new_model, samples=samples, seed=seed, ee_link=ee_link, ignore_links=ignore_links
    )

    hull_delta = new_sum.hull_volume_m3 - old_sum.hull_volume_m3
    hull_pct = (
        (hull_delta / old_sum.hull_volume_m3 * 100.0)
        if old_sum.hull_volume_m3 > _TOL
        else None
    )

    ordered_joints = list(new_sum.joint_peaks)
    for jname in old_sum.joint_peaks:
        if jname not in new_sum.joint_peaks:
            ordered_joints.append(jname)

    peak_diffs: list[JointSweepPeakDiff] = []
    for jname in ordered_joints:
        old_p = old_sum.joint_peaks.get(jname)
        new_p = new_sum.joint_peaks.get(jname)
        ref = new_p or old_p
        assert ref is not None
        v_old = old_p.peak_abs_torque if old_p else None
        v_new = new_p.peak_abs_torque if new_p else None
        v_delta = (v_new - v_old) if (v_old is not None and v_new is not None) else None
        peak_diffs.append(
            JointSweepPeakDiff(
                joint_name=jname,
                unit=ref.unit,
                peak_old=v_old,
                peak_new=v_new,
                peak_delta=v_delta,
                effort_new=new_p.effort_limit if new_p else None,
                utilization_old_pct=old_p.peak_utilization_pct if old_p else None,
                utilization_new_pct=new_p.peak_utilization_pct if new_p else None,
                worst_pose_new=dict(new_p.worst_pose) if new_p else {},
            )
        )

    return WorkspaceSweepDiff(
        samples=samples,
        seed=seed,
        old_summary=old_sum,
        new_summary=new_sum,
        hull_volume_old_m3=old_sum.hull_volume_m3,
        hull_volume_new_m3=new_sum.hull_volume_m3,
        hull_volume_delta_m3=hull_delta,
        hull_volume_delta_pct=hull_pct,
        bbox_volume_old_m3=old_sum.bbox_volume_m3,
        bbox_volume_new_m3=new_sum.bbox_volume_m3,
        max_reach_old_mm=old_sum.max_reach_mm,
        max_reach_new_mm=new_sum.max_reach_mm,
        joint_peaks=peak_diffs,
    )
