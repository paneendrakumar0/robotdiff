"""Semantic, kinematic, inertial, and physical regression diff engine."""

from __future__ import annotations

import fnmatch
import math
from collections.abc import Iterable, Mapping
from dataclasses import dataclass, field
from typing import Any, Literal

import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation

from robotdiff.analysis import (
    JacobianDiff,
    JacobianMetrics,
    JointSweepPeak,
    WorkspaceSweepDiff,
    WorkspaceSweepSummary,
    compute_jacobian,
    diff_jacobians,
    diff_workspace_sweeps,
    sweep_workspace,
)
from robotdiff.collision import CollisionPair, SelfCollisionResult, check_self_collisions
from robotdiff.kinematics import (
    JointGravityLoad,
    KinematicsSummary,
    SensorPose,
    compute_kinematics,
)
from robotdiff.models import (
    ControlJointConfig,
    Geometry,
    GeometryKind,
    Joint,
    JointType,
    Link,
    ParseWarning,
    RobotModel,
    Ros2ControlSystem,
    Transmission,
    _StrEnum,
)
from robotdiff.srdf import SrdfDiffResult, SrdfModel, diff_srdf, validate_srdf

_TOL = 1e-9


class Severity(_StrEnum):
    """Severity level for physical regressions and validation issues."""

    ERROR = "error"
    WARNING = "warning"


@dataclass(slots=True)
class Regression:
    """Red-flag physical or structural regression detected on a robot model."""

    severity: Severity
    code: str
    message: str
    target: str | None = None
    target_kind: Literal["link", "joint", "model", "sensor", "srdf", "control"] | None = None
    source_line: int | None = None
    source_uri: str | None = None


@dataclass(slots=True)
class LinkDiff:
    """Per-link physical and geometric differences."""

    name: str
    mass_old: float
    mass_new: float
    mass_delta: float
    mass_delta_pct: float | None
    com_old: NDArray[np.float64]
    com_new: NDArray[np.float64]
    com_shift_mm: float
    inertia_old: NDArray[np.float64]
    inertia_new: NDArray[np.float64]
    principal_inertia_old: NDArray[np.float64]
    principal_inertia_new: NDArray[np.float64]
    inertia_changed: bool
    visual_changes: list[str] = field(default_factory=list)
    collision_changes: list[str] = field(default_factory=list)


@dataclass(slots=True)
class JointDiff:
    """Per-joint kinematic and dynamic parameter differences."""

    name: str
    joint_type_old: str = ""
    joint_type_new: str = ""
    joint_type_changed: tuple[str, str] | None = None
    parent_changed: tuple[str, str] | None = None
    child_changed: tuple[str, str] | None = None
    origin_xyz_old: NDArray[np.float64] = field(default_factory=lambda: np.zeros(3))
    origin_xyz_new: NDArray[np.float64] = field(default_factory=lambda: np.zeros(3))
    origin_shift_mm: float = 0.0
    origin_rotation_deg: float = 0.0
    axis_old: NDArray[np.float64] = field(default_factory=lambda: np.array([1.0, 0.0, 0.0]))
    axis_new: NDArray[np.float64] = field(default_factory=lambda: np.array([1.0, 0.0, 0.0]))
    axis_angle_deg: float | None = None
    lower_old: float | None = None
    lower_new: float | None = None
    upper_old: float | None = None
    upper_new: float | None = None
    effort_old: float | None = None
    effort_new: float | None = None
    velocity_old: float | None = None
    velocity_new: float | None = None
    damping_old: float | None = None
    damping_new: float | None = None
    friction_old: float | None = None
    friction_new: float | None = None
    changed_fields: list[str] = field(default_factory=list)


@dataclass(slots=True)
class GravityTorqueDiff:
    """Per-joint static gravity load and effort utilization comparison."""

    joint_name: str
    joint_type: str
    unit: str
    torque_old: float | None
    torque_new: float | None
    torque_delta: float | None
    effort_old: float | None
    effort_new: float | None
    utilization_old_pct: float | None
    utilization_new_pct: float | None
    downstream_mass_old_kg: float
    downstream_mass_new_kg: float


@dataclass(slots=True)
class SelfCollisionDiff:
    """Comparison of non-adjacent link self-collisions between old and new models."""

    new_pairs: list[CollisionPair] = field(default_factory=list)
    resolved_pairs: list[CollisionPair] = field(default_factory=list)
    existing_pairs: list[CollisionPair] = field(default_factory=list)
    old_min_clearance_m: float | None = None
    new_min_clearance_m: float | None = None


@dataclass(slots=True)
class SensorDiff:
    """Comparison of a mounted sensor/camera/site pose across old and new models."""

    name: str
    kind: str
    status: Literal["added", "removed", "modified", "unchanged"]
    parent_old: str | None = None
    parent_new: str | None = None
    world_xyz_old: NDArray[np.float64] | None = None
    world_xyz_new: NDArray[np.float64] | None = None
    world_shift_mm: float | None = None
    world_rotation_deg: float | None = None
    mount_changed: bool = False


@dataclass(slots=True)
class ControlJointDiff:
    """Per-joint interface, initial value, and mimic changes in <ros2_control>."""

    name: str
    status: Literal["added", "removed", "modified", "unchanged"]
    added_command_interfaces: list[str] = field(default_factory=list)
    removed_command_interfaces: list[str] = field(default_factory=list)
    added_state_interfaces: list[str] = field(default_factory=list)
    removed_state_interfaces: list[str] = field(default_factory=list)
    initial_values_changed: dict[str, tuple[float | None, float | None]] = field(
        default_factory=dict
    )
    mimic_changed: bool = False
    mimic_old: str | None = None
    mimic_new: str | None = None
    params_changed: dict[str, tuple[str | None, str | None]] = field(default_factory=dict)


@dataclass(slots=True)
class Ros2ControlDiff:
    """Comparison of a <ros2_control> system block between old and new models."""

    name: str
    status: Literal["added", "removed", "modified", "unchanged"]
    control_type_old: str | None = None
    control_type_new: str | None = None
    hardware_plugin_old: str | None = None
    hardware_plugin_new: str | None = None
    hardware_params_changed: dict[str, tuple[str | None, str | None]] = field(default_factory=dict)
    joint_diffs: list[ControlJointDiff] = field(default_factory=list)


@dataclass(slots=True)
class TransmissionDiff:
    """Comparison of a legacy ROS 1 <transmission> block between old and new models."""

    name: str
    status: Literal["added", "removed", "modified", "unchanged"]
    transmission_type_old: str | None = None
    transmission_type_new: str | None = None
    mechanical_reduction_old: float | None = None
    mechanical_reduction_new: float | None = None
    joint_names_old: list[str] = field(default_factory=list)
    joint_names_new: list[str] = field(default_factory=list)
    actuator_names_old: list[str] = field(default_factory=list)
    actuator_names_new: list[str] = field(default_factory=list)
    added_hardware_interfaces: list[str] = field(default_factory=list)
    removed_hardware_interfaces: list[str] = field(default_factory=list)


@dataclass(slots=True)
class ControlDiffResult:
    """Aggregated control-interface diffs across ros2_control and ROS 1 transmissions."""

    ros2_control_diffs: list[Ros2ControlDiff] = field(default_factory=list)
    transmission_diffs: list[TransmissionDiff] = field(default_factory=list)

    @property
    def has_controls(self) -> bool:
        """Return True if any ros2_control or transmission blocks exist on old or new."""
        return bool(self.ros2_control_diffs or self.transmission_diffs)


@dataclass(slots=True)
class DiffReport:
    """Complete semantic, physical, kinematic, and regression diff report."""

    old_name: str
    new_name: str
    old_format: str
    new_format: str
    old_kinematics: KinematicsSummary
    new_kinematics: KinematicsSummary
    mass_old_kg: float
    mass_new_kg: float
    mass_delta_kg: float
    mass_delta_pct: float | None
    com_old_m: NDArray[np.float64]
    com_new_m: NDArray[np.float64]
    com_shift_vec_m: NDArray[np.float64]
    com_shift_mm: float
    reach_old_mm: float
    reach_new_mm: float
    reach_delta_mm: float
    inertia_total_old: NDArray[np.float64]
    inertia_total_new: NDArray[np.float64]
    inertia_total_delta: NDArray[np.float64]
    principal_inertia_old: NDArray[np.float64]
    principal_inertia_new: NDArray[np.float64]
    principal_inertia_delta: NDArray[np.float64]
    dof_old: int
    dof_new: int
    dof_delta: int
    joint_positions: dict[str, float] = field(default_factory=dict)
    gravity_diffs: list[GravityTorqueDiff] = field(default_factory=list)
    collision_diff: SelfCollisionDiff | None = None
    sensor_diffs: list[SensorDiff] = field(default_factory=list)
    srdf_diff: SrdfDiffResult | None = None
    control_diff: ControlDiffResult | None = None
    jacobian_diff: JacobianDiff | None = None
    sweep_diff: WorkspaceSweepDiff | None = None
    added_links: list[Link] = field(default_factory=list)
    removed_links: list[Link] = field(default_factory=list)
    modified_links: list[LinkDiff] = field(default_factory=list)
    unchanged_links_count: int = 0
    added_joints: list[Joint] = field(default_factory=list)
    removed_joints: list[Joint] = field(default_factory=list)
    modified_joints: list[JointDiff] = field(default_factory=list)
    unchanged_joints_count: int = 0
    regressions: list[Regression] = field(default_factory=list)
    old_warnings: list[ParseWarning] = field(default_factory=list)
    new_warnings: list[ParseWarning] = field(default_factory=list)
    old_source_path: str | None = None
    new_source_path: str | None = None
    policy_source: str | None = None

    @property
    def has_errors(self) -> bool:
        """Return True if any Severity.ERROR regression is present."""
        return any(r.severity == Severity.ERROR for r in self.regressions)

    @property
    def error_count(self) -> int:
        """Return count of Severity.ERROR regressions."""
        return sum(1 for r in self.regressions if r.severity == Severity.ERROR)

    @property
    def warning_count(self) -> int:
        """Return count of Severity.WARNING regressions."""
        return sum(1 for r in self.regressions if r.severity == Severity.WARNING)


@dataclass(slots=True)
class AuditReport:
    """Standalone single-robot health, kinematics, collision, sensor, and SRDF audit report."""

    model_name: str
    source_format: str
    kinematics: KinematicsSummary
    collision_result: SelfCollisionResult
    mass_total_kg: float
    com_world_m: NDArray[np.float64]
    reach_mm: float
    inertia_total: NDArray[np.float64]
    principal_inertia: NDArray[np.float64]
    dof_count: int
    link_count: int
    joint_count: int
    links: list[Link] = field(default_factory=list)
    joints: list[Joint] = field(default_factory=list)
    gravity_loads: list[JointGravityLoad] = field(default_factory=list)
    sensors: list[SensorPose] = field(default_factory=list)
    srdf_model: SrdfModel | None = None
    srdf_stale_references: list[Regression] = field(default_factory=list)
    ros2_controls: list[Ros2ControlSystem] = field(default_factory=list)
    transmissions: list[Transmission] = field(default_factory=list)
    jacobian_metrics: JacobianMetrics | None = None
    sweep_summary: WorkspaceSweepSummary | None = None
    joint_positions: dict[str, float] = field(default_factory=dict)
    regressions: list[Regression] = field(default_factory=list)
    warnings: list[ParseWarning] = field(default_factory=list)
    source_path: str | None = None
    policy_source: str | None = None

    @property
    def has_errors(self) -> bool:
        """Return True if any Severity.ERROR regression is present."""
        return any(r.severity == Severity.ERROR for r in self.regressions)

    @property
    def error_count(self) -> int:
        """Return count of Severity.ERROR regressions."""
        return sum(1 for r in self.regressions if r.severity == Severity.ERROR)

    @property
    def warning_count(self) -> int:
        """Return count of Severity.WARNING regressions."""
        return sum(1 for r in self.regressions if r.severity == Severity.WARNING)


def _is_link_ignored(name: str, patterns: list[str]) -> bool:
    return any(fnmatch.fnmatchcase(name, pat) for pat in patterns)


def diff_models(
    old_model: RobotModel,
    new_model: RobotModel,
    *,
    joint_positions: Mapping[str, float] | None = None,
    ignore_links: Iterable[str] = (),
    ignore_collision_pairs: Iterable[tuple[str, str]] = (),
    fail_on_new_self_collision: bool = True,
    srdf_old: SrdfModel | None = None,
    srdf_new: SrdfModel | None = None,
    ee_link: str | None = None,
    sweep_samples: int = 0,
    sweep_seed: int = 42,
) -> DiffReport:
    """Compute a comprehensive physical, kinematic, and structural diff between two RobotModels."""
    pose_map = {str(k): float(v) for k, v in joint_positions.items()} if joint_positions else {}
    ignore_patterns = [str(p) for p in ignore_links]
    ignore_pair_list = [(str(a), str(b)) for a, b in ignore_collision_pairs]

    old_kin = compute_kinematics(old_model, joint_positions=pose_map or None)
    new_kin = compute_kinematics(new_model, joint_positions=pose_map or None)

    mass_old = old_kin.total_mass_kg
    mass_new = new_kin.total_mass_kg
    mass_delta = mass_new - mass_old
    mass_delta_pct = (mass_delta / mass_old * 100.0) if abs(mass_old) > _TOL else None

    com_shift_vec = new_kin.com_world_m - old_kin.com_world_m
    com_shift_mm = float(np.linalg.norm(com_shift_vec) * 1000.0)

    reach_old_mm = old_kin.reach_mm
    reach_new_mm = new_kin.reach_mm
    reach_delta_mm = reach_new_mm - reach_old_mm

    inertia_delta = new_kin.inertia_total_3x3 - old_kin.inertia_total_3x3
    principal_delta = new_kin.principal_inertia - old_kin.principal_inertia

    added_links: list[Link] = []
    removed_links: list[Link] = []
    modified_links: list[LinkDiff] = []
    unchanged_links_count = 0

    for name, link in new_model.links.items():
        if _is_link_ignored(name, ignore_patterns):
            continue
        if name not in old_model.links:
            added_links.append(link)
    for name, link in old_model.links.items():
        if _is_link_ignored(name, ignore_patterns):
            continue
        if name not in new_model.links:
            removed_links.append(link)
        else:
            ldiff = _diff_link(link, new_model.links[name])
            if ldiff is not None:
                modified_links.append(ldiff)
            else:
                unchanged_links_count += 1

    added_joints: list[Joint] = []
    removed_joints: list[Joint] = []
    modified_joints: list[JointDiff] = []
    unchanged_joints_count = 0

    for name, joint in new_model.joints.items():
        if name not in old_model.joints:
            added_joints.append(joint)
    for name, joint in old_model.joints.items():
        if name not in new_model.joints:
            removed_joints.append(joint)
        else:
            jdiff = _diff_joint(joint, new_model.joints[name])
            if jdiff is not None:
                modified_joints.append(jdiff)
            else:
                unchanged_joints_count += 1

    gravity_diffs = _diff_gravity_loads(old_kin, new_kin)
    collision_diff, collision_regs = _diff_self_collisions(
        old_model,
        new_model,
        old_kin=old_kin,
        new_kin=new_kin,
        ignore_links=ignore_patterns,
        ignore_collision_pairs=ignore_pair_list,
        fail_on_new_self_collision=fail_on_new_self_collision,
    )
    sensor_diffs, sensor_regs = _diff_sensors(
        old_kin=old_kin,
        new_kin=new_kin,
        ignore_links=ignore_patterns,
    )

    jacobian_diff, jac_warn_tuples = diff_jacobians(
        old_model,
        new_model,
        ee_link=ee_link,
        joint_positions=pose_map or None,
        old_kinematics=old_kin,
        new_kinematics=new_kin,
    )
    jac_regs = [
        Regression(
            severity=Severity.WARNING,
            code=code,
            message=msg,
            target=target,
            target_kind="link",
        )
        for code, target, msg in jac_warn_tuples
    ]

    sweep_diff: WorkspaceSweepDiff | None = None
    sweep_regs: list[Regression] = []
    if sweep_samples > 0:
        sweep_diff = diff_workspace_sweeps(
            old_model,
            new_model,
            samples=sweep_samples,
            seed=sweep_seed,
            ee_link=ee_link,
            ignore_links=ignore_patterns,
        )
        sweep_regs = _collect_sweep_regressions(sweep_diff.new_summary.joint_peaks)

    srdf_diff: SrdfDiffResult | None = None
    srdf_regs: list[Regression] = []
    if srdf_old is not None or srdf_new is not None:
        srdf_diff = diff_srdf(
            srdf_old,
            srdf_new,
            old_model=old_model,
            new_model=new_model,
        )
        srdf_regs = list(srdf_diff.stale_references)

    control_diff, control_regs = _diff_controls(old_model, new_model)

    regressions = validate_model(new_model, kinematics=new_kin, ignore_links=ignore_patterns)
    regressions.extend(collision_regs)
    regressions.extend(sensor_regs)
    regressions.extend(jac_regs)
    regressions.extend(sweep_regs)
    regressions.extend(srdf_regs)
    regressions.extend(control_regs)
    attach_source_locations(regressions, new_model)

    return DiffReport(
        old_name=old_model.name,
        new_name=new_model.name,
        old_format=str(old_model.source_format),
        new_format=str(new_model.source_format),
        old_kinematics=old_kin,
        new_kinematics=new_kin,
        mass_old_kg=mass_old,
        mass_new_kg=mass_new,
        mass_delta_kg=mass_delta,
        mass_delta_pct=mass_delta_pct,
        com_old_m=old_kin.com_world_m,
        com_new_m=new_kin.com_world_m,
        com_shift_vec_m=com_shift_vec,
        com_shift_mm=com_shift_mm,
        reach_old_mm=reach_old_mm,
        reach_new_mm=reach_new_mm,
        reach_delta_mm=reach_delta_mm,
        inertia_total_old=old_kin.inertia_total_3x3,
        inertia_total_new=new_kin.inertia_total_3x3,
        inertia_total_delta=inertia_delta,
        principal_inertia_old=old_kin.principal_inertia,
        principal_inertia_new=new_kin.principal_inertia,
        principal_inertia_delta=principal_delta,
        dof_old=old_kin.dof_count,
        dof_new=new_kin.dof_count,
        dof_delta=new_kin.dof_count - old_kin.dof_count,
        joint_positions=pose_map,
        gravity_diffs=gravity_diffs,
        collision_diff=collision_diff,
        sensor_diffs=sensor_diffs,
        srdf_diff=srdf_diff,
        control_diff=control_diff,
        jacobian_diff=jacobian_diff,
        sweep_diff=sweep_diff,
        added_links=added_links,
        removed_links=removed_links,
        modified_links=modified_links,
        unchanged_links_count=unchanged_links_count,
        added_joints=added_joints,
        removed_joints=removed_joints,
        modified_joints=modified_joints,
        unchanged_joints_count=unchanged_joints_count,
        regressions=regressions,
        old_warnings=list(old_model.warnings),
        new_warnings=list(new_model.warnings),
        old_source_path=str(old_model.source_path) if old_model.source_path else None,
        new_source_path=str(new_model.source_path) if new_model.source_path else None,
    )


def _collect_sweep_regressions(joint_peaks: Mapping[str, JointSweepPeak]) -> list[Regression]:
    regs: list[Regression] = []
    for peak in joint_peaks.values():
        util = peak.peak_utilization_pct
        if util is None or peak.effort_limit is None or peak.effort_limit <= _TOL:
            continue
        if util > 100.0:
            regs.append(
                Regression(
                    severity=Severity.ERROR,
                    code="sweep_torque_exceeds_effort_limit",
                    message=(
                        f"Swept worst-case static torque on joint '{peak.joint_name}' "
                        f"({peak.peak_abs_torque:.3f} {peak.unit}) exceeds effort limit "
                        f"({peak.effort_limit:.3f} {peak.unit}, {util:.1f}%)"
                    ),
                    target=peak.joint_name,
                    target_kind="joint",
                )
            )
        elif util > 85.0:
            regs.append(
                Regression(
                    severity=Severity.WARNING,
                    code="sweep_high_torque_utilization",
                    message=(
                        f"Swept worst-case static torque on joint '{peak.joint_name}' reaches "
                        f"{util:.1f}% of effort limit "
                        f"({peak.peak_abs_torque:.3f} / {peak.effort_limit:.3f} {peak.unit})"
                    ),
                    target=peak.joint_name,
                    target_kind="joint",
                )
            )
    return regs


def audit_model(
    model: RobotModel,
    *,
    joint_positions: Mapping[str, float] | None = None,
    ignore_links: Iterable[str] = (),
    ignore_collision_pairs: Iterable[tuple[str, str]] = (),
    fail_on_self_collision: bool = True,
    srdf: SrdfModel | None = None,
    ee_link: str | None = None,
    sweep_samples: int = 0,
    sweep_seed: int = 42,
) -> AuditReport:
    """Run standalone physical, kinematic, gravity, collision, sensor, and SRDF audit checks."""
    pose_map = {str(k): float(v) for k, v in joint_positions.items()} if joint_positions else {}
    ignore_patterns = [str(p) for p in ignore_links]
    ignore_pair_list = [(str(a), str(b)) for a, b in ignore_collision_pairs]

    kin = compute_kinematics(model, joint_positions=pose_map or None)
    col_res = check_self_collisions(
        model,
        kinematics=kin,
        ignore_links=ignore_patterns,
        ignore_pairs=ignore_pair_list,
    )

    regressions = validate_model(model, kinematics=kin, ignore_links=ignore_patterns)
    col_sev = Severity.ERROR if fail_on_self_collision else Severity.WARNING
    for pair in col_res.colliding_pairs:
        regressions.append(
            Regression(
                severity=col_sev,
                code="self_collision",
                message=f"Self-collision between links '{pair.link_a}' and '{pair.link_b}'",
                target=f"{pair.link_a}:{pair.link_b}",
                target_kind="model",
            )
        )

    jac_metrics = compute_jacobian(
        model,
        ee_link=ee_link,
        joint_positions=pose_map or None,
        kinematics=kin,
    )

    sweep_summary: WorkspaceSweepSummary | None = None
    if sweep_samples > 0:
        sweep_summary = sweep_workspace(
            model,
            samples=sweep_samples,
            seed=sweep_seed,
            ee_link=ee_link,
            ignore_links=ignore_patterns,
        )
        regressions.extend(_collect_sweep_regressions(sweep_summary.joint_peaks))

    srdf_stale: list[Regression] = []
    if srdf is not None:
        srdf_stale = validate_srdf(srdf, model)
        regressions.extend(srdf_stale)
    attach_source_locations(regressions, model)

    gravity_loads = [
        load
        for load in kin.gravity_loads.values()
        if load.downstream_mass_kg > _TOL or abs(load.torque_nm) > _TOL
    ]

    return AuditReport(
        model_name=model.name,
        source_format=str(model.source_format),
        kinematics=kin,
        collision_result=col_res,
        mass_total_kg=kin.total_mass_kg,
        com_world_m=kin.com_world_m,
        reach_mm=kin.reach_mm,
        inertia_total=kin.inertia_total_3x3,
        principal_inertia=kin.principal_inertia,
        dof_count=kin.dof_count,
        link_count=len(model.links),
        joint_count=len(model.joints),
        links=list(model.links.values()),
        joints=list(model.joints.values()),
        gravity_loads=gravity_loads,
        sensors=list(kin.sensor_poses.values()),
        srdf_model=srdf,
        srdf_stale_references=srdf_stale,
        ros2_controls=list(model.ros2_controls),
        transmissions=list(model.transmissions),
        jacobian_metrics=jac_metrics,
        sweep_summary=sweep_summary,
        joint_positions=pose_map,
        regressions=regressions,
        warnings=list(model.warnings),
        source_path=str(model.source_path) if model.source_path else None,
    )


def _diff_sensors(
    *,
    old_kin: KinematicsSummary,
    new_kin: KinematicsSummary,
    ignore_links: list[str],
) -> tuple[list[SensorDiff], list[Regression]]:
    diffs: list[SensorDiff] = []
    regs: list[Regression] = []

    ordered_names = list(new_kin.sensor_poses)
    for name in old_kin.sensor_poses:
        if name not in new_kin.sensor_poses:
            ordered_names.append(name)

    for key in ordered_names:
        old_s = old_kin.sensor_poses.get(key)
        new_s = new_kin.sensor_poses.get(key)
        if old_s is not None and _is_link_ignored(old_s.parent_link, ignore_links):
            old_s = None
        if new_s is not None and _is_link_ignored(new_s.parent_link, ignore_links):
            new_s = None
        if old_s is None and new_s is None:
            continue

        if old_s is None and new_s is not None:
            diffs.append(
                SensorDiff(
                    name=new_s.name,
                    kind=new_s.kind,
                    status="added",
                    parent_new=new_s.parent_link,
                    world_xyz_new=new_s.world_xyz.copy(),
                )
            )
            continue

        if old_s is not None and new_s is None:
            diffs.append(
                SensorDiff(
                    name=old_s.name,
                    kind=old_s.kind,
                    status="removed",
                    parent_old=old_s.parent_link,
                    world_xyz_old=old_s.world_xyz.copy(),
                )
            )
            continue

        assert old_s is not None and new_s is not None
        mount_shift_mm = float(np.linalg.norm(new_s.mount_xyz - old_s.mount_xyz) * 1000.0)
        mount_rot_deg = _rpy_angle_deg(old_s.mount_rpy, new_s.mount_rpy)
        mount_changed = (
            old_s.parent_link != new_s.parent_link
            or mount_shift_mm > 1e-3
            or mount_rot_deg > 1e-3
        )

        world_shift_mm = float(np.linalg.norm(new_s.world_xyz - old_s.world_xyz) * 1000.0)
        rel_rot = old_s.world_transform[:3, :3].T @ new_s.world_transform[:3, :3]
        world_rot_deg = float(math.degrees(Rotation.from_matrix(rel_rot).magnitude()))

        if world_shift_mm > 1e-2 or world_rot_deg > 1e-2:
            status: Literal["added", "removed", "modified", "unchanged"] = "modified"
            if not mount_changed:
                regs.append(
                    Regression(
                        severity=Severity.WARNING,
                        code="sensor_frame_shifted",
                        message=(
                            f"Sensor '{new_s.name}' ({new_s.kind}) world pose shifted by "
                            f"{world_shift_mm:.2f} mm / {world_rot_deg:.2f} deg "
                            f"without mount change on '{new_s.parent_link}'"
                        ),
                        target=new_s.name,
                        target_kind="sensor",
                    )
                )
        elif mount_changed or old_s.kind != new_s.kind:
            status = "modified"
        else:
            status = "unchanged"

        diffs.append(
            SensorDiff(
                name=new_s.name,
                kind=new_s.kind,
                status=status,
                parent_old=old_s.parent_link,
                parent_new=new_s.parent_link,
                world_xyz_old=old_s.world_xyz.copy(),
                world_xyz_new=new_s.world_xyz.copy(),
                world_shift_mm=world_shift_mm,
                world_rotation_deg=world_rot_deg,
                mount_changed=mount_changed,
            )
        )

    return diffs, regs


def _diff_self_collisions(
    old_model: RobotModel,
    new_model: RobotModel,
    *,
    old_kin: KinematicsSummary,
    new_kin: KinematicsSummary,
    ignore_links: list[str],
    ignore_collision_pairs: list[tuple[str, str]],
    fail_on_new_self_collision: bool,
) -> tuple[SelfCollisionDiff, list[Regression]]:
    old_res = check_self_collisions(
        old_model,
        kinematics=old_kin,
        ignore_links=ignore_links,
        ignore_pairs=ignore_collision_pairs,
    )
    new_res = check_self_collisions(
        new_model,
        kinematics=new_kin,
        ignore_links=ignore_links,
        ignore_pairs=ignore_collision_pairs,
    )

    old_map = {p.pair_key: p for p in old_res.colliding_pairs}
    new_map = {p.pair_key: p for p in new_res.colliding_pairs}

    new_pairs = [new_map[k] for k in sorted(new_map) if k not in old_map]
    resolved_pairs = [old_map[k] for k in sorted(old_map) if k not in new_map]
    existing_pairs = [new_map[k] for k in sorted(new_map) if k in old_map]

    regs: list[Regression] = []
    new_sev = Severity.ERROR if fail_on_new_self_collision else Severity.WARNING
    for pair in new_pairs:
        regs.append(
            Regression(
                severity=new_sev,
                code="new_self_collision",
                message=(
                    f"New self-collision between links '{pair.link_a}' and '{pair.link_b}'"
                ),
                target=f"{pair.link_a}:{pair.link_b}",
                target_kind="model",
            )
        )
    for pair in existing_pairs:
        regs.append(
            Regression(
                severity=Severity.WARNING,
                code="existing_self_collision",
                message=(
                    f"Pre-existing self-collision between links '{pair.link_a}' and '{pair.link_b}'"
                ),
                target=f"{pair.link_a}:{pair.link_b}",
                target_kind="model",
            )
        )

    diff = SelfCollisionDiff(
        new_pairs=new_pairs,
        resolved_pairs=resolved_pairs,
        existing_pairs=existing_pairs,
        old_min_clearance_m=old_res.min_clearance_m,
        new_min_clearance_m=new_res.min_clearance_m,
    )
    return diff, regs


def _diff_gravity_loads(
    old_kin: KinematicsSummary,
    new_kin: KinematicsSummary,
) -> list[GravityTorqueDiff]:
    ordered_names = list(new_kin.gravity_loads)
    for jname in old_kin.gravity_loads:
        if jname not in new_kin.gravity_loads:
            ordered_names.append(jname)

    diffs: list[GravityTorqueDiff] = []
    for jname in ordered_names:
        old_l = old_kin.gravity_loads.get(jname)
        new_l = new_kin.gravity_loads.get(jname)
        m_old = old_l.downstream_mass_kg if old_l is not None else 0.0
        m_new = new_l.downstream_mass_kg if new_l is not None else 0.0
        if m_old <= _TOL and m_new <= _TOL:
            continue

        ref_l = new_l or old_l
        assert ref_l is not None
        t_old = old_l.torque_nm if old_l is not None else None
        t_new = new_l.torque_nm if new_l is not None else None
        t_delta = (t_new - t_old) if (t_old is not None and t_new is not None) else None

        diffs.append(
            GravityTorqueDiff(
                joint_name=jname,
                joint_type=str(ref_l.joint_type),
                unit=ref_l.unit,
                torque_old=t_old,
                torque_new=t_new,
                torque_delta=t_delta,
                effort_old=old_l.effort_limit if old_l is not None else None,
                effort_new=new_l.effort_limit if new_l is not None else None,
                utilization_old_pct=old_l.utilization_pct if old_l is not None else None,
                utilization_new_pct=new_l.utilization_pct if new_l is not None else None,
                downstream_mass_old_kg=m_old,
                downstream_mass_new_kg=m_new,
            )
        )
    return diffs


def validate_model(
    model: RobotModel,
    *,
    kinematics: KinematicsSummary | None = None,
    ignore_links: Iterable[str] = (),
) -> list[Regression]:
    """Run physical and structural regression checks on a single RobotModel."""
    kin = kinematics if kinematics is not None else compute_kinematics(model)
    ignore_patterns = [str(p) for p in ignore_links]
    regressions: list[Regression] = []

    if not model.links:
        regressions.append(
            Regression(
                severity=Severity.ERROR,
                code="empty_model",
                message="Robot model contains no links",
                target=model.name,
                target_kind="model",
            )
        )
        return regressions

    for link_name in kin.unreachable_links:
        if _is_link_ignored(link_name, ignore_patterns):
            continue
        regressions.append(
            Regression(
                severity=Severity.ERROR,
                code="orphan_link",
                message=(
                    f"Link '{link_name}' is disconnected/orphan "
                    f"(unreachable from root '{model.root_link}')"
                ),
                target=link_name,
                target_kind="link",
            )
        )

    for joint_name in kin.cycle_joints:
        regressions.append(
            Regression(
                severity=Severity.ERROR,
                code="kinematic_cycle",
                message=f"Joint '{joint_name}' forms a kinematic cycle or duplicate child link",
                target=joint_name,
                target_kind="joint",
            )
        )

    moving_links = {
        joint.child for joint in model.joints.values() if joint.joint_type != JointType.FIXED
    }

    seen_missing_meshes: set[tuple[str, str]] = set()
    for link_name, link in model.links.items():
        if _is_link_ignored(link_name, ignore_patterns):
            continue
        if link.mass < -_TOL:
            regressions.append(
                Regression(
                    severity=Severity.ERROR,
                    code="negative_mass",
                    message=f"Link '{link_name}' has negative mass ({link.mass:.6g} kg)",
                    target=link_name,
                    target_kind="link",
                )
            )
        elif link_name in moving_links and link.mass <= _TOL:
            regressions.append(
                Regression(
                    severity=Severity.ERROR,
                    code="zero_mass_moving_link",
                    message=(
                        f"Moving link '{link_name}' has zero or non-positive mass "
                        f"({link.mass:.6g} kg)"
                    ),
                    target=link_name,
                    target_kind="link",
                )
            )

        is_virtual_zero_frame = (
            link_name not in moving_links
            and abs(link.mass) <= _TOL
            and bool(np.allclose(link.inertia_local_3x3, 0.0, atol=_TOL))
        )
        if not is_virtual_zero_frame and (link.mass > _TOL or link.has_inertial):
            _validate_link_inertia(link, regressions)

        for geom in (*link.visuals, *link.collisions):
            if geom.kind == GeometryKind.MESH and geom.mesh_exists is False:
                uri = geom.mesh_raw_uri or geom.mesh_path or "<unknown>"
                key = (link_name, uri)
                if key not in seen_missing_meshes:
                    seen_missing_meshes.add(key)
                    regressions.append(
                        Regression(
                            severity=Severity.WARNING,
                            code="missing_mesh",
                            message=f"Missing mesh file '{uri}' referenced by link '{link_name}'",
                            target=link_name,
                            target_kind="link",
                        )
                    )

    for joint_name, joint in model.joints.items():
        if (
            joint.lower is not None
            and joint.upper is not None
            and joint.lower > joint.upper + _TOL
        ):
            regressions.append(
                Regression(
                    severity=Severity.ERROR,
                    code="inverted_joint_limits",
                    message=(
                        f"Joint '{joint_name}' has inverted limits "
                        f"(lower={joint.lower:.6g} > upper={joint.upper:.6g})"
                    ),
                    target=joint_name,
                    target_kind="joint",
                )
            )

        if (
            joint.joint_type in (JointType.REVOLUTE, JointType.CONTINUOUS, JointType.PRISMATIC)
            and float(np.linalg.norm(joint.axis)) < _TOL
        ):
            regressions.append(
                Regression(
                    severity=Severity.ERROR,
                    code="zero_joint_axis",
                    message=f"Moving joint '{joint_name}' has a zero-length axis vector",
                    target=joint_name,
                    target_kind="joint",
                )
            )

        if (
            joint.joint_type in (JointType.REVOLUTE, JointType.PRISMATIC)
            and (joint.lower is None or joint.upper is None)
        ):
            regressions.append(
                Regression(
                    severity=Severity.WARNING,
                    code="missing_joint_limits",
                    message=(
                        f"Joint '{joint_name}' ({joint.joint_type}) "
                        f"is missing lower/upper limits"
                    ),
                    target=joint_name,
                    target_kind="joint",
                )
            )

    for load in kin.gravity_loads.values():
        if (
            load.effort_limit is not None
            and load.effort_limit > _TOL
            and load.utilization_pct is not None
        ):
            if load.utilization_pct > 100.0:
                regressions.append(
                    Regression(
                        severity=Severity.ERROR,
                        code="gravity_torque_exceeds_effort_limit",
                        message=(
                            f"Joint '{load.joint_name}' static gravity load "
                            f"({abs(load.torque_nm):.3f} {load.unit}) exceeds effort limit "
                            f"({load.effort_limit:.3f} {load.unit}, {load.utilization_pct:.1f}%)"
                        ),
                        target=load.joint_name,
                        target_kind="joint",
                    )
                )
            elif load.utilization_pct > 85.0:
                regressions.append(
                    Regression(
                        severity=Severity.WARNING,
                        code="high_gravity_torque_utilization",
                        message=(
                            f"Joint '{load.joint_name}' static gravity load is at "
                            f"{load.utilization_pct:.1f}% of effort limit "
                            f"({abs(load.torque_nm):.3f} / {load.effort_limit:.3f} {load.unit})"
                        ),
                        target=load.joint_name,
                        target_kind="joint",
                    )
                )

    _validate_controls(model, regressions)
    attach_source_locations(regressions, model)
    return regressions


def attach_source_locations(
    regressions: Iterable[Regression],
    model: RobotModel,
    *,
    default_uri: str | None = None,
) -> None:
    """Populate source_line and source_uri on regressions using parsed element line metadata."""
    fallback_uri = (
        default_uri
        if default_uri is not None
        else (str(model.source_path) if model.source_path is not None else None)
    )
    sensor_by_name = {s.name: s for s in model.sensors}
    root_line: int | None = None
    if model.root_link and model.root_link in model.links:
        root_line = model.links[model.root_link].source_line
    if root_line is None:
        for lnk in model.links.values():
            if lnk.source_line is not None:
                root_line = lnk.source_line
                break

    for reg in regressions:
        if reg.source_uri is None and fallback_uri is not None:
            reg.source_uri = fallback_uri
        if reg.source_line is not None:
            continue

        line: int | None = None
        target = reg.target or ""
        kind = reg.target_kind

        if kind == "link" and target in model.links:
            link = model.links[target]
            if reg.code == "missing_mesh":
                for geom in (*link.visuals, *link.collisions):
                    if geom.kind == GeometryKind.MESH and geom.mesh_exists is False:
                        uri = geom.mesh_raw_uri or geom.mesh_path or ""
                        if not uri or uri in reg.message:
                            line = geom.source_line
                            break
            if line is None:
                line = link.source_line
        elif kind == "joint" and target in model.joints:
            line = model.joints[target].source_line
        elif kind == "sensor" and target in sensor_by_name:
            sm = sensor_by_name[target]
            line = sm.source_line
            if line is None and sm.parent_link in model.links:
                line = model.links[sm.parent_link].source_line
        elif kind == "control":
            line = _lookup_control_source_line(model, target)
        elif kind == "model":
            if ":" in target and reg.code in (
                "new_self_collision",
                "existing_self_collision",
                "self_collision",
            ):
                part_a, part_b = target.split(":", 1)
                lnk_b = model.links.get(part_b)
                lnk_a = model.links.get(part_a)
                line = (lnk_b.source_line if lnk_b and lnk_b.source_line else None) or (
                    lnk_a.source_line if lnk_a else None
                )
            if line is None:
                line = root_line

        if line is not None:
            reg.source_line = line


def _validate_link_inertia(link: Link, regressions: list[Regression]) -> None:
    mat = link.inertia_local_3x3
    if not np.allclose(mat, mat.T, atol=1e-9):
        regressions.append(
            Regression(
                severity=Severity.ERROR,
                code="asymmetric_inertia",
                message=f"Link '{link.name}' has an asymmetric inertia tensor",
                target=link.name,
                target_kind="link",
            )
        )

    sym = 0.5 * (mat + mat.T)
    eigvals = np.linalg.eigvalsh(sym)
    min_eig = float(eigvals[0])
    if min_eig <= 1e-12:
        regressions.append(
            Regression(
                severity=Severity.ERROR,
                code="non_positive_definite_inertia",
                message=(
                    f"Link '{link.name}' has a non-positive-definite inertia matrix "
                    f"(min eigenvalue = {min_eig:.6g})"
                ),
                target=link.name,
                target_kind="link",
            )
        )

    tri_tol = 1e-9 * max(abs(float(eigvals[2])), 1.0)
    if float(eigvals[0] + eigvals[1]) < float(eigvals[2]) - tri_tol:
        regressions.append(
            Regression(
                severity=Severity.ERROR,
                code="triangle_inequality_violation",
                message=(
                    f"Link '{link.name}' inertia violates triangle inequality: "
                    f"I1 + I2 ({eigvals[0] + eigvals[1]:.6g}) < I3 ({eigvals[2]:.6g})"
                ),
                target=link.name,
                target_kind="link",
            )
        )


def _diff_link(old: Link, new: Link) -> LinkDiff | None:
    mass_changed = not math.isclose(old.mass, new.mass, rel_tol=1e-9, abs_tol=1e-9)
    com_shift_mm = float(np.linalg.norm(new.com_local - old.com_local) * 1000.0)
    com_changed = com_shift_mm > 1e-6

    inertia_changed = not np.allclose(
        old.inertia_local_3x3,
        new.inertia_local_3x3,
        rtol=1e-7,
        atol=1e-9,
    )
    principal_old = np.linalg.eigvalsh(0.5 * (old.inertia_local_3x3 + old.inertia_local_3x3.T))
    principal_new = np.linalg.eigvalsh(0.5 * (new.inertia_local_3x3 + new.inertia_local_3x3.T))

    visual_changes = _diff_geometries(old.visuals, new.visuals, kind_label="visual")
    collision_changes = _diff_geometries(old.collisions, new.collisions, kind_label="collision")

    if not (mass_changed or com_changed or inertia_changed or visual_changes or collision_changes):
        return None

    mass_delta = new.mass - old.mass
    mass_pct = (mass_delta / old.mass * 100.0) if abs(old.mass) > _TOL else None

    return LinkDiff(
        name=old.name,
        mass_old=old.mass,
        mass_new=new.mass,
        mass_delta=mass_delta,
        mass_delta_pct=mass_pct,
        com_old=old.com_local,
        com_new=new.com_local,
        com_shift_mm=com_shift_mm,
        inertia_old=old.inertia_local_3x3,
        inertia_new=new.inertia_local_3x3,
        principal_inertia_old=principal_old,
        principal_inertia_new=principal_new,
        inertia_changed=inertia_changed,
        visual_changes=visual_changes,
        collision_changes=collision_changes,
    )


def _diff_geometries(
    old_geoms: list[Geometry],
    new_geoms: list[Geometry],
    *,
    kind_label: str,
) -> list[str]:
    changes: list[str] = []
    if len(old_geoms) != len(new_geoms):
        changes.append(f"{kind_label} count changed: {len(old_geoms)} -> {len(new_geoms)}")

    for idx in range(min(len(old_geoms), len(new_geoms))):
        og = old_geoms[idx]
        ng = new_geoms[idx]
        prefix = f"{kind_label}[{idx}]"
        if og.kind != ng.kind:
            changes.append(f"{prefix} kind changed: {og.kind} -> {ng.kind}")
            continue
        if og.kind == GeometryKind.BOX and not _tuple_close(og.size, ng.size):
            changes.append(f"{prefix} box size: {_fmt_tuple(og.size)} -> {_fmt_tuple(ng.size)}")
        if og.kind in (GeometryKind.SPHERE, GeometryKind.CYLINDER, GeometryKind.CAPSULE) and (
            not _opt_float_close(og.radius, ng.radius)
        ):
            changes.append(f"{prefix} radius: {og.radius} -> {ng.radius}")
        if og.kind in (GeometryKind.CYLINDER, GeometryKind.CAPSULE) and (
            not _opt_float_close(og.length, ng.length)
        ):
            changes.append(f"{prefix} length: {og.length} -> {ng.length}")
        if og.kind == GeometryKind.MESH:
            old_mesh = og.mesh_raw_uri or og.mesh_path
            new_mesh = ng.mesh_raw_uri or ng.mesh_path
            if old_mesh != new_mesh:
                changes.append(f"{prefix} mesh: '{old_mesh}' -> '{new_mesh}'")
            if not _tuple_close(og.scale, ng.scale):
                changes.append(
                    f"{prefix} scale: {_fmt_tuple(og.scale)} -> {_fmt_tuple(ng.scale)}"
                )

        xyz_shift_mm = float(np.linalg.norm(ng.origin_xyz - og.origin_xyz) * 1000.0)
        if xyz_shift_mm > 1e-6:
            changes.append(f"{prefix} origin shifted by {xyz_shift_mm:.2f} mm")
        rot_deg = _rpy_angle_deg(og.origin_rpy, ng.origin_rpy)
        if rot_deg > 1e-4:
            changes.append(f"{prefix} orientation rotated by {rot_deg:.2f} deg")

    return changes


def _diff_joint(old: Joint, new: Joint) -> JointDiff | None:
    changed_fields: list[str] = []

    jtype_changed = (
        (str(old.joint_type), str(new.joint_type)) if old.joint_type != new.joint_type else None
    )
    if jtype_changed is not None:
        changed_fields.append("joint_type")

    parent_changed = (old.parent, new.parent) if old.parent != new.parent else None
    if parent_changed is not None:
        changed_fields.append("parent")

    child_changed = (old.child, new.child) if old.child != new.child else None
    if child_changed is not None:
        changed_fields.append("child")

    origin_shift_mm = float(np.linalg.norm(new.origin_xyz - old.origin_xyz) * 1000.0)
    if origin_shift_mm > 1e-6:
        changed_fields.append("origin_xyz")

    origin_rot_deg = _rpy_angle_deg(old.origin_rpy, new.origin_rpy)
    if origin_rot_deg > 1e-4:
        changed_fields.append("origin_rpy")

    if float(np.linalg.norm(new.child_origin_xyz - old.child_origin_xyz) * 1000.0) > 1e-6:
        changed_fields.append("child_origin_xyz")
    if _rpy_angle_deg(old.child_origin_rpy, new.child_origin_rpy) > 1e-4:
        changed_fields.append("child_origin_rpy")

    axis_angle_deg: float | None = None
    if old.is_moving or new.is_moving:
        angle = _vector_angle_deg(old.axis, new.axis)
        if angle is None or angle > 1e-4:
            axis_angle_deg = angle
            changed_fields.append("axis")

    if not _opt_float_close(old.lower, new.lower):
        changed_fields.append("lower")
    if not _opt_float_close(old.upper, new.upper):
        changed_fields.append("upper")
    if not _opt_float_close(old.effort, new.effort):
        changed_fields.append("effort")
    if not _opt_float_close(old.velocity, new.velocity):
        changed_fields.append("velocity")
    if not _opt_float_close(old.damping, new.damping):
        changed_fields.append("damping")
    if not _opt_float_close(old.friction, new.friction):
        changed_fields.append("friction")
    if (
        old.mimic_joint != new.mimic_joint
        or not math.isclose(old.mimic_multiplier, new.mimic_multiplier, abs_tol=_TOL)
        or not math.isclose(old.mimic_offset, new.mimic_offset, abs_tol=_TOL)
    ):
        changed_fields.append("mimic")

    if not changed_fields:
        return None

    return JointDiff(
        name=old.name,
        joint_type_old=str(old.joint_type),
        joint_type_new=str(new.joint_type),
        joint_type_changed=jtype_changed,
        parent_changed=parent_changed,
        child_changed=child_changed,
        origin_xyz_old=old.origin_xyz,
        origin_xyz_new=new.origin_xyz,
        origin_shift_mm=origin_shift_mm,
        origin_rotation_deg=origin_rot_deg,
        axis_old=old.axis,
        axis_new=new.axis,
        axis_angle_deg=axis_angle_deg,
        lower_old=old.lower,
        lower_new=new.lower,
        upper_old=old.upper,
        upper_new=new.upper,
        effort_old=old.effort,
        effort_new=new.effort,
        velocity_old=old.velocity,
        velocity_new=new.velocity,
        damping_old=old.damping,
        damping_new=new.damping,
        friction_old=old.friction,
        friction_new=new.friction,
        changed_fields=changed_fields,
    )


def _rpy_angle_deg(rpy1: NDArray[np.float64], rpy2: NDArray[np.float64]) -> float:
    r1 = Rotation.from_euler("xyz", rpy1, degrees=False)
    r2 = Rotation.from_euler("xyz", rpy2, degrees=False)
    rel = r1.inv() * r2
    return float(math.degrees(rel.magnitude()))


def _vector_angle_deg(v1: NDArray[np.float64], v2: NDArray[np.float64]) -> float | None:
    n1 = float(np.linalg.norm(v1))
    n2 = float(np.linalg.norm(v2))
    if n1 < _TOL or n2 < _TOL:
        return None if not np.allclose(v1, v2, atol=_TOL) else 0.0
    cos_a = float(np.clip(np.dot(v1 / n1, v2 / n2), -1.0, 1.0))
    return float(math.degrees(math.acos(cos_a)))


def _opt_float_close(a: float | None, b: float | None) -> bool:
    if a is None and b is None:
        return True
    if a is None or b is None:
        return False
    return math.isclose(a, b, rel_tol=1e-7, abs_tol=1e-9)


def _tuple_close(
    a: tuple[float, float, float] | None,
    b: tuple[float, float, float] | None,
) -> bool:
    if a is None and b is None:
        return True
    if a is None or b is None:
        return False
    return all(math.isclose(x, y, rel_tol=1e-7, abs_tol=1e-9) for x, y in zip(a, b, strict=True))


def _fmt_tuple(vals: tuple[float, float, float] | None) -> str:
    if vals is None:
        return "None"
    return f"({vals[0]:.4g}, {vals[1]:.4g}, {vals[2]:.4g})"


def _lookup_control_source_line(model: RobotModel, target: str) -> int | None:
    for rc in model.ros2_controls:
        if rc.name == target and rc.source_line is not None:
            return rc.source_line
        if target in rc.joints:
            return rc.joints[target].source_line or rc.source_line
    for tr in model.transmissions:
        if tr.name == target and tr.source_line is not None:
            return tr.source_line
        for tj in tr.joints:
            if tj.name == target:
                return tj.source_line or tr.source_line
    if target in model.joints:
        return model.joints[target].source_line
    return None


def _validate_controls(model: RobotModel, regressions: list[Regression]) -> None:
    for rc in model.ros2_controls:
        for jname, jc in rc.joints.items():
            if jname not in model.joints:
                regressions.append(
                    Regression(
                        severity=Severity.ERROR,
                        code="control_joint_not_found",
                        message=(
                            f"<ros2_control name='{rc.name}'> references joint '{jname}' "
                            "which is missing from the robot model"
                        ),
                        target=jname,
                        target_kind="control",
                        source_line=jc.source_line or rc.source_line,
                    )
                )
    for tr in model.transmissions:
        for tj in tr.joints:
            if tj.name not in model.joints:
                regressions.append(
                    Regression(
                        severity=Severity.ERROR,
                        code="control_joint_not_found",
                        message=(
                            f"<transmission name='{tr.name}'> references joint '{tj.name}' "
                            "which is missing from the robot model"
                        ),
                        target=tj.name,
                        target_kind="control",
                        source_line=tj.source_line or tr.source_line,
                    )
                )


def _diff_str_dicts(
    old_d: Mapping[str, str],
    new_d: Mapping[str, str],
) -> dict[str, tuple[str | None, str | None]]:
    out: dict[str, tuple[str | None, str | None]] = {}
    for key in sorted(set(old_d) | set(new_d)):
        ov = old_d.get(key)
        nv = new_d.get(key)
        if ov != nv:
            out[key] = (ov, nv)
    return out


def _is_actuated_in_model(model: RobotModel, joint_name: str) -> bool:
    joint = model.joints.get(joint_name)
    return joint is not None and joint.is_moving


def _emit_removed_interfaces(
    regs: list[Regression],
    *,
    owner_label: str,
    joint_name: str,
    removed: list[str],
    iface_kind: str,
    source_line: int | None,
) -> None:
    if not removed:
        return
    regs.append(
        Regression(
            severity=Severity.WARNING,
            code="control_interface_removed",
            message=(
                f"{owner_label} removed {iface_kind} interface(s) "
                f"{', '.join(removed)} from actuated joint '{joint_name}'"
            ),
            target=joint_name,
            target_kind="control",
            source_line=source_line,
        )
    )


def _diff_ros2_control_joint(
    old_jc: ControlJointConfig | None,
    new_jc: ControlJointConfig | None,
) -> ControlJointDiff:
    if old_jc is None:
        assert new_jc is not None
        return ControlJointDiff(
            name=new_jc.name,
            status="added",
            added_command_interfaces=list(new_jc.command_interfaces),
            added_state_interfaces=list(new_jc.state_interfaces),
        )
    if new_jc is None:
        return ControlJointDiff(
            name=old_jc.name,
            status="removed",
            removed_command_interfaces=list(old_jc.command_interfaces),
            removed_state_interfaces=list(old_jc.state_interfaces),
        )

    added_cmd = [i for i in new_jc.command_interfaces if i not in old_jc.command_interfaces]
    removed_cmd = [i for i in old_jc.command_interfaces if i not in new_jc.command_interfaces]
    added_state = [i for i in new_jc.state_interfaces if i not in old_jc.state_interfaces]
    removed_state = [i for i in old_jc.state_interfaces if i not in new_jc.state_interfaces]

    init_changed: dict[str, tuple[float | None, float | None]] = {}
    for key in sorted(set(old_jc.initial_values) | set(new_jc.initial_values)):
        ov = old_jc.initial_values.get(key)
        nv = new_jc.initial_values.get(key)
        if not _opt_float_close(ov, nv):
            init_changed[key] = (ov, nv)

    mimic_changed = (
        old_jc.mimic_joint != new_jc.mimic_joint
        or not math.isclose(old_jc.mimic_multiplier, new_jc.mimic_multiplier, abs_tol=_TOL)
        or not math.isclose(old_jc.mimic_offset, new_jc.mimic_offset, abs_tol=_TOL)
    )
    old_flat_params = dict(old_jc.params)
    for k, sub in old_jc.interface_params.items():
        for sk, sv in sub.items():
            old_flat_params[f"{k}.{sk}"] = sv
    new_flat_params = dict(new_jc.params)
    for k, sub in new_jc.interface_params.items():
        for sk, sv in sub.items():
            new_flat_params[f"{k}.{sk}"] = sv
    params_changed = _diff_str_dicts(old_flat_params, new_flat_params)

    has_changes = bool(
        added_cmd
        or removed_cmd
        or added_state
        or removed_state
        or init_changed
        or mimic_changed
        or params_changed
    )
    return ControlJointDiff(
        name=new_jc.name,
        status="modified" if has_changes else "unchanged",
        added_command_interfaces=added_cmd,
        removed_command_interfaces=removed_cmd,
        added_state_interfaces=added_state,
        removed_state_interfaces=removed_state,
        initial_values_changed=init_changed,
        mimic_changed=mimic_changed,
        mimic_old=old_jc.mimic_joint,
        mimic_new=new_jc.mimic_joint,
        params_changed=params_changed,
    )


def _index_by_unique_name(items: Iterable[Any]) -> dict[str, Any]:
    out: dict[str, Any] = {}
    for item in items:
        key = item.name
        if key in out:
            suffix = 2
            while f"{key}#{suffix}" in out:
                suffix += 1
            key = f"{key}#{suffix}"
        out[key] = item
    return out


def _collect_ros2_joint_interfaces(
    systems: list[Ros2ControlSystem],
) -> dict[str, tuple[set[str], set[str], int | None]]:
    agg: dict[str, tuple[set[str], set[str], int | None]] = {}
    for rc in systems:
        for jname, jc in rc.joints.items():
            cmds, states, line = agg.get(jname, (set(), set(), jc.source_line or rc.source_line))
            cmds.update(jc.command_interfaces)
            states.update(jc.state_interfaces)
            agg[jname] = (cmds, states, line)
    return agg


def _diff_ros2_controls(
    old_model: RobotModel,
    new_model: RobotModel,
    regs: list[Regression],
) -> list[Ros2ControlDiff]:
    old_map: dict[str, Ros2ControlSystem] = _index_by_unique_name(old_model.ros2_controls)
    new_map: dict[str, Ros2ControlSystem] = _index_by_unique_name(new_model.ros2_controls)
    ordered = list(new_map) + [k for k in old_map if k not in new_map]

    diffs: list[Ros2ControlDiff] = []
    checked_joints: set[str] = set()

    for key in ordered:
        old_rc = old_map.get(key)
        new_rc = new_map.get(key)
        if old_rc is None:
            assert new_rc is not None
            diffs.append(
                Ros2ControlDiff(
                    name=new_rc.name,
                    status="added",
                    control_type_new=new_rc.control_type,
                    hardware_plugin_new=new_rc.hardware_plugin,
                    joint_diffs=[
                        _diff_ros2_control_joint(None, jc) for jc in new_rc.joints.values()
                    ],
                )
            )
            continue
        if new_rc is None:
            diffs.append(
                Ros2ControlDiff(
                    name=old_rc.name,
                    status="removed",
                    control_type_old=old_rc.control_type,
                    hardware_plugin_old=old_rc.hardware_plugin,
                    joint_diffs=[
                        _diff_ros2_control_joint(jc, None) for jc in old_rc.joints.values()
                    ],
                )
            )
            continue

        if old_rc.hardware_plugin != new_rc.hardware_plugin:
            regs.append(
                Regression(
                    severity=Severity.WARNING,
                    code="hardware_plugin_changed",
                    message=(
                        f"<ros2_control name='{new_rc.name}'> hardware plugin changed: "
                        f"'{old_rc.hardware_plugin or 'none'}' -> "
                        f"'{new_rc.hardware_plugin or 'none'}'"
                    ),
                    target=new_rc.name,
                    target_kind="control",
                    source_line=new_rc.source_line,
                )
            )

        hw_params_changed = _diff_str_dicts(old_rc.hardware_params, new_rc.hardware_params)
        j_keys = list(new_rc.joints) + [j for j in old_rc.joints if j not in new_rc.joints]
        joint_diffs: list[ControlJointDiff] = []
        for jname in j_keys:
            checked_joints.add(jname)
            old_jc = old_rc.joints.get(jname)
            new_jc = new_rc.joints.get(jname)
            jdiff = _diff_ros2_control_joint(old_jc, new_jc)
            joint_diffs.append(jdiff)

            if _is_actuated_in_model(new_model, jname):
                line = (
                    new_jc.source_line if new_jc is not None else None
                ) or new_rc.source_line
                _emit_removed_interfaces(
                    regs,
                    owner_label=f"<ros2_control name='{new_rc.name}'>",
                    joint_name=jname,
                    removed=jdiff.removed_command_interfaces,
                    iface_kind="command",
                    source_line=line,
                )
                _emit_removed_interfaces(
                    regs,
                    owner_label=f"<ros2_control name='{new_rc.name}'>",
                    joint_name=jname,
                    removed=jdiff.removed_state_interfaces,
                    iface_kind="state",
                    source_line=line,
                )

        changed = (
            old_rc.control_type != new_rc.control_type
            or old_rc.hardware_plugin != new_rc.hardware_plugin
            or bool(hw_params_changed)
            or any(jd.status != "unchanged" for jd in joint_diffs)
        )
        diffs.append(
            Ros2ControlDiff(
                name=new_rc.name,
                status="modified" if changed else "unchanged",
                control_type_old=old_rc.control_type,
                control_type_new=new_rc.control_type,
                hardware_plugin_old=old_rc.hardware_plugin,
                hardware_plugin_new=new_rc.hardware_plugin,
                hardware_params_changed=hw_params_changed,
                joint_diffs=joint_diffs,
            )
        )

    # Catch interface removals across renamed or deleted <ros2_control> blocks.
    if new_model.ros2_controls or not new_model.transmissions:
        old_agg = _collect_ros2_joint_interfaces(old_model.ros2_controls)
        new_agg = _collect_ros2_joint_interfaces(new_model.ros2_controls)
        for jname, (old_cmds, old_states, _) in old_agg.items():
            if jname in checked_joints or not _is_actuated_in_model(new_model, jname):
                continue
            new_cmds, new_states, new_line = new_agg.get(jname, (set(), set(), None))
            _emit_removed_interfaces(
                regs,
                owner_label="<ros2_control>",
                joint_name=jname,
                removed=sorted(old_cmds - new_cmds),
                iface_kind="command",
                source_line=new_line,
            )
            _emit_removed_interfaces(
                regs,
                owner_label="<ros2_control>",
                joint_name=jname,
                removed=sorted(old_states - new_states),
                iface_kind="state",
                source_line=new_line,
            )

    return diffs


def _diff_transmissions(
    old_model: RobotModel,
    new_model: RobotModel,
    regs: list[Regression],
) -> list[TransmissionDiff]:
    old_map: dict[str, Transmission] = _index_by_unique_name(old_model.transmissions)
    new_map: dict[str, Transmission] = _index_by_unique_name(new_model.transmissions)
    ordered = list(new_map) + [k for k in old_map if k not in new_map]

    diffs: list[TransmissionDiff] = []
    for key in ordered:
        old_tr = old_map.get(key)
        new_tr = new_map.get(key)
        if old_tr is None:
            assert new_tr is not None
            diffs.append(
                TransmissionDiff(
                    name=new_tr.name,
                    status="added",
                    transmission_type_new=new_tr.transmission_type,
                    mechanical_reduction_new=new_tr.mechanical_reduction,
                    joint_names_new=new_tr.joint_names,
                    actuator_names_new=new_tr.actuator_names,
                    added_hardware_interfaces=new_tr.hardware_interfaces,
                )
            )
            continue
        if new_tr is None:
            diffs.append(
                TransmissionDiff(
                    name=old_tr.name,
                    status="removed",
                    transmission_type_old=old_tr.transmission_type,
                    mechanical_reduction_old=old_tr.mechanical_reduction,
                    joint_names_old=old_tr.joint_names,
                    actuator_names_old=old_tr.actuator_names,
                    removed_hardware_interfaces=old_tr.hardware_interfaces,
                )
            )
            if not new_model.ros2_controls:
                for tj in old_tr.joints:
                    if _is_actuated_in_model(new_model, tj.name):
                        rem = tj.hardware_interfaces or old_tr.hardware_interfaces
                        _emit_removed_interfaces(
                            regs,
                            owner_label=f"<transmission name='{old_tr.name}'>",
                            joint_name=tj.name,
                            removed=rem,
                            iface_kind="hardware",
                            source_line=None,
                        )
            continue

        old_ifaces = old_tr.hardware_interfaces
        new_ifaces = new_tr.hardware_interfaces
        added_ifaces = [i for i in new_ifaces if i not in old_ifaces]
        removed_ifaces = [i for i in old_ifaces if i not in new_ifaces]

        old_red = old_tr.mechanical_reduction
        new_red = new_tr.mechanical_reduction
        reduction_changed = not _opt_float_close(old_red, new_red)
        if not reduction_changed and len(old_tr.actuators) == len(new_tr.actuators):
            for oa, na in zip(old_tr.actuators, new_tr.actuators, strict=True):
                if not _opt_float_close(oa.mechanical_reduction, na.mechanical_reduction):
                    reduction_changed = True
                    old_red = oa.mechanical_reduction
                    new_red = na.mechanical_reduction
                    break

        if reduction_changed:
            regs.append(
                Regression(
                    severity=Severity.WARNING,
                    code="hardware_plugin_changed",
                    message=(
                        f"<transmission name='{new_tr.name}'> mechanicalReduction changed: "
                        f"{old_red} -> {new_red}"
                    ),
                    target=new_tr.name,
                    target_kind="control",
                    source_line=new_tr.source_line,
                )
            )

        old_by_j = {tj.name: tj.hardware_interfaces for tj in old_tr.joints}
        new_by_j = {tj.name: tj for tj in new_tr.joints}
        for jname, old_j_ifaces in old_by_j.items():
            if not _is_actuated_in_model(new_model, jname):
                continue
            new_tj = new_by_j.get(jname)
            new_j_ifaces = new_tj.hardware_interfaces if new_tj is not None else []
            removed_j = [i for i in old_j_ifaces if i not in new_j_ifaces]
            _emit_removed_interfaces(
                regs,
                owner_label=f"<transmission name='{new_tr.name}'>",
                joint_name=jname,
                removed=removed_j,
                iface_kind="hardware",
                source_line=(new_tj.source_line if new_tj is not None else None)
                or new_tr.source_line,
            )

        changed = (
            old_tr.transmission_type != new_tr.transmission_type
            or reduction_changed
            or old_tr.joint_names != new_tr.joint_names
            or old_tr.actuator_names != new_tr.actuator_names
            or bool(added_ifaces)
            or bool(removed_ifaces)
        )
        diffs.append(
            TransmissionDiff(
                name=new_tr.name,
                status="modified" if changed else "unchanged",
                transmission_type_old=old_tr.transmission_type,
                transmission_type_new=new_tr.transmission_type,
                mechanical_reduction_old=old_tr.mechanical_reduction,
                mechanical_reduction_new=new_tr.mechanical_reduction,
                joint_names_old=old_tr.joint_names,
                joint_names_new=new_tr.joint_names,
                actuator_names_old=old_tr.actuator_names,
                actuator_names_new=new_tr.actuator_names,
                added_hardware_interfaces=added_ifaces,
                removed_hardware_interfaces=removed_ifaces,
            )
        )
    return diffs


def _diff_controls(
    old_model: RobotModel,
    new_model: RobotModel,
) -> tuple[ControlDiffResult | None, list[Regression]]:
    if (
        not old_model.ros2_controls
        and not old_model.transmissions
        and not new_model.ros2_controls
        and not new_model.transmissions
    ):
        return None, []

    regs: list[Regression] = []
    ros2_diffs = _diff_ros2_controls(old_model, new_model, regs)
    tr_diffs = _diff_transmissions(old_model, new_model, regs)
    return ControlDiffResult(ros2_control_diffs=ros2_diffs, transmission_diffs=tr_diffs), regs
