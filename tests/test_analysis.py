"""Tests for Jacobian, manipulability, singularity diffing, and Monte Carlo workspace sweeps."""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
from typer.testing import CliRunner

from robotdiff.analysis import (
    compute_jacobian,
    diff_jacobians,
    find_default_ee_link,
    sweep_workspace,
)
from robotdiff.cli import app
from robotdiff.diff_engine import Severity, diff_models
from robotdiff.formatters import format_json, format_markdown
from robotdiff.kinematics import compute_kinematics
from robotdiff.models import Geometry, Joint, JointType, Link, RobotModel, SourceFormat
from robotdiff.parsers import load_robot

FIXTURES = Path(__file__).parent / "fixtures"
REPO_ROOT = Path(__file__).resolve().parent.parent
runner = CliRunner()


def _planar_two_link_model(
    *,
    l1: float = 0.6,
    l2: float = 0.4,
    effort1: float = 50.0,
    effort2: float = 25.0,
) -> RobotModel:
    return RobotModel(
        name="planar2",
        source_format=SourceFormat.URDF,
        root_link="base",
        links={
            "base": Link(name="base", mass=5.0),
            "link1": Link(
                name="link1",
                mass=2.0,
                com_local=np.array([l1 / 2.0, 0.0, 0.0]),
                inertia_local_3x3=np.diag([0.05, 0.1, 0.1]),
            ),
            "link2": Link(
                name="link2",
                mass=1.5,
                com_local=np.array([l2 / 2.0, 0.0, 0.0]),
                inertia_local_3x3=np.diag([0.04, 0.08, 0.08]),
            ),
            "ee": Link(
                name="ee",
                mass=1.0,
                com_local=np.zeros(3),
                inertia_local_3x3=np.diag([0.01, 0.01, 0.01]),
                visuals=[Geometry(kind="sphere", radius=0.03)],
            ),
        },
        joints={
            "j1": Joint(
                name="j1",
                joint_type=JointType.REVOLUTE,
                parent="base",
                child="link1",
                axis=np.array([0.0, 0.0, 1.0]),
                lower=-math.pi,
                upper=math.pi,
                effort=effort1,
            ),
            "j2": Joint(
                name="j2",
                joint_type=JointType.REVOLUTE,
                parent="link1",
                child="link2",
                origin_xyz=np.array([l1, 0.0, 0.0]),
                axis=np.array([0.0, 0.0, 1.0]),
                lower=-math.pi,
                upper=math.pi,
                effort=effort2,
            ),
            "ee_fixed": Joint(
                name="ee_fixed",
                joint_type=JointType.FIXED,
                parent="link2",
                child="ee",
                origin_xyz=np.array([l2, 0.0, 0.0]),
            ),
        },
    )


def _pendulum_extension_model(*, link_mass: float = 2.0, effort_limit: float = 5.0) -> RobotModel:
    """Vertical-at-zero 2-DOF arm whose horizontal torque exceeds effort_limit in workspace."""
    return RobotModel(
        name="pendulum2",
        source_format=SourceFormat.URDF,
        root_link="base",
        links={
            "base": Link(name="base", mass=4.0),
            "upper": Link(
                name="upper",
                mass=1.0,
                com_local=np.array([0.0, 0.0, -0.2]),
                inertia_local_3x3=np.diag([0.05, 0.05, 0.01]),
            ),
            "forearm": Link(
                name="forearm",
                mass=link_mass,
                com_local=np.array([0.0, 0.0, -0.5]),
                inertia_local_3x3=np.diag([0.08, 0.08, 0.02]),
            ),
        },
        joints={
            "j1": Joint(
                name="j1",
                joint_type=JointType.REVOLUTE,
                parent="base",
                child="upper",
                axis=np.array([0.0, 1.0, 0.0]),
                lower=-1.6,
                upper=1.6,
                effort=effort_limit,
            ),
            "j2": Joint(
                name="j2",
                joint_type=JointType.REVOLUTE,
                parent="upper",
                child="forearm",
                origin_xyz=np.array([0.0, 0.0, -0.4]),
                axis=np.array([0.0, 1.0, 0.0]),
                lower=-1.57,
                upper=1.57,
                effort=effort_limit,
            ),
        },
    )


def test_planar_jacobian_analytical_and_finite_difference_match() -> None:
    l1, l2 = 0.6, 0.4
    model = _planar_two_link_model(l1=l1, l2=l2)
    q = {"j1": 0.45, "j2": -0.7}

    assert find_default_ee_link(model) == "ee"
    jm = compute_jacobian(model, joint_positions=q)
    assert jm.ee_link == "ee"
    assert jm.active_joints == ["j1", "j2"]
    assert jm.jacobian.shape == (6, 2)

    q1, q2 = q["j1"], q["j2"]
    expected_jv = np.array(
        [
            [-l1 * math.sin(q1) - l2 * math.sin(q1 + q2), -l2 * math.sin(q1 + q2)],
            [l1 * math.cos(q1) + l2 * math.cos(q1 + q2), l2 * math.cos(q1 + q2)],
            [0.0, 0.0],
        ]
    )
    np.testing.assert_allclose(jm.jacobian[:3, :], expected_jv, atol=1e-10, rtol=1e-10)
    # 2-DOF planar arm has 0 out-of-plane translation; 2D planar manipulability is L1*L2*|sin(q2)|.
    assert jm.manipulability_trans == 0.0
    w_planar = math.sqrt(float(np.linalg.det(jm.jacobian[:2, :] @ jm.jacobian[:2, :].T)))
    assert math.isclose(w_planar, l1 * l2 * abs(math.sin(q2)), rel_tol=1e-10, abs_tol=1e-10)

    # Full 3D mixed arm (and spatial manipulability at a 3D non-planar tool point).
    arm_v1 = load_robot(FIXTURES / "arm_v1.urdf")
    arm_q = {"shoulder_joint": 0.4, "elbow_joint": 0.75, "wrist_joint": -0.5}
    arm_jac = compute_jacobian(arm_v1, ee_link="link3", joint_positions=arm_q)
    assert arm_jac.active_joints == ["shoulder_joint", "elbow_joint", "wrist_joint"]

    eps = 1e-6
    for col_idx, jname in enumerate(arm_jac.active_joints):
        q_plus = dict(arm_q)
        q_minus = dict(arm_q)
        q_plus[jname] += eps
        q_minus[jname] -= eps

        fk_plus = compute_kinematics(arm_v1, joint_positions=q_plus).link_transforms["link3"]
        fk_minus = compute_kinematics(arm_v1, joint_positions=q_minus).link_transforms["link3"]
        fk_mid = compute_kinematics(arm_v1, joint_positions=arm_q).link_transforms["link3"]

        lin_fd = (fk_plus[:3, 3] - fk_minus[:3, 3]) / (2.0 * eps)
        d_rot = (fk_plus[:3, :3] - fk_minus[:3, :3]) / (2.0 * eps)
        skew = d_rot @ fk_mid[:3, :3].T
        ang_fd = np.array([skew[2, 1], skew[0, 2], skew[1, 0]])

        np.testing.assert_allclose(arm_jac.jacobian[:3, col_idx], lin_fd, rtol=1e-4, atol=1e-6)
        np.testing.assert_allclose(arm_jac.jacobian[3:6, col_idx], ang_fd, rtol=1e-4, atol=1e-6)


def test_six_dof_manipulability_and_singularity_regression() -> None:
    # 3-link arm has full rank off-singularity and drops sigma_min < 1e-3 when outstretched.
    spatial3 = _planar_two_link_model(l1=0.5, l2=0.4)
    spatial3.joints["j3"] = Joint(
        name="j3",
        joint_type=JointType.REVOLUTE,
        parent="link2",
        child="tip3",
        origin_xyz=np.array([0.4, 0.0, 0.0]),
        axis=np.array([0.0, 0.0, 1.0]),
        lower=-math.pi,
        upper=math.pi,
    )
    spatial3.links["tip3"] = Link(name="tip3", mass=0.5)
    # Offset ee slightly past j3 along +X on fixed joint.
    spatial3.joints["ee_fixed"] = Joint(
        name="ee_fixed",
        joint_type=JointType.FIXED,
        parent="tip3",
        child="ee",
        origin_xyz=np.array([0.2, 0.0, 0.0]),
    )

    well_conditioned = compute_jacobian(
        spatial3, ee_link="ee", joint_positions={"j1": 0.2, "j2": 0.8, "j3": -0.7}
    )
    stretched_singular = compute_jacobian(
        spatial3, ee_link="ee", joint_positions={"j1": 0.2, "j2": 1e-5, "j3": -1e-5}
    )
    assert well_conditioned.sigma_min > 0.05
    assert stretched_singular.sigma_min < 1e-3

    # Build zero-pose model variants (well-conditioned vs outstretched) to test diff_jacobians.
    spatial3_ok = _planar_two_link_model(l1=0.5, l2=0.4)
    spatial3_ok.joints["j2"].origin_rpy = np.array([0.0, 0.0, 0.8])
    spatial3_ok.links["tip3"] = Link(name="tip3", mass=0.5)
    spatial3_ok.joints["j3"] = Joint(
        name="j3",
        joint_type=JointType.REVOLUTE,
        parent="link2",
        child="tip3",
        origin_xyz=np.array([0.4, 0.0, 0.0]),
        origin_rpy=np.array([0.0, 0.0, -0.7]),
        axis=np.array([0.0, 0.0, 1.0]),
    )
    spatial3_ok.joints["ee_fixed"] = Joint(
        name="ee_fixed",
        joint_type=JointType.FIXED,
        parent="tip3",
        child="ee",
        origin_xyz=np.array([0.2, 0.0, 0.0]),
    )
    jdiff, regs = diff_jacobians(spatial3_ok, spatial3, ee_link="ee")
    assert jdiff is not None
    assert jdiff.sigma_min_ratio is not None and jdiff.sigma_min_ratio < 0.05
    assert any(code == "singularity_regression" for code, _, _ in regs)
    rep_sing = diff_models(spatial3_ok, spatial3, ee_link="ee")
    assert any(
        r.code == "singularity_regression" and r.severity == Severity.WARNING
        for r in rep_sing.regressions
    )

    six_dof_example = load_robot(REPO_ROOT / "examples" / "six_dof_arm" / "v1.urdf")
    jm_ex = compute_jacobian(
        six_dof_example,
        joint_positions={
            "j1_shoulder_pan": 0.3,
            "j2_shoulder_lift": 0.45,
            "j3_elbow": 0.7,
            "j4_wrist1": -0.6,
            "j5_wrist2": 0.5,
            "j6_wrist3": 0.2,
        },
    )
    assert len(jm_ex.active_joints) == 6
    assert jm_ex.manipulability_trans > 0.0

    # Orthogonal 6-DOF arm (Z, Y, Y, X, Y, Z wrist) has full 6D rank away from singularities.
    ortho6 = RobotModel(
        name="ortho6",
        source_format=SourceFormat.URDF,
        root_link="l0",
        links={f"l{i}": Link(name=f"l{i}", mass=1.0) for i in range(7)},
        joints={
            "j1": Joint(
                name="j1",
                joint_type=JointType.REVOLUTE,
                parent="l0",
                child="l1",
                axis=np.array([0.0, 0.0, 1.0]),
            ),
            "j2": Joint(
                name="j2",
                joint_type=JointType.REVOLUTE,
                parent="l1",
                child="l2",
                origin_xyz=np.array([0.0, 0.0, 0.2]),
                axis=np.array([0.0, 1.0, 0.0]),
            ),
            "j3": Joint(
                name="j3",
                joint_type=JointType.REVOLUTE,
                parent="l2",
                child="l3",
                origin_xyz=np.array([0.4, 0.0, 0.0]),
                axis=np.array([0.0, 1.0, 0.0]),
            ),
            "j4": Joint(
                name="j4",
                joint_type=JointType.REVOLUTE,
                parent="l3",
                child="l4",
                origin_xyz=np.array([0.35, 0.0, 0.0]),
                axis=np.array([1.0, 0.0, 0.0]),
            ),
            "j5": Joint(
                name="j5",
                joint_type=JointType.REVOLUTE,
                parent="l4",
                child="l5",
                origin_xyz=np.array([0.1, 0.0, 0.0]),
                axis=np.array([0.0, 1.0, 0.0]),
            ),
            "j6": Joint(
                name="j6",
                joint_type=JointType.REVOLUTE,
                parent="l5",
                child="l6",
                origin_xyz=np.array([0.12, 0.0, 0.0]),
                axis=np.array([1.0, 0.0, 0.0]),
            ),
        },
    )
    jm6 = compute_jacobian(
        ortho6,
        ee_link="l6",
        joint_positions={"j1": 0.3, "j2": 0.5, "j3": -0.8, "j4": 0.4, "j5": 0.6, "j6": 0.2},
    )
    assert len(jm6.active_joints) == 6
    assert jm6.manipulability_trans > 0.0
    assert jm6.manipulability_full is not None and jm6.manipulability_full > 1e-4
    assert math.isfinite(jm6.condition_number)

    # Wrist-lock singularity (j5 = 1e-4 aligns j4 and j6 X axes).
    jm6_singular = compute_jacobian(
        ortho6,
        ee_link="l6",
        joint_positions={"j1": 0.3, "j2": 0.5, "j3": -0.8, "j4": 0.4, "j5": 1e-4, "j6": 0.2},
    )
    assert jm6_singular.sigma_min < 1e-3


def test_deterministic_workspace_sweep_and_worst_case_torque() -> None:
    arm_v1 = load_robot(FIXTURES / "arm_v1.urdf")
    sw1 = sweep_workspace(arm_v1, samples=100, seed=42)
    sw2 = sweep_workspace(arm_v1, samples=100, seed=42)

    assert sw1.ee_link == "link3"
    assert sw1.hull_volume_m3 > 0.0
    assert sw1.hull_volume_m3 == sw2.hull_volume_m3
    assert sw1.bbox_volume_m3 == sw2.bbox_volume_m3
    assert sw1.max_reach_mm == sw2.max_reach_mm
    assert (
        sw1.joint_peaks["elbow_joint"].peak_abs_torque
        == sw2.joint_peaks["elbow_joint"].peak_abs_torque
    )

    # Confirm the recorded worst-case pose reproduces the peak static gravity torque cleanly.
    elbow_peak = sw1.joint_peaks["elbow_joint"]
    kin_worst = compute_kinematics(arm_v1, joint_positions=elbow_peak.worst_pose)
    assert math.isclose(
        abs(kin_worst.gravity_loads["elbow_joint"].torque_nm),
        elbow_peak.peak_abs_torque,
        rel_tol=1e-9,
    )

    arm_v2 = load_robot(FIXTURES / "arm_v2.urdf")
    rep = diff_models(arm_v1, arm_v2, sweep_samples=100, sweep_seed=42)
    assert rep.sweep_diff is not None
    assert rep.sweep_diff.hull_volume_new_m3 > rep.sweep_diff.hull_volume_old_m3
    assert rep.sweep_diff.hull_volume_delta_pct is not None
    assert rep.sweep_diff.hull_volume_delta_pct > 50.0


def test_sweep_worst_case_effort_limit_regression_and_cli_integration(tmp_path: Path) -> None:
    ok_pend = _pendulum_extension_model(link_mass=0.2, effort_limit=10.0)
    bad_pend = _pendulum_extension_model(link_mass=3.0, effort_limit=10.0)

    old_path = tmp_path / "pend_old.urdf"
    new_path = tmp_path / "pend_new.urdf"
    # Serialize simple minimal URDFs directly so CLI flags (--ee-link, --sweep, --config) run E2E.
    urdf_tpl = """<?xml version="1.0"?>
<robot name="{name}">
  <link name="base">
    <inertial>
      <mass value="4.0"/>
      <inertia ixx="0.1" ixy="0" ixz="0" iyy="0.1" iyz="0" izz="0.1"/>
    </inertial>
  </link>
  <link name="upper">
    <inertial>
      <origin xyz="0 0 -0.2"/><mass value="1.0"/>
      <inertia ixx="0.05" ixy="0" ixz="0" iyy="0.05" iyz="0" izz="0.01"/>
    </inertial>
    <visual><origin xyz="0 0 -0.2"/><geometry><box size="0.06 0.06 0.4"/></geometry></visual>
  </link>
  <link name="forearm">
    <inertial>
      <origin xyz="0 0 -0.5"/><mass value="{mass}"/>
      <inertia ixx="0.08" ixy="0" ixz="0" iyy="0.08" iyz="0" izz="0.02"/>
    </inertial>
    <visual><origin xyz="0 0 -0.25"/><geometry><box size="0.05 0.05 0.5"/></geometry></visual>
  </link>
  <joint name="j1" type="revolute">
    <parent link="base"/><child link="upper"/>
    <axis xyz="0 1 0"/><limit lower="-1.6" upper="1.6" effort="{effort}" velocity="2.0"/>
  </joint>
  <joint name="j2" type="revolute">
    <parent link="upper"/><child link="forearm"/>
    <origin xyz="0 0 -0.4"/><axis xyz="0 1 0"/>
    <limit lower="-1.57" upper="1.57" effort="{effort}" velocity="2.0"/>
  </joint>
</robot>
"""
    old_path.write_text(urdf_tpl.format(name=ok_pend.name, mass="0.2", effort="10.0"))
    new_path.write_text(urdf_tpl.format(name=bad_pend.name, mass="3.0", effort="10.0"))

    # At zero pose (pointing straight down), gravity torque is 0 Nm so --sweep 0 passes.
    res_zero = runner.invoke(
        app,
        [str(old_path), str(new_path), "--ee-link", "forearm", "--fail-on-regression"],
    )
    assert res_zero.exit_code == 0, res_zero.output

    # With --sweep 120, peak horizontal torque exceeds 10 Nm and triggers ERROR exit code 1.
    json_out = tmp_path / "sweep_report.json"
    res_sweep = runner.invoke(
        app,
        [
            str(old_path),
            str(new_path),
            "--ee-link",
            "forearm",
            "--sweep",
            "120",
            "--format",
            "json",
            "--output",
            str(json_out),
            "--fail-on-regression",
        ],
    )
    assert res_sweep.exit_code == 1
    payload = json.loads(json_out.read_text(encoding="utf-8"))
    assert payload["jacobian"]["new"]["ee_link"] == "forearm"
    assert payload["workspace_sweep"]["samples"] == 120
    assert any(r["code"] == "sweep_torque_exceeds_effort_limit" for r in payload["regressions"])

    # Also verify .robotdiff.yml sweep_samples integration + markdown output.
    cfg_file = tmp_path / ".robotdiff.yml"
    cfg_file.write_text("sweep_samples: 60\n", encoding="utf-8")
    md_out = tmp_path / "audit.md"
    res_cfg = runner.invoke(
        app,
        [
            str(FIXTURES / "arm_v1.urdf"),
            "--config",
            str(cfg_file),
            "--format",
            "markdown",
            "--output",
            str(md_out),
        ],
    )
    assert res_cfg.exit_code == 0, res_cfg.output
    md_txt = md_out.read_text(encoding="utf-8")
    assert "### Jacobian & Manipulability" in md_txt
    assert "### Workspace & Torque Sweep (60 samples, seed=42)" in md_txt

    # Programmatic Markdown check for full diff report with sweep.
    full_rep = diff_models(
        load_robot(FIXTURES / "arm_v1.urdf"),
        load_robot(FIXTURES / "arm_v2.urdf"),
        sweep_samples=40,
    )
    assert "Workspace & Torque Sweep (40 samples, seed=42)" in format_markdown(full_rep)
    assert json.loads(format_json(full_rep))["workspace_sweep"]["samples"] == 40
