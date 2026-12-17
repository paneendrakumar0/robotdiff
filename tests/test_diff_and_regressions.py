"""Unit tests for diff engine, cross-format diffing, and physical regression detection."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np

from robotdiff.diff_engine import Severity, diff_models, validate_model
from robotdiff.models import (
    Geometry,
    GeometryKind,
    Joint,
    JointType,
    Link,
    RobotModel,
    SourceFormat,
)
from robotdiff.parsers import load_robot

FIXTURES = Path(__file__).parent / "fixtures"


def test_arm_v1_vs_v2_exact_physical_diff() -> None:
    v1 = load_robot(FIXTURES / "arm_v1.urdf")
    v2 = load_robot(FIXTURES / "arm_v2.urdf")

    report = diff_models(v1, v2)

    assert math.isclose(report.mass_old_kg, 9.6, rel_tol=1e-12)
    assert math.isclose(report.mass_new_kg, 11.4, rel_tol=1e-12)
    assert math.isclose(report.mass_delta_kg, 1.8, rel_tol=1e-12)
    assert math.isclose(report.mass_delta_pct or 0.0, 18.75, rel_tol=1e-12)

    expected_com_old = np.array([0.11875, 0.0, 0.24375])
    expected_com_new = np.array([2.31 / 11.4, 0.0, 3.06 / 11.4])
    expected_shift = expected_com_new - expected_com_old
    expected_shift_mm = float(np.linalg.norm(expected_shift) * 1000.0)

    assert np.allclose(report.com_old_m, expected_com_old, atol=1e-12)
    assert np.allclose(report.com_new_m, expected_com_new, atol=1e-12)
    assert np.allclose(report.com_shift_vec_m, expected_shift, atol=1e-12)
    assert math.isclose(report.com_shift_mm, expected_shift_mm, rel_tol=1e-12)

    expected_reach_v1_mm = math.sqrt(0.70**2 + 0.02**2 + 0.42**2) * 1000.0
    expected_reach_v2_mm = math.sqrt(0.80**2 + 0.02**2 + 0.42**2) * 1000.0
    assert math.isclose(report.reach_old_mm, expected_reach_v1_mm, rel_tol=1e-12)
    assert math.isclose(report.reach_new_mm, expected_reach_v2_mm, rel_tol=1e-12)
    assert math.isclose(
        report.reach_delta_mm,
        expected_reach_v2_mm - expected_reach_v1_mm,
        rel_tol=1e-12,
    )

    assert report.dof_old == 3
    assert report.dof_new == 3
    assert report.dof_delta == 0

    assert [d.name for d in report.modified_links] == ["link2", "link3"]
    assert report.unchanged_links_count == 2
    assert [d.name for d in report.modified_joints] == ["elbow_joint", "wrist_joint"]
    assert report.unchanged_joints_count == 1

    # Valid models should produce zero regression errors or warnings
    assert not report.has_errors
    assert report.regressions == []


def test_cross_format_urdf_vs_mjcf_equivalence() -> None:
    urdf_model = load_robot(FIXTURES / "arm_v1.urdf")
    mjcf_model = load_robot(FIXTURES / "arm_v1.xml")

    report = diff_models(urdf_model, mjcf_model)

    assert report.old_format == "urdf"
    assert report.new_format == "mjcf"

    # All physical, kinematic, and geometric invariants match identically
    assert math.isclose(report.mass_delta_kg, 0.0, abs_tol=1e-12)
    assert math.isclose(report.com_shift_mm, 0.0, abs_tol=1e-9)
    assert math.isclose(report.reach_delta_mm, 0.0, abs_tol=1e-9)
    assert np.allclose(report.inertia_total_delta, 0.0, atol=1e-12)
    assert np.allclose(report.principal_inertia_delta, 0.0, atol=1e-12)
    assert report.dof_delta == 0

    assert report.added_links == []
    assert report.removed_links == []
    assert report.modified_links == []
    assert report.unchanged_links_count == 4

    assert report.added_joints == []
    assert report.removed_joints == []
    # Only URDF velocity limits differ (MJCF has no joint velocity limit attribute)
    for jdiff in report.modified_joints:
        assert jdiff.changed_fields == ["velocity"]
        assert math.isclose(jdiff.origin_shift_mm, 0.0, abs_tol=1e-9)
        assert math.isclose(jdiff.origin_rotation_deg, 0.0, abs_tol=1e-9)
        assert jdiff.axis_angle_deg in (None, 0.0) or math.isclose(
            jdiff.axis_angle_deg or 0.0, 0.0, abs_tol=1e-9
        )
    assert not report.has_errors


def test_cross_format_mjcf_vs_urdf_v2() -> None:
    mjcf_v1 = load_robot(FIXTURES / "arm_v1.xml")
    urdf_v2 = load_robot(FIXTURES / "arm_v2.urdf")

    report = diff_models(mjcf_v1, urdf_v2)
    assert math.isclose(report.mass_delta_kg, 1.8, rel_tol=1e-12)
    assert math.isclose(report.com_shift_mm, 87.43443359, rel_tol=1e-6)
    assert not report.has_errors


def test_bad_inertia_fixture_regressions() -> None:
    v1 = load_robot(FIXTURES / "arm_v1.urdf")
    bad = load_robot(FIXTURES / "arm_v2_bad_inertia.urdf")

    report = diff_models(v1, bad)
    assert report.has_errors

    codes_by_target = {(r.target, r.code, r.severity) for r in report.regressions}
    assert ("link2", "non_positive_definite_inertia", Severity.ERROR) in codes_by_target
    assert ("link3", "triangle_inequality_violation", Severity.ERROR) in codes_by_target


def test_all_regression_rules_detected() -> None:
    model = RobotModel(
        name="broken_robot",
        source_format=SourceFormat.URDF,
        root_link="base",
        links={
            "base": Link(
                name="base",
                mass=-1.0,
                inertia_local_3x3=np.diag([1.0, 1.0, 5.0]),  # positive-def, violates triangle
                has_inertial=True,
                visuals=[
                    Geometry(
                        kind=GeometryKind.MESH,
                        mesh_path="package://missing/arm.stl",
                        mesh_raw_uri="package://missing/arm.stl",
                        mesh_exists=False,
                    )
                ],
            ),
            "moving_zero": Link(name="moving_zero", mass=0.0),
            "ee_fixed": Link(name="ee_fixed", mass=0.0),  # massless fixed frame is OK!
            "orphan": Link(name="orphan", mass=1.0, inertia_local_3x3=np.eye(3), has_inertial=True),
        },
        joints={
            "j_inv": Joint(
                name="j_inv",
                joint_type=JointType.REVOLUTE,
                parent="base",
                child="moving_zero",
                lower=1.5,
                upper=-1.5,
            ),
            "j_fixed": Joint(
                name="j_fixed",
                joint_type=JointType.FIXED,
                parent="moving_zero",
                child="ee_fixed",
            ),
        },
    )

    regs = validate_model(model)
    codes = {(r.target, r.code, r.severity) for r in regs}

    assert ("base", "negative_mass", Severity.ERROR) in codes
    assert ("base", "triangle_inequality_violation", Severity.ERROR) in codes
    assert ("moving_zero", "zero_mass_moving_link", Severity.ERROR) in codes
    assert ("j_inv", "inverted_joint_limits", Severity.ERROR) in codes
    assert ("orphan", "orphan_link", Severity.ERROR) in codes
    assert ("base", "missing_mesh", Severity.WARNING) in codes

    # Fixed dummy link with mass=0 must NOT be flagged as zero_mass_moving_link
    assert ("ee_fixed", "zero_mass_moving_link", Severity.ERROR) not in codes


def test_cross_format_urdf_vs_xacro_exact_zero_diff() -> None:
    urdf_model = load_robot(FIXTURES / "arm_v1.urdf")
    xacro_model = load_robot(FIXTURES / "arm_v1.urdf.xacro", use_xacro_cli=False)
    report = diff_models(urdf_model, xacro_model)
    assert math.isclose(report.mass_delta_kg, 0.0, abs_tol=1e-12)
    assert math.isclose(report.com_shift_mm, 0.0, abs_tol=1e-9)
    assert math.isclose(report.reach_delta_mm, 0.0, abs_tol=1e-9)
    assert report.modified_links == []
    assert report.modified_joints == []


def test_added_and_removed_links_and_joints() -> None:
    old = RobotModel(
        name="arm",
        source_format=SourceFormat.URDF,
        root_link="base",
        links={
            "base": Link(name="base", mass=2.0, inertia_local_3x3=np.eye(3), has_inertial=True),
            "old_tip": Link(
                name="old_tip", mass=1.0, inertia_local_3x3=np.eye(3), has_inertial=True
            ),
        },
        joints={
            "j_old": Joint(
                name="j_old",
                joint_type=JointType.FIXED,
                parent="base",
                child="old_tip",
            ),
        },
    )
    new = RobotModel(
        name="arm",
        source_format=SourceFormat.URDF,
        root_link="base",
        links={
            "base": Link(name="base", mass=2.0, inertia_local_3x3=np.eye(3), has_inertial=True),
            "new_tip": Link(
                name="new_tip",
                mass=1.5,
                inertia_local_3x3=np.eye(3),
                has_inertial=True,
                visuals=[Geometry(kind=GeometryKind.SPHERE, radius=0.05)],
            ),
        },
        joints={
            "j_new": Joint(
                name="j_new",
                joint_type=JointType.REVOLUTE,
                parent="base",
                child="new_tip",
                lower=-1.0,
                upper=1.0,
            ),
        },
    )
    report = diff_models(old, new)
    assert [link.name for link in report.added_links] == ["new_tip"]
    assert [link.name for link in report.removed_links] == ["old_tip"]
    assert [joint.name for joint in report.added_joints] == ["j_new"]
    assert [joint.name for joint in report.removed_joints] == ["j_old"]
    assert report.dof_old == 0
    assert report.dof_new == 1
    assert report.dof_delta == 1

