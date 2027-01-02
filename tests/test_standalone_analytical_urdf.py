"""Analytical checks on descriptions created here, independent of the Model Zoo."""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
import pytest
from typer.testing import CliRunner

from robotdiff.analysis import compute_jacobian
from robotdiff.cli import app
from robotdiff.collision import check_self_collisions
from robotdiff.diff_engine import audit_model, diff_models
from robotdiff.exceptions import ParseError
from robotdiff.impact import engineering_impact
from robotdiff.kinematics import compute_kinematics, se3_from_xyz_rpy
from robotdiff.parsers import load_robot
from robotdiff.renderer import render_ghost_diff


def _write(tmp_path: Path, name: str, body: str) -> Path:
    path = tmp_path / name
    path.write_text(f'<robot name="unseen">{body}</robot>', encoding="utf-8")
    return path


def _inertial(mass: float, x: float = 0.0) -> str:
    return (
        f'<inertial><origin xyz="{x} 0 0"/><mass value="{mass}"/>'
        '<inertia ixx="0.1" ixy="0" ixz="0" iyy="0.2" iyz="0" izz="0.3"/>'
        '</inertial>'
    )


def test_unseen_single_link_mass_com_and_inertia(tmp_path: Path) -> None:
    path = _write(tmp_path, "one.urdf", f'<link name="base">{_inertial(2, 0.25)}</link>')
    model = load_robot(path)
    kin = compute_kinematics(model)
    assert kin.total_mass_kg == pytest.approx(2.0)
    assert kin.com_world_m == pytest.approx([0.25, 0.0, 0.0])
    assert np.allclose(kin.inertia_total_3x3, np.diag([0.1, 0.2, 0.3]), atol=1e-12)
    assert kin.dof_count == 0


def test_unseen_serial_joint_math_at_100_poses(tmp_path: Path) -> None:
    path = _write(
        tmp_path,
        "serial.urdf",
        f'<link name="base">{_inertial(2)}</link>'
        '<link name="mount"/>'
        f'<link name="arm">{_inertial(1, 0.5)}</link>'
        f'<link name="slide">{_inertial(0.5)}</link>'
        '<link name="tip"/>'
        '<joint name="weld" type="fixed"><parent link="base"/><child link="mount"/>'
        '<origin xyz="0.1 0 0"/></joint>'
        '<joint name="shoulder" type="revolute"><parent link="mount"/>'
        '<child link="arm"/><axis xyz="0 1 0"/>'
        '<limit lower="-1" upper="1" effort="20" velocity="2"/></joint>'
        '<joint name="slider" type="prismatic"><parent link="arm"/>'
        '<child link="slide"/><origin xyz="1 0 0"/><axis xyz="0 0 1"/>'
        '<limit lower="-0.5" upper="0.5" effort="10" velocity="1"/></joint>'
        '<joint name="spin" type="continuous"><parent link="slide"/>'
        '<child link="tip"/><origin xyz="0.2 0 0"/><axis xyz="0 0 1"/>'
        '<limit effort="5" velocity="2"/></joint>',
    )
    model = load_robot(path)
    zero = compute_kinematics(model)
    assert zero.total_mass_kg == pytest.approx(3.5)
    assert zero.com_world_m == pytest.approx([1.15 / 3.5, 0.0, 0.0])
    assert zero.gravity_loads["shoulder"].torque_nm == pytest.approx(9.80665)
    # Prismatic load is signed along the positive joint axis (+z).
    assert zero.gravity_loads["slider"].torque_nm == pytest.approx(-4.903325)
    rng = np.random.default_rng(151)
    for _ in range(100):
        pose = {
            "shoulder": float(rng.uniform(-0.8, 0.8)),
            "slider": float(rng.uniform(-0.3, 0.3)),
            "spin": float(rng.uniform(-math.pi, math.pi)),
        }
        jac = compute_jacobian(model, ee_link="tip", joint_positions=pose)
        assert jac is not None
        assert jac.active_joints == ["shoulder", "slider", "spin"]
        for col, name in enumerate(jac.active_joints):
            eps = 1e-6
            plus = compute_kinematics(model, joint_positions={**pose, name: pose[name] + eps})
            minus = compute_kinematics(model, joint_positions={**pose, name: pose[name] - eps})
            finite_difference = (
                plus.link_transforms["tip"][:3, 3] - minus.link_transforms["tip"][:3, 3]
            ) / (2 * eps)
            assert np.allclose(jac.jacobian[:3, col], finite_difference, atol=1e-9, rtol=0)


def test_unseen_branched_mimic_virtual_work(tmp_path: Path) -> None:
    path = _write(
        tmp_path,
        "branch.urdf",
        '<link name="base"/>'
        f'<link name="master_tip">{_inertial(1, 1)}</link>'
        f'<link name="follower_tip">{_inertial(1, 1)}</link>'
        '<joint name="master" type="revolute"><parent link="base"/>'
        '<child link="master_tip"/><axis xyz="0 1 0"/>'
        '<limit lower="-1" upper="1" effort="20" velocity="1"/></joint>'
        '<joint name="follower" type="revolute"><parent link="base"/>'
        '<child link="follower_tip"/><axis xyz="0 1 0"/>'
        '<limit lower="-3" upper="3" effort="20" velocity="1"/>'
        '<mimic joint="master" multiplier="-2" offset="0.3"/></joint>',
    )
    model = load_robot(path)
    for q in np.linspace(-0.7, 0.7, 100):
        pose = {"master": float(q)}
        kin = compute_kinematics(model, joint_positions=pose)
        follower_q = -2 * q + 0.3
        expected_load = 9.80665 * (math.cos(q) - 2 * math.cos(follower_q))
        assert kin.gravity_loads["master"].torque_nm == pytest.approx(expected_load, abs=1e-10)
        jac = compute_jacobian(model, ee_link="follower_tip", joint_positions=pose)
        assert jac is not None and jac.active_joints == ["master"]
        eps = 1e-6
        plus = compute_kinematics(model, joint_positions={"master": float(q + eps)})
        minus = compute_kinematics(model, joint_positions={"master": float(q - eps)})
        fd = (
            plus.link_transforms["follower_tip"][:3, 3]
            - minus.link_transforms["follower_tip"][:3, 3]
        ) / (2 * eps)
        assert np.allclose(jac.jacobian[:3, 0], fd, atol=1e-9, rtol=0)


def test_unseen_floating_base_jacobian_by_finite_differences(tmp_path: Path) -> None:
    path = _write(
        tmp_path,
        "floating.urdf",
        f'<link name="base">{_inertial(2)}</link>'
        f'<link name="tip">{_inertial(1, 0.2)}</link>'
        '<joint name="hinge" type="revolute"><parent link="base"/><child link="tip"/>'
        '<origin xyz="0.5 0 0"/><axis xyz="0 1 0"/>'
        '<limit lower="-1" upper="1" effort="20" velocity="2"/></joint>',
    )
    model = load_robot(path)
    base = se3_from_xyz_rpy([0.4, -0.2, 0.6], [0.3, -0.4, 0.2])
    for q in np.linspace(-0.8, 0.8, 20):
        kin = compute_kinematics(model, joint_positions={"hinge": float(q)},
                                 base_transform=base)
        jac = compute_jacobian(
            model, ee_link="tip", joint_positions={"hinge": float(q)},
            kinematics=kin, include_floating_base=True, base_velocity_frame="world",
        )
        assert jac is not None and jac.jacobian.shape == (6, 7)
        eps = 1e-6
        for col in range(6):
            plus, minus = base.copy(), base.copy()
            if col < 3:
                plus[col, 3] += eps
                minus[col, 3] -= eps
            else:
                direction = np.zeros(3)
                direction[col - 3] = 1.0
                plus[:3, :3] = se3_from_xyz_rpy([0, 0, 0], direction * eps)[:3, :3] @ base[:3, :3]
                minus[:3, :3] = se3_from_xyz_rpy([0, 0, 0], -direction * eps)[:3, :3] @ base[:3, :3]
            p_plus = compute_kinematics(
                model, joint_positions={"hinge": float(q)}, base_transform=plus
            ).link_transforms["tip"][:3, 3]
            p_minus = compute_kinematics(
                model, joint_positions={"hinge": float(q)}, base_transform=minus
            ).link_transforms["tip"][:3, 3]
            assert np.allclose(
                jac.jacobian[:3, col], (p_plus - p_minus) / (2 * eps), atol=1e-9, rtol=0
            )


def test_unseen_collision_and_clearance(tmp_path: Path) -> None:
    def description(offset: float) -> str:
        return (
            '<link name="base"/>'
            '<link name="left"><collision><geometry><sphere radius="0.1"/>'
            '</geometry></collision></link>'
            '<link name="right"><collision><geometry><sphere radius="0.1"/>'
            '</geometry></collision></link>'
            '<joint name="a" type="revolute"><parent link="base"/><child link="left"/>'
            '<limit lower="-1" upper="1" effort="1" velocity="1"/></joint>'
            '<joint name="b" type="revolute"><parent link="base"/><child link="right"/>'
            f'<origin xyz="{offset} 0 0"/>'
            '<limit lower="-1" upper="1" effort="1" velocity="1"/></joint>'
        )

    separated = load_robot(_write(tmp_path, "separated.urdf", description(0.6)))
    overlapping = load_robot(_write(tmp_path, "overlap.urdf", description(0.15)))
    gap = check_self_collisions(separated)
    assert gap.colliding_pairs == []
    assert gap.pair_distances[("left", "right")] == pytest.approx(0.4, abs=5e-5)
    contact = check_self_collisions(overlapping)
    assert [(pair.link_a, pair.link_b) for pair in contact.colliding_pairs] == [
        ("left", "right")
    ]


def test_unseen_bad_physics_and_end_to_end_reports(tmp_path: Path) -> None:
    old_path = _write(
        tmp_path,
        "old.urdf",
        f'<link name="base">{_inertial(2)}</link>'
        f'<link name="payload">{_inertial(1)}</link>'
        '<joint name="lift" type="prismatic"><parent link="base"/>'
        '<child link="payload"/><axis xyz="0 0 1"/>'
        '<limit lower="0" upper="1" effort="20" velocity="1"/></joint>',
    )
    new_path = _write(
        tmp_path,
        "new.urdf",
        f'<link name="base">{_inertial(2)}</link>'
        f'<link name="payload">{_inertial(4)}</link>'
        '<joint name="lift" type="prismatic"><parent link="base"/>'
        '<child link="payload"/><axis xyz="0 0 1"/>'
        '<limit lower="0" upper="0.5" effort="20" velocity="1"/></joint>',
    )
    old, new = load_robot(old_path), load_robot(new_path)
    report = diff_models(old, new)
    assert report.mass_delta_kg == pytest.approx(3.0)
    assert any(item.name == "lift" for item in report.modified_joints)
    impact = engineering_impact(report)
    assert impact["calculated_physical_changes"]["mass_delta_kg"] == pytest.approx(3.0)
    assert impact["potential_engineering_consequences"]
    assert "Physical safety has not been established." in impact["unsupported_conclusions"]

    output_json = tmp_path / "report.json"
    output_impact = tmp_path / "impact.json"
    result = CliRunner().invoke(
        app,
        [str(old_path), str(new_path), "--format", "json", "--output", str(output_json),
         "--impact-output", str(output_impact)],
    )
    assert result.exit_code == 0, result.output
    assert json.loads(output_json.read_text())["summary"]["mass_delta_kg"] == pytest.approx(3.0)
    assert json.loads(output_impact.read_text())["calculated_physical_changes"][
        "mass_delta_kg"
    ] == pytest.approx(3.0)
    png = render_ghost_diff(old, new, tmp_path / "unseen.png", width_px=640, height_px=420)
    assert png.stat().st_size > 1000

    missing_mass = _write(
        tmp_path,
        "missing.urdf",
        '<link name="base"/><link name="moving"/>'
        '<joint name="move" type="prismatic"><parent link="base"/>'
        '<child link="moving"/><axis xyz="0 0 1"/>'
        '<limit lower="0" upper="1" effort="1" velocity="1"/></joint>',
    )
    audit = audit_model(load_robot(missing_mass))
    assert any(item.code == "zero_mass_moving_link" for item in audit.regressions)
    audit_json = tmp_path / "audit.json"
    audit_cli = CliRunner().invoke(
        app, [str(missing_mass), "--format", "json", "--output", str(audit_json)]
    )
    assert audit_cli.exit_code == 0, audit_cli.output
    assert any(
        item["code"] == "zero_mass_moving_link"
        for item in json.loads(audit_json.read_text())["regressions"]
    )
    invalid = _write(tmp_path, "invalid.urdf", '<link name="base"><inertial>'
                     '<mass value="nan"/></inertial></link>')
    with pytest.raises(ParseError, match="Non-finite float 'nan' for mass@value"):
        load_robot(invalid)
