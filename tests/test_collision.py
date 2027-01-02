"""Unit tests for pure-Python self-collision and clearance checking."""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
import trimesh
from typer.testing import CliRunner

from robotdiff.cli import app
from robotdiff.collision import (
    _geometry_to_convex_shape,
    _gjk_distance,
    _origin_in_tetrahedron,
    check_self_collisions,
)
from robotdiff.diff_engine import Severity, diff_models
from robotdiff.formatters import format_json, format_markdown, format_terminal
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
runner = CliRunner()


def _make_chain_arm(
    *,
    tip_offset_x: float = 0.4,
    link1_fixed_to_base: bool = False,
) -> RobotModel:
    diag_inertia = np.diag([0.01, 0.01, 0.01])
    links = {
        "base": Link(
            name="base",
            mass=2.0,
            inertia_local_3x3=diag_inertia,
            collisions=[Geometry(kind=GeometryKind.BOX, size=(0.2, 0.2, 0.2))],
        ),
        "upper": Link(
            name="upper",
            mass=1.0,
            inertia_local_3x3=diag_inertia,
            collisions=[
                Geometry(
                    kind=GeometryKind.CYLINDER,
                    radius=0.05,
                    length=0.3,
                    origin_xyz=np.array([0.0, 0.0, 0.15]),
                )
            ],
        ),
        "forearm": Link(
            name="forearm",
            mass=1.0,
            inertia_local_3x3=diag_inertia,
            collisions=[
                Geometry(
                    kind=GeometryKind.CAPSULE,
                    radius=0.04,
                    length=0.35,
                    origin_xyz=np.array([0.175, 0.0, 0.0]),
                    origin_rpy=np.array([0.0, math.pi * 0.5, 0.0]),
                )
            ],
        ),
        "wrist_payload": Link(
            name="wrist_payload",
            mass=0.8,
            inertia_local_3x3=diag_inertia,
            collisions=[
                Geometry(
                    kind=GeometryKind.SPHERE,
                    radius=0.08,
                )
            ],
        ),
    }
    joints = {
        "j1": Joint(
            name="j1",
            joint_type=JointType.FIXED if link1_fixed_to_base else JointType.REVOLUTE,
            parent="base",
            child="upper",
            origin_xyz=np.array([0.0, 0.0, 0.1]),
            lower=-2.0,
            upper=2.0,
            effort=50.0,
        ),
        "j2": Joint(
            name="j2",
            joint_type=JointType.REVOLUTE,
            parent="upper",
            child="forearm",
            origin_xyz=np.array([0.0, 0.0, 0.3]),
            lower=-2.0,
            upper=2.0,
            effort=50.0,
        ),
        "j3": Joint(
            name="j3",
            joint_type=JointType.REVOLUTE,
            parent="forearm",
            child="wrist_payload",
            origin_xyz=np.array([tip_offset_x, 0.0, 0.0]),
            lower=-2.0,
            upper=2.0,
            effort=50.0,
        ),
    }
    return RobotModel(
        name="chain_arm",
        source_format=SourceFormat.URDF,
        root_link="base",
        links=links,
        joints=joints,
    )


def test_non_colliding_arm_and_clearance() -> None:
    v1 = load_robot(FIXTURES / "arm_v1.urdf")
    res = check_self_collisions(v1)
    assert res.colliding_pairs == []
    assert res.checked_pairs_count == 3
    assert res.min_clearance_m is not None
    # base_link (z<=0.10) vs link2 (z>=0.37) is ~0.27 m
    assert math.isclose(res.min_clearance_m, 0.27, abs_tol=2e-3)


def test_adjacent_and_fixed_cluster_pairs_excluded() -> None:
    # Place upper link overlapping base directly via fixed chain; adjacent/fixed must skip.
    links = {
        "base": Link(
            name="base",
            mass=2.0,
            visuals=[Geometry(kind=GeometryKind.BOX, size=(0.2, 0.2, 0.2))],
        ),
        "adapter": Link(
            name="adapter",
            mass=0.5,
            visuals=[Geometry(kind=GeometryKind.SPHERE, radius=0.09)],
        ),
        "sensor": Link(
            name="sensor",
            mass=0.2,
            visuals=[Geometry(kind=GeometryKind.SPHERE, radius=0.09)],
        ),
    }
    joints = {
        "fix1": Joint(
            name="fix1",
            joint_type=JointType.FIXED,
            parent="base",
            child="adapter",
            origin_xyz=np.array([0.0, 0.0, 0.02]),
        ),
        "fix2": Joint(
            name="fix2",
            joint_type=JointType.FIXED,
            parent="adapter",
            child="sensor",
            origin_xyz=np.array([0.0, 0.0, 0.02]),
        ),
    }
    model = RobotModel(
        name="fixed_cluster",
        source_format=SourceFormat.URDF,
        root_link="base",
        links=links,
        joints=joints,
    )
    res = check_self_collisions(model)
    assert res.checked_pairs_count == 0
    assert res.colliding_pairs == []


def test_newly_introduced_clash_resolved_clash_and_existing_clash() -> None:
    clear_model = _make_chain_arm(tip_offset_x=0.35)
    clashing = _make_chain_arm(tip_offset_x=0.35)
    clashing.joints["j3"] = Joint(
        name="j3",
        joint_type=JointType.REVOLUTE,
        parent="forearm",
        child="wrist_payload",
        origin_xyz=np.array([0.0, 0.0, -0.15]),
        lower=-2.0,
        upper=2.0,
        effort=50.0,
    )

    # 1. Clean -> Clash => NEW self-collision ERROR
    rep_new = diff_models(clear_model, clashing)
    assert rep_new.collision_diff is not None
    assert [(p.link_a, p.link_b) for p in rep_new.collision_diff.new_pairs] == [
        ("upper", "wrist_payload")
    ]
    assert rep_new.has_errors
    assert any(
        r.code == "new_self_collision" and r.severity == Severity.ERROR
        for r in rep_new.regressions
    )

    md = format_markdown(rep_new)
    term = format_terminal(rep_new, color=False)
    js = json.loads(format_json(rep_new))
    assert "NEW COLLISION" in md
    assert "upper" in term and "wrist_payload" in term
    assert len(js["self_collisions"]["new_pairs"]) == 1

    # 2. Clash -> Clean => RESOLVED positively, zero errors
    rep_res = diff_models(clashing, clear_model)
    assert rep_res.collision_diff is not None
    assert [(p.link_a, p.link_b) for p in rep_res.collision_diff.resolved_pairs] == [
        ("upper", "wrist_payload")
    ]
    assert not rep_res.has_errors
    assert "RESOLVED" in format_markdown(rep_res)

    # 3. Clash -> Clash => PRE-EXISTING warning only, never fails CI
    rep_exist = diff_models(clashing, clashing)
    assert rep_exist.collision_diff is not None
    assert [(p.link_a, p.link_b) for p in rep_exist.collision_diff.existing_pairs] == [
        ("upper", "wrist_payload")
    ]
    assert not rep_exist.has_errors
    assert any(
        r.code == "existing_self_collision" and r.severity == Severity.WARNING
        for r in rep_exist.regressions
    )


def test_mesh_convex_hull_collision_and_ignore_pair(tmp_path: Path) -> None:
    stl_a = tmp_path / "hull_a.stl"
    stl_b = tmp_path / "hull_b.stl"
    trimesh.creation.icosphere(subdivisions=1, radius=0.08).export(stl_a)
    trimesh.creation.box(extents=(0.14, 0.14, 0.14)).export(stl_b)

    model = RobotModel(
        name="mesh_clash",
        source_format=SourceFormat.URDF,
        root_link="root",
        links={
            "root": Link(name="root", mass=1.0),
            "a": Link(
                name="a",
                mass=1.0,
                visuals=[Geometry(kind=GeometryKind.MESH, mesh_path=str(stl_a), mesh_exists=True)],
            ),
            "b": Link(
                name="b",
                mass=1.0,
                collisions=[
                    Geometry(kind=GeometryKind.MESH, mesh_path=str(stl_b), mesh_exists=True)
                ],
            ),
        },
        joints={
            "ja": Joint(name="ja", joint_type=JointType.REVOLUTE, parent="root", child="a"),
            "jb": Joint(
                name="jb",
                joint_type=JointType.REVOLUTE,
                parent="root",
                child="b",
                origin_xyz=np.array([0.05, 0.0, 0.0]),
            ),
        },
    )
    res = check_self_collisions(model)
    assert [(p.link_a, p.link_b) for p in res.colliding_pairs] == [("a", "b")]

    res_ignored = check_self_collisions(model, ignore_pairs=[("b", "a")])
    assert res_ignored.colliding_pairs == []


def test_nearly_coplanar_gjk_simplex_does_not_report_remote_collision() -> None:
    # Captured Minkowski simplex from a Unitree G1 pose where Coal measured
    # 0.03615 m clearance but the old face-sign test reported a collision.
    vertices = np.array(
        [
            [0.080240485535, 0.070695233346, -0.036148726310],
            [-0.000078725352, -0.000041137634, -0.036149888600],
            [0.003079462142, -0.000741838663, -0.036149888600],
            [-0.003061725481, 0.001171783359, -0.036149888600],
        ]
    )
    assert not _origin_in_tetrahedron(*vertices)

    enclosing = np.array(
        [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [-1.0, -1.0, -1.0]]
    )
    assert _origin_in_tetrahedron(*enclosing)


def test_gjk_does_not_stop_before_detecting_shallow_box_penetration() -> None:
    # Independent Coal reports 0.3354 mm penetration. The old absolute GJK
    # stopping threshold returned a positive clearance of 2.43 micrometers.
    transform_a = np.array(
        [
            [0.992214324917, 0.106633686631, -0.064342756423, 0.0],
            [-0.111762002503, 0.990328841328, -0.082207303992, 0.0],
            [0.054954419524, 0.088758339938, 0.994536057097, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ]
    )
    transform_b = np.array(
        [
            [0.997270172633, 0.048622509233, -0.055570265183, -0.021325757716],
            [-0.046519810320, 0.998174151688, 0.038526226765, 0.036599762152],
            [0.057342044125, -0.035835938621, 0.997711218479, 0.013333223821],
            [0.0, 0.0, 0.0, 1.0],
        ]
    )
    box = Geometry(kind=GeometryKind.BOX, size=(0.1, 0.1, 0.01))
    shape_a = _geometry_to_convex_shape(box, transform_a)
    shape_b = _geometry_to_convex_shape(box, transform_b)
    assert shape_a is not None and shape_b is not None
    assert _gjk_distance(shape_a, shape_b) == (True, 0.0)


def test_cli_fails_on_new_self_collision(tmp_path: Path) -> None:
    clean_urdf = tmp_path / "clean.urdf"
    clash_urdf = tmp_path / "clash.urdf"
    inertial = (
        '<inertial><mass value="1.0"/>'
        '<inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial>'
    )
    base_xml = f"""<robot name="arm">
  <link name="base">
    {inertial}
    <collision><geometry><box size="0.2 0.2 0.2"/></geometry></collision>
  </link>
  <link name="mid">
    {inertial}
    <collision><geometry><sphere radius="0.05"/></geometry></collision>
  </link>
  <link name="tip">
    {inertial}
    <collision><geometry><box size="0.15 0.15 0.15"/></geometry></collision>
  </link>
  <joint name="j1" type="revolute">
    <parent link="base"/><child link="mid"/>
    <origin xyz="0 0 0.4"/><axis xyz="0 1 0"/>
    <limit lower="-1" upper="1" effort="50" velocity="2"/>
  </joint>
  <joint name="j2" type="revolute">
    <parent link="mid"/><child link="tip"/>
    <origin xyz="0 0 {{tip_z}}"/><axis xyz="0 1 0"/>
    <limit lower="-1" upper="1" effort="50" velocity="2"/>
  </joint>
</robot>
"""
    clean_urdf.write_text(base_xml.format(tip_z="0.3"), encoding="utf-8")
    clash_urdf.write_text(base_xml.format(tip_z="-0.4"), encoding="utf-8")

    res = runner.invoke(
        app,
        [str(clean_urdf), str(clash_urdf), "--fail-on-regression"],
    )
    assert res.exit_code == 1
    assert "NEW COLLISION" in res.stdout or "new_self_collision" in res.stdout
