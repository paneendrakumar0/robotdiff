"""Tests for Gazebo SDF parsing, non-zero pose FK, static gravity torque, and effort limits."""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
import trimesh
from PIL import Image
from typer.testing import CliRunner

from robotdiff.cli import app
from robotdiff.diff_engine import Severity, diff_models, validate_model
from robotdiff.kinematics import GRAVITY_VECTOR, compute_kinematics
from robotdiff.models import Joint, JointType, Link, RobotModel, SourceFormat
from robotdiff.parsers import detect_format, load_robot, parse_sdf_string

FIXTURES = Path(__file__).parent / "fixtures"
runner = CliRunner()


def test_sdf_format_detection_and_cross_format_urdf_vs_sdf_zero_diff() -> None:
    sdf_path = FIXTURES / "arm_v1.sdf"
    assert detect_format(sdf_path) == SourceFormat.SDF

    urdf_model = load_robot(FIXTURES / "arm_v1.urdf")
    sdf_model = load_robot(sdf_path)
    assert sdf_model.source_format == SourceFormat.SDF

    report = diff_models(urdf_model, sdf_model)
    assert math.isclose(report.mass_delta_kg, 0.0, abs_tol=1e-12)
    assert math.isclose(report.com_shift_mm, 0.0, abs_tol=1e-9)
    assert math.isclose(report.reach_delta_mm, 0.0, abs_tol=1e-9)
    assert np.allclose(report.inertia_total_delta, 0.0, atol=1e-12)
    assert report.added_links == []
    assert report.removed_links == []
    assert report.modified_links == []
    assert report.added_joints == []
    assert report.removed_joints == []
    assert report.modified_joints == []
    assert not report.has_errors


def test_sdf_features_relative_poses_joints_and_meshes(tmp_path: Path) -> None:
    model_dir = tmp_path / "my_gazebo_bot"
    mesh_dir = model_dir / "meshes"
    mesh_dir.mkdir(parents=True)
    trimesh.creation.box(extents=(0.1, 0.1, 0.1)).export(mesh_dir / "pod.stl")

    sdf_file = model_dir / "model.sdf"
    sdf_file.write_text(
        """<?xml version="1.0"?>
<sdf version="1.9">
  <model name="sdf_features">
    <link name="base_link">
      <pose>0 0 0 0 0 0</pose>
      <inertial>
        <mass>2.0</mass>
        <inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia>
      </inertial>
      <visual name="v_pod">
        <geometry>
          <mesh><uri>model://my_gazebo_bot/meshes/pod.stl</uri><scale>1 2 1</scale></mesh>
        </geometry>
      </visual>
    </link>
    <link name="slider">
      <pose relative_to="base_link">0 0 0.5 0 0 0</pose>
      <inertial>
        <mass>1.5</mass>
        <inertia><ixx>0.005</ixx><iyy>0.005</iyy><izz>0.005</izz></inertia>
      </inertial>
      <collision name="c_cap">
        <geometry><capsule><radius>0.03</radius><length>0.12</length></capsule></geometry>
      </collision>
    </link>
    <joint name="lift_joint" type="prismatic">
      <parent>base_link</parent>
      <child>slider</child>
      <axis>
        <xyz>0 0 1</xyz>
        <limit><lower>0.0</lower><upper>0.5</upper><effort>25.0</effort></limit>
      </axis>
    </joint>
    <link name="gimbal">
      <pose relative_to="slider">0 0 0.2 0 0 0</pose>
      <inertial>
        <mass>0.5</mass>
        <inertia><ixx>0.001</ixx><iyy>0.001</iyy><izz>0.001</izz></inertia>
      </inertial>
    </link>
    <joint name="u_joint" type="universal">
      <parent>slider</parent>
      <child>gimbal</child>
    </joint>
  </model>
</sdf>
""",
        encoding="utf-8",
    )

    model = load_robot(sdf_file)
    assert model.links["base_link"].visuals[0].mesh_exists is True
    assert model.links["base_link"].visuals[0].scale == (1.0, 2.0, 1.0)
    assert model.joints["lift_joint"].joint_type == JointType.PRISMATIC
    assert model.joints["u_joint"].joint_type == JointType.UNIVERSAL
    assert model.joints["u_joint"].dof == 2

    kin = compute_kinematics(model, joint_positions={"lift_joint": 0.25})
    assert np.allclose(kin.link_transforms["slider"][:3, 3], [0.0, 0.0, 0.75], atol=1e-9)
    # Prismatic joint along +Z supports slider (1.5 kg) + gimbal (0.5 kg) = 2.0 kg -> -19.6133 N
    lift_load = kin.gravity_loads["lift_joint"]
    assert lift_load.unit == "N"
    assert math.isclose(lift_load.torque_nm, 2.0 * GRAVITY_VECTOR[2], rel_tol=1e-9)
    expected_util = 2.0 * 9.80665 / 25.0 * 100.0
    assert math.isclose(lift_load.utilization_pct or 0.0, expected_util, rel_tol=1e-9)


def test_sdf_world_parent_creates_implicit_world() -> None:
    sdf = """<sdf version="1.7">
      <model name="anchored">
        <link name="body">
          <pose>0 0 0.2 0 0 0</pose>
          <inertial><mass>1.0</mass><inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia></inertial>
        </link>
        <joint name="weld" type="fixed">
          <parent>world</parent>
          <child>body</child>
        </joint>
      </model>
    </sdf>"""
    model = parse_sdf_string(sdf)
    assert model.root_link == "world"
    assert model.joints["weld"].joint_type == JointType.FIXED


def test_analytical_static_gravity_torque_and_nonzero_pose() -> None:
    # Single horizontal arm of mass 2.0 kg at CoM x = 0.5 m from revolute joint about +Y.
    # Static gravity torque = m * g * L = 2.0 * 9.80665 * 0.5 = 9.80665 Nm.
    # At q = -pi/2 (pointing straight up along +Z), gravity torque becomes 0 Nm!
    model = RobotModel(
        name="pendulum",
        source_format=SourceFormat.URDF,
        root_link="base",
        links={
            "base": Link(name="base", mass=5.0, inertia_local_3x3=np.eye(3), has_inertial=True),
            "arm": Link(
                name="arm",
                mass=2.0,
                com_local=np.array([0.5, 0.0, 0.0]),
                inertia_local_3x3=np.eye(3),
                has_inertial=True,
            ),
        },
        joints={
            "pitch": Joint(
                name="pitch",
                joint_type=JointType.REVOLUTE,
                parent="base",
                child="arm",
                axis=np.array([0.0, 1.0, 0.0]),
                lower=-3.14,
                upper=3.14,
                effort=10.0,
            )
        },
    )

    kin_horiz = compute_kinematics(model)
    load_h = kin_horiz.gravity_loads["pitch"]
    assert math.isclose(load_h.torque_nm, 9.80665, rel_tol=1e-9)
    assert math.isclose(load_h.utilization_pct or 0.0, 98.0665, rel_tol=1e-6)

    # 98.07% > 85% triggers high_gravity_torque_utilization WARNING (not ERROR)
    regs_warn = validate_model(model, kinematics=kin_horiz)
    assert [(r.code, r.severity) for r in regs_warn] == [
        ("high_gravity_torque_utilization", Severity.WARNING)
    ]

    # At vertical pose q = -pi/2 (+X rotated around +Y by -pi/2 -> +Z), gravity torque is 0 Nm
    kin_vert = compute_kinematics(model, joint_positions={"pitch": -math.pi / 2.0})
    assert math.isclose(kin_vert.gravity_loads["pitch"].torque_nm, 0.0, abs_tol=1e-9)
    assert validate_model(model, kinematics=kin_vert) == []

    # Increase mass to 2.2 kg -> torque = 10.787 Nm > 10.0 Nm -> ERROR!
    model.links["arm"].mass = 2.2
    regs_err = validate_model(model)
    assert [(r.code, r.severity) for r in regs_err] == [
        ("gravity_torque_exceeds_effort_limit", Severity.ERROR)
    ]


def test_cli_pose_and_pose_file_with_render_and_gravity_output(tmp_path: Path) -> None:
    pose_yaml = tmp_path / "pose.yaml"
    pose_yaml.write_text("elbow_joint: -1.5707963267948966\n", encoding="utf-8")

    json_out = tmp_path / "diff.json"
    png_out = tmp_path / "posed.png"

    res = runner.invoke(
        app,
        [
            str(FIXTURES / "arm_v1.urdf"),
            str(FIXTURES / "arm_v2.urdf"),
            "--pose-file",
            str(pose_yaml),
            "--pose",
            "wrist_joint=0.5",
            "--format",
            "json",
            "--output",
            str(json_out),
            "--render",
            str(png_out),
        ],
    )
    assert res.exit_code == 0
    payload = json.loads(json_out.read_text(encoding="utf-8"))
    assert math.isclose(payload["joint_positions"]["elbow_joint"], -math.pi / 2.0, rel_tol=1e-9)
    assert math.isclose(payload["joint_positions"]["wrist_joint"], 0.5, rel_tol=1e-9)
    assert len(payload["gravity_torques"]) == 3
    with Image.open(png_out) as img:
        assert img.size == (1600, 900)


def test_arm_v1_vs_v2_gravity_torque_values() -> None:
    v1 = load_robot(FIXTURES / "arm_v1.urdf")
    v2 = load_robot(FIXTURES / "arm_v2.urdf")
    report = diff_models(v1, v2)

    by_joint = {g.joint_name: g for g in report.gravity_diffs}
    # v1 elbow: (2.4 * 0.2 + 1.2 * 0.55) * 9.80665 = 1.14 * 9.80665
    # v2 elbow: (3.0 * 0.25 + 2.4 * 0.65) * 9.80665 = 2.31 * 9.80665
    assert math.isclose(by_joint["elbow_joint"].torque_old or 0.0, 1.14 * 9.80665, rel_tol=1e-9)
    assert math.isclose(by_joint["elbow_joint"].torque_new or 0.0, 2.31 * 9.80665, rel_tol=1e-9)
    assert math.isclose(by_joint["wrist_joint"].torque_old or 0.0, 0.18 * 9.80665, rel_tol=1e-9)
    assert math.isclose(by_joint["wrist_joint"].torque_new or 0.0, 0.36 * 9.80665, rel_tol=1e-9)


def test_cli_rejects_bad_pose_string(tmp_path: Path) -> None:
    res = runner.invoke(
        app,
        [
            str(FIXTURES / "arm_v1.urdf"),
            str(FIXTURES / "arm_v2.urdf"),
            "--pose",
            "elbow_joint_without_equals",
        ],
    )
    assert res.exit_code == 2
