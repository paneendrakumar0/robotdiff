"""Hardening and edge-case tests across parsers, kinematics, diffs, and public API."""

from __future__ import annotations

import json
import math
from importlib.metadata import version
from pathlib import Path

import numpy as np
import pytest
import trimesh
from typer.testing import CliRunner

import robotdiff
from robotdiff.cli import app
from robotdiff.diff_engine import Severity, diff_models, validate_model
from robotdiff.exceptions import ParseError
from robotdiff.formatters import format_json
from robotdiff.kinematics import compute_kinematics
from robotdiff.parsers import load_robot

FIXTURES = Path(__file__).parent / "fixtures"
runner = CliRunner()


def test_public_api_version_and_json_schema_version() -> None:
    assert robotdiff.__version__ == version("robotdiff")
    for sym in (
        "load_robot",
        "compute_kinematics",
        "compute_jacobian",
        "diff_models",
        "sweep_workspace",
        "audit_model",
        "check_self_collisions",
        "parse_usd",
        "parse_srdf",
        "format_sarif",
        "render_ghost_diff",
        "render_html_diff",
    ):
        assert hasattr(robotdiff, sym)

    res = runner.invoke(app, ["--version"])
    assert res.exit_code == 0
    assert f"robotdiff {version('robotdiff')}" in res.stdout

    v1 = load_robot(FIXTURES / "arm_v1.urdf")
    v2 = load_robot(FIXTURES / "arm_v2.urdf")
    payload = json.loads(format_json(diff_models(v1, v2)))
    assert payload["schema_version"] == "1.0"
    assert list(payload.keys())[0] == "schema_version"


@pytest.mark.parametrize(
    ("suffix", "body"),
    [
        (".urdf", '<robot name="bad">\n  <link name="a">\n    <broken\n</robot>'),
        (".xacro", '<robot xmlns:xacro="http://www.ros.org/wiki/xacro">\n  <link\n</robot>'),
        (".xml", '<mujoco model="bad">\n  <worldbody>\n    <body\n</mujoco>'),
        (".sdf", '<sdf version="1.8">\n  <model name="m">\n    <link\n</sdf>'),
    ],
)
def test_malformed_xml_reports_line_numbers(tmp_path: Path, suffix: str, body: str) -> None:
    p = tmp_path / f"broken{suffix}"
    p.write_text(body, encoding="utf-8")
    with pytest.raises(ParseError) as exc_info:
        load_robot(p)
    assert exc_info.value.line is not None
    assert exc_info.value.line >= 3


def test_deeply_nested_xacro_includes_and_math_expressions(tmp_path: Path) -> None:
    sub = tmp_path / "macros" / "deep"
    sub.mkdir(parents=True)

    (sub / "consts.xacro").write_text(
        """<robot xmlns:xacro="http://www.ros.org/wiki/xacro">
  <xacro:property name="arm_len" value="${0.25 * 2}"/>
  <xacro:property name="half_pi" value="${pi / 2.0}"/>
</robot>
""",
        encoding="utf-8",
    )
    (sub.parent / "link_macro.xacro").write_text(
        """<robot xmlns:xacro="http://www.ros.org/wiki/xacro">
  <xacro:include filename="deep/consts.xacro"/>
  <xacro:macro name="segment" params="name len mass">
    <link name="${name}">
      <inertial>
        <origin xyz="${len / 2.0} 0 0"/>
        <mass value="${mass}"/>
        <inertia ixx="0.01" iyy="0.02" izz="0.02" ixy="0" ixz="0" iyz="0"/>
      </inertial>
      <visual>
        <origin xyz="${len / 2.0} 0 0" rpy="0 ${cos(half_pi)} ${sin(0.0)}"/>
        <geometry><box size="${len} 0.05 0.05"/></geometry>
      </visual>
    </link>
  </xacro:macro>
</robot>
""",
        encoding="utf-8",
    )
    main_xacro = tmp_path / "robot.urdf.xacro"
    main_xacro.write_text(
        """<robot name="nested_xacro" xmlns:xacro="http://www.ros.org/wiki/xacro">
  <xacro:include filename="macros/link_macro.xacro"/>
  <link name="base">
    <inertial>
      <mass value="1.0"/>
      <inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/>
    </inertial>
  </link>
  <xacro:segment name="arm1" len="${arm_len}" mass="${1.5 + 0.5}"/>
  <joint name="j1" type="revolute">
    <parent link="base"/><child link="arm1"/>
    <axis xyz="0 1 0"/><limit lower="-1" upper="1" effort="20" velocity="2"/>
  </joint>
</robot>
""",
        encoding="utf-8",
    )

    model = load_robot(main_xacro, use_xacro_cli=False)
    assert model.links["arm1"].mass == pytest.approx(2.0)
    assert np.allclose(model.links["arm1"].com_local, [0.25, 0.0, 0.0])
    assert model.links["arm1"].visuals[0].size == pytest.approx((0.5, 0.05, 0.05))


def test_mjcf_include_meshdir_fromto_capsule_and_fullinertia(tmp_path: Path) -> None:
    meshes = tmp_path / "assets" / "stl"
    meshes.mkdir(parents=True)
    trimesh.creation.box(extents=(0.12, 0.12, 0.12)).export(meshes / "hub.stl")

    inc_dir = tmp_path / "parts"
    inc_dir.mkdir()
    (inc_dir / "limb.xml").write_text(
        """<mujocoinclude>
  <body name="limb" pos="0 0 0.2">
    <joint name="hip" type="hinge" axis="0 1 0" range="-90 90"/>
    <inertial pos="0.2 0 0" mass="2.0" fullinertia="0.04 0.08 0.09 0.005 -0.002 0.001"/>
    <geom type="capsule" fromto="0 0 0 0.4 0 0" size="0.035"/>
  </body>
</mujocoinclude>
""",
        encoding="utf-8",
    )

    mjcf_main = tmp_path / "creature.xml"
    mjcf_main.write_text(
        """<mujoco model="mjcf_inc_bot">
  <compiler angle="degree" meshdir="assets/stl"/>
  <asset>
    <mesh name="hub_mesh" file="hub.stl"/>
  </asset>
  <worldbody>
    <body name="torso" pos="0 0 0">
      <inertial pos="0 0 0" mass="3.0" diaginertia="0.02 0.02 0.02"/>
      <geom type="mesh" mesh="hub_mesh"/>
      <include file="parts/limb.xml"/>
    </body>
  </worldbody>
</mujoco>
""",
        encoding="utf-8",
    )

    model = load_robot(mjcf_main)
    assert "limb" in model.links
    assert model.links["torso"].visuals[0].mesh_exists is True
    assert model.links["limb"].visuals[0].length == pytest.approx(0.4)
    assert model.links["limb"].visuals[0].radius == pytest.approx(0.035)
    expected_inertia = np.array(
        [
            [0.04, 0.005, -0.002],
            [0.005, 0.08, 0.001],
            [-0.002, 0.001, 0.09],
        ]
    )
    assert np.allclose(model.links["limb"].inertia_local_3x3, expected_inertia)
    assert model.joints["hip"].lower == pytest.approx(-math.pi / 2.0)

    # Verify circular include detection reports ParseError with line number.
    cyc_a = tmp_path / "cyc_a.xml"
    cyc_b = tmp_path / "cyc_b.xml"
    cyc_a.write_text('<mujoco><include file="cyc_b.xml"/><worldbody/></mujoco>', encoding="utf-8")
    cyc_b.write_text('<mujocoinclude><include file="cyc_a.xml"/></mujocoinclude>', encoding="utf-8")
    with pytest.raises(ParseError, match="Circular MJCF"):
        load_robot(cyc_a)


def test_sdf_relative_to_pose_chains_and_missing_meshes(tmp_path: Path) -> None:
    sdf_file = tmp_path / "chain.sdf"
    sdf_file.write_text(
        """<sdf version="1.9">
  <model name="sdf_chain">
    <link name="base">
      <pose>1.0 0 0 0 0 0</pose>
      <inertial><mass>2.0</mass><inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia></inertial>
      <visual name="v0">
        <geometry><mesh><uri>meshes/missing_base.dae</uri></mesh></geometry>
      </visual>
    </link>
    <link name="mid">
      <pose relative_to="base">0 0 0.5 0 0 0</pose>
      <inertial><mass>1.0</mass><inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia></inertial>
    </link>
    <link name="tip">
      <pose relative_to="mid">0.3 0 0 0 0 0</pose>
      <inertial><mass>1.0</mass><inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia></inertial>
    </link>
    <joint name="j1" type="revolute">
      <parent>base</parent><child>mid</child>
      <axis><xyz>0 1 0</xyz><limit><lower>-1</lower><upper>1</upper></limit></axis>
    </joint>
    <joint name="j2" type="fixed">
      <parent>mid</parent><child>tip</child>
    </joint>
  </model>
</sdf>
""",
        encoding="utf-8",
    )
    model = load_robot(sdf_file)
    assert any(w.code == "missing_mesh" for w in model.warnings)
    kin = compute_kinematics(model)
    assert np.allclose(kin.link_transforms["mid"][:3, 3], [0.0, 0.0, 0.5])
    assert np.allclose(kin.link_transforms["tip"][:3, 3], [0.3, 0.0, 0.5])


def test_cycles_orphans_mimic_joints_and_zero_mass_sensor_frames(tmp_path: Path) -> None:
    urdf = tmp_path / "hardening.urdf"
    inertia_ok = '<inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/>'
    urdf.write_text(
        f"""<robot name="edge_arm">
  <link name="base">
    <inertial><mass value="2.0"/>{inertia_ok}</inertial>
  </link>
  <link name="master_finger">
    <inertial><mass value="0.5"/>{inertia_ok}</inertial>
  </link>
  <link name="follower_finger">
    <inertial><mass value="0.5"/>{inertia_ok}</inertial>
  </link>
  <link name="imu_sensor_frame">
    <inertial>
      <mass value="0.0"/>
      <inertia ixx="0" iyy="0" izz="0" ixy="0" ixz="0" iyz="0"/>
    </inertial>
  </link>
  <link name="orphan_link">
    <inertial><mass value="0.5"/>{inertia_ok}</inertial>
  </link>
  <joint name="master_j" type="prismatic">
    <parent link="base"/><child link="master_finger"/>
    <origin xyz="0 0.02 0.1"/><axis xyz="0 1 0"/>
    <limit lower="0" upper="0.05" effort="20" velocity="1"/>
  </joint>
  <joint name="follower_j" type="prismatic">
    <parent link="base"/><child link="follower_finger"/>
    <origin xyz="0 -0.02 0.1"/><axis xyz="0 1 0"/>
    <limit lower="-0.05" upper="0" effort="20" velocity="1"/>
    <mimic joint="master_j" multiplier="-1.0" offset="0.0"/>
  </joint>
  <joint name="imu_fixed" type="fixed">
    <parent link="base"/><child link="imu_sensor_frame"/>
    <origin xyz="0 0 0.12"/>
  </joint>
  <joint name="loop_j" type="fixed">
    <parent link="follower_finger"/><child link="master_finger"/>
  </joint>
</robot>
""",
        encoding="utf-8",
    )

    model = load_robot(urdf)
    kin = compute_kinematics(model, joint_positions={"master_j": 0.03})

    # master_j (+0.03 y) and mimic follower_j (-0.03 y) -> 1 independent DOF.
    assert kin.dof_count == 1
    assert kin.link_transforms["master_finger"][1, 3] == pytest.approx(0.05)
    assert kin.link_transforms["follower_finger"][1, 3] == pytest.approx(-0.05)
    assert "orphan_link" in kin.unreachable_links
    assert "loop_j" in kin.cycle_joints

    regs = validate_model(model, kinematics=kin)
    codes = {r.code for r in regs}
    assert "orphan_link" in codes
    assert "kinematic_cycle" in codes
    # Zero-mass fixed sensor frame must NOT trigger zero_mass_moving_link or bad inertia.
    assert "zero_mass_moving_link" not in codes
    assert "non_positive_definite_inertia" not in codes
    assert not any(r.target == "imu_sensor_frame" and r.severity == Severity.ERROR for r in regs)


def test_four_way_cross_format_equivalence_zero_diff() -> None:
    urdf = load_robot(FIXTURES / "arm_v1.urdf")
    xacro = load_robot(FIXTURES / "arm_v1.urdf.xacro")
    mjcf = load_robot(FIXTURES / "arm_v1.xml")
    sdf = load_robot(FIXTURES / "arm_v1.sdf")
    usda = load_robot(FIXTURES / "arm_v1.usda")

    for cand in (xacro, mjcf, sdf, usda):
        report = diff_models(urdf, cand, joint_positions={"elbow_joint": 0.5, "wrist_joint": -0.3})
        assert report.mass_delta_kg == pytest.approx(0.0, abs=1e-9)
        assert report.com_shift_mm == pytest.approx(0.0, abs=1e-6)
        assert report.reach_delta_mm == pytest.approx(0.0, abs=1e-6)
        assert np.allclose(report.inertia_total_delta, 0.0, atol=1e-9)
        assert report.dof_delta == 0
        for gd in report.gravity_diffs:
            assert (gd.torque_delta or 0.0) == pytest.approx(0.0, abs=1e-6)


def test_six_dof_arm_example_parity_and_v2_upgrade() -> None:
    ex_dir = FIXTURES.parent.parent / "examples" / "six_dof_arm"
    v1_urdf = load_robot(ex_dir / "v1.urdf")
    v1_mjcf = load_robot(ex_dir / "v1.xml")
    v1_sdf = load_robot(ex_dir / "v1.sdf")
    v1_usda = load_robot(ex_dir / "v1.usda")
    v2_urdf = load_robot(ex_dir / "v2.urdf")

    for cand in (v1_mjcf, v1_sdf, v1_usda):
        parity = diff_models(v1_urdf, cand)
        assert parity.mass_delta_kg == pytest.approx(0.0, abs=1e-12)
        assert parity.com_shift_mm == pytest.approx(0.0, abs=1e-8)
        assert parity.reach_delta_mm == pytest.approx(0.0, abs=1e-8)
        assert np.allclose(parity.inertia_total_delta, 0.0, atol=1e-12)

    upgrade = diff_models(v1_urdf, v2_urdf)
    assert upgrade.dof_old == 6
    assert upgrade.dof_new == 6
    assert not upgrade.has_errors

