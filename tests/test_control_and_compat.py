"""Tests for ros2_control/transmission diffing and cross-release format compatibility."""

from __future__ import annotations

import json
from pathlib import Path

import pytest
import trimesh
from typer.testing import CliRunner

from robotdiff.cli import app
from robotdiff.diff_engine import Severity, audit_model, diff_models
from robotdiff.exceptions import XacroExpansionError
from robotdiff.formatters import format_json, format_markdown, format_sarif, format_terminal
from robotdiff.models import JointType
from robotdiff.parsers.loader import load_robot
from robotdiff.parsers.mjcf_parser import parse_mjcf_string
from robotdiff.parsers.sdf_parser import parse_sdf_string
from robotdiff.parsers.urdf_parser import parse_urdf_string

FIXTURES = Path(__file__).parent / "fixtures"
runner = CliRunner()


def _arm_links_joints_xml() -> str:
    return """\
  <link name="base_link">
    <inertial>
      <mass value="2.0"/>
      <inertia ixx="0.02" ixy="0" ixz="0" iyy="0.02" iyz="0" izz="0.02"/>
    </inertial>
    <visual><geometry><box size="0.2 0.2 0.2"/></geometry></visual>
  </link>
  <link name="arm_link">
    <inertial>
      <mass value="1.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
    <visual><origin xyz="0.2 0 0"/><geometry><box size="0.4 0.1 0.1"/></geometry></visual>
  </link>
  <link name="wrist_link">
    <inertial>
      <mass value="0.5"/>
      <inertia ixx="0.005" ixy="0" ixz="0" iyy="0.005" iyz="0" izz="0.005"/>
    </inertial>
    <visual><origin xyz="0.1 0 0"/><geometry><box size="0.2 0.08 0.08"/></geometry></visual>
  </link>
  <joint name="shoulder_joint" type="revolute">
    <parent link="base_link"/>
    <child link="arm_link"/>
    <origin xyz="0 0 0.1"/>
    <axis xyz="0 1 0"/>
    <limit lower="-1.57" upper="1.57" effort="50.0" velocity="2.0"/>
  </joint>
  <joint name="wrist_joint" type="revolute">
    <parent link="arm_link"/>
    <child link="wrist_link"/>
    <origin xyz="0.4 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-1.57" upper="1.57" effort="20.0" velocity="3.0"/>
  </joint>"""


def _ros2_control_urdf_v1() -> str:
    return f"""\
<robot name="ctrl_arm">
{_arm_links_joints_xml()}
  <ros2_control name="ArmHardware" type="system">
    <hardware>
      <plugin>mock_components/GenericSystem</plugin>
      <param name="baud_rate">115200</param>
    </hardware>
    <joint name="shoulder_joint">
      <command_interface name="position">
        <param name="min">-1.57</param>
        <param name="max">1.57</param>
      </command_interface>
      <command_interface name="velocity"/>
      <state_interface name="position">
        <param name="initial_value">0.1</param>
      </state_interface>
      <state_interface name="velocity"/>
    </joint>
    <joint name="wrist_joint">
      <command_interface name="position"/>
      <state_interface name="position"/>
    </joint>
    <sensor name="ft_sensor">
      <state_interface name="force.x"/>
      <state_interface name="torque.z"/>
      <param name="frame_id">wrist_link</param>
    </sensor>
  </ros2_control>
</robot>
"""


def _ros2_control_urdf_v2() -> str:
    return f"""\
<robot name="ctrl_arm">
{_arm_links_joints_xml()}
  <ros2_control name="ArmHardware" type="system">
    <hardware>
      <plugin>ethercat_driver/EthercatDriver</plugin>
      <param name="baud_rate">1000000</param>
    </hardware>
    <joint name="shoulder_joint">
      <command_interface name="position">
        <param name="min">-1.57</param>
        <param name="max">1.57</param>
      </command_interface>
      <state_interface name="position">
        <param name="initial_value">0.25</param>
      </state_interface>
      <state_interface name="velocity"/>
    </joint>
    <joint name="wrist_joint">
      <param name="mimic">shoulder_joint</param>
      <param name="multiplier">2.0</param>
      <command_interface name="position"/>
      <state_interface name="position"/>
    </joint>
    <sensor name="ft_sensor">
      <state_interface name="force.x"/>
      <state_interface name="torque.z"/>
      <param name="frame_id">wrist_link</param>
    </sensor>
  </ros2_control>
  <ros2_control name="BrokenActuator" type="actuator">
    <hardware>
      <plugin>custom_hw/GripperActuator</plugin>
    </hardware>
    <joint name="ghost_joint">
      <command_interface name="position"/>
      <state_interface name="position"/>
    </joint>
  </ros2_control>
</robot>
"""


def test_ros2_control_parsing_diffing_regressions_and_formatters(tmp_path: Path) -> None:
    p1 = tmp_path / "arm_ctrl_v1.urdf"
    p2 = tmp_path / "arm_ctrl_v2.urdf"
    p1.write_text(_ros2_control_urdf_v1(), encoding="utf-8")
    p2.write_text(_ros2_control_urdf_v2(), encoding="utf-8")

    m1 = load_robot(p1)
    m2 = load_robot(p2)

    assert len(m1.ros2_controls) == 1
    rc1 = m1.ros2_controls[0]
    assert rc1.name == "ArmHardware"
    assert rc1.control_type == "system"
    assert rc1.hardware_plugin == "mock_components/GenericSystem"
    assert rc1.hardware_params == {"baud_rate": "115200"}
    assert len(rc1.joints) == 2
    sh_ctrl = rc1.joints["shoulder_joint"]
    assert sh_ctrl.command_interfaces == ["position", "velocity"]
    assert sh_ctrl.state_interfaces == ["position", "velocity"]
    assert sh_ctrl.initial_values["position"] == pytest.approx(0.1)
    assert rc1.sensors["ft_sensor"].name == "ft_sensor"
    assert rc1.sensors["ft_sensor"].state_interfaces == ["force.x", "torque.z"]

    rc2_wrist = m2.ros2_controls[0].joints["wrist_joint"]
    assert rc2_wrist.mimic_joint == "shoulder_joint"
    assert rc2_wrist.mimic_multiplier == pytest.approx(2.0)

    report = diff_models(m1, m2)
    assert report.control_diff is not None
    assert report.control_diff.has_controls

    by_code = {r.code: r for r in report.regressions}
    assert "control_joint_not_found" in by_code
    assert by_code["control_joint_not_found"].severity == Severity.ERROR
    assert by_code["control_joint_not_found"].target == "ghost_joint"
    assert by_code["control_joint_not_found"].source_line is not None

    assert "control_interface_removed" in by_code
    assert by_code["control_interface_removed"].severity == Severity.WARNING
    assert "velocity" in by_code["control_interface_removed"].message

    assert "hardware_plugin_changed" in by_code
    assert by_code["hardware_plugin_changed"].severity == Severity.WARNING
    assert "EthercatDriver" in by_code["hardware_plugin_changed"].message

    term_out = format_terminal(report)
    assert "Control Interfaces" in term_out
    assert "ArmHardware" in term_out
    assert "BrokenActuator" in term_out

    md_out = format_markdown(report)
    assert "### Control Interfaces" in md_out
    assert "`ArmHardware`" in md_out

    json_payload = json.loads(format_json(report))
    assert "control_interfaces" in json_payload
    assert len(json_payload["control_interfaces"]["ros2_controls"]) == 2
    assert json_payload["control_interfaces"]["ros2_controls"][0]["joints"][0][
        "removed_command_interfaces"
    ] == ["velocity"]

    sarif_doc = json.loads(
        format_sarif(report, artifact_uri="arm_ctrl_v2.urdf", repo_root=tmp_path)
    )
    run = sarif_doc["runs"][0]
    rule_ids = {r["id"] for r in run["tool"]["driver"]["rules"]}
    assert {
        "control_joint_not_found",
        "control_interface_removed",
        "hardware_plugin_changed",
    }.issubset(rule_ids)
    assert "controlInterfaces" in run["properties"]

    audit_rep = audit_model(m1)
    audit_json = json.loads(format_json(audit_rep))
    assert "control_interfaces" in audit_json
    assert "Control Interfaces" in format_markdown(audit_rep)

    # Models without control tags keep terminal/markdown/JSON/SARIF uncluttered.
    plain_diff = diff_models(
        load_robot(FIXTURES / "arm_v1.urdf"),
        load_robot(FIXTURES / "arm_v2.urdf"),
    )
    assert "Control Interfaces" not in format_terminal(plain_diff)
    assert "Control Interfaces" not in format_markdown(plain_diff)
    assert "control_interfaces" not in json.loads(format_json(plain_diff))
    plain_sarif = json.loads(format_sarif(plain_diff))
    assert "controlInterfaces" not in plain_sarif["runs"][0].get("properties", {})

    cli_res = runner.invoke(app, [str(p1), str(p2), "--fail-on-regression"])
    assert cli_res.exit_code == 1


def test_ros1_transmission_parsing_diffing_and_regressions() -> None:
    tr_v1 = """\
<robot name="legacy_arm">
  <link name="base_link">
    <inertial>
      <mass value="1.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
  </link>
  <link name="arm_link">
    <inertial>
      <mass value="1.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
  </link>
  <joint name="arm_joint" type="revolute">
    <parent link="base_link"/>
    <child link="arm_link"/>
    <origin xyz="0 0 0.1"/>
    <axis xyz="0 1 0"/>
    <limit lower="-1.5" upper="1.5" effort="10.0" velocity="1.0"/>
  </joint>
  <transmission name="arm_trans">
    <type>transmission_interface/SimpleTransmission</type>
    <joint name="arm_joint">
      <hardwareInterface>hardware_interface/EffortJointInterface</hardwareInterface>
    </joint>
    <actuator name="arm_motor">
      <hardwareInterface>hardware_interface/EffortJointInterface</hardwareInterface>
      <mechanicalReduction>50</mechanicalReduction>
    </actuator>
  </transmission>
</robot>
"""
    tr_v2 = tr_v1.replace(
        "<mechanicalReduction>50</mechanicalReduction>",
        "<mechanicalReduction>80</mechanicalReduction>",
    ).replace(
        "<hardwareInterface>hardware_interface/EffortJointInterface</hardwareInterface>",
        "<hardwareInterface>hardware_interface/PositionJointInterface</hardwareInterface>",
        1,
    )
    tr_v2 = tr_v2.replace(
        "</robot>",
        """  <transmission name="stale_trans">
    <type>transmission_interface/SimpleTransmission</type>
    <joint name="missing_joint">
      <hardwareInterface>hardware_interface/PositionJointInterface</hardwareInterface>
    </joint>
    <actuator name="stale_motor">
      <mechanicalReduction>12</mechanicalReduction>
    </actuator>
  </transmission>
</robot>""",
    )

    m1 = parse_urdf_string(tr_v1)
    m2 = parse_urdf_string(tr_v2)

    assert len(m1.transmissions) == 1
    assert m1.transmissions[0].name == "arm_trans"
    assert m1.transmissions[0].transmission_type == "transmission_interface/SimpleTransmission"
    assert m1.transmissions[0].mechanical_reduction == pytest.approx(50.0)
    assert m1.transmissions[0].joint_names == ["arm_joint"]
    assert m1.transmissions[0].actuator_names == ["arm_motor"]

    report = diff_models(m1, m2)
    codes = {r.code: r for r in report.regressions}
    assert codes["control_joint_not_found"].severity == Severity.ERROR
    assert codes["control_joint_not_found"].target == "missing_joint"
    assert codes["hardware_plugin_changed"].severity == Severity.WARNING
    assert codes["control_interface_removed"].severity == Severity.WARNING

    payload = json.loads(format_json(report))
    tr_diffs = payload["control_interfaces"]["transmissions"]
    assert tr_diffs[0]["mechanical_reduction_old"] == pytest.approx(50.0)
    assert tr_diffs[0]["mechanical_reduction_new"] == pytest.approx(80.0)
    assert "### Control Interfaces" in format_markdown(report)


def test_xacro_ros1_find_ros2_find_pkg_share_and_legacy_tags(tmp_path: Path) -> None:
    pkg_dir = tmp_path / "my_bot_description"
    (pkg_dir / "meshes").mkdir(parents=True)
    (pkg_dir / "urdf").mkdir(parents=True)
    (pkg_dir / "package.xml").write_text(
        "<package format='3'><name>my_bot_description</name></package>",
        encoding="utf-8",
    )
    mesh = trimesh.creation.box(extents=(0.2, 0.2, 0.2))
    mesh.export(pkg_dir / "meshes" / "base.stl")

    (pkg_dir / "urdf" / "common.xacro").write_text(
        """\
<robot xmlns:xacro="http://www.ros.org/wiki/xacro">
  <property name="base_mass" value="3.5"/>
  <macro name="body_part" params="link_name mass:=^ *origin">
    <link name="${link_name}">
      <inertial>
        <insert_block name="origin"/>
        <mass value="${mass}"/>
        <inertia ixx="0.02" ixy="0" ixz="0" iyy="0.02" iyz="0" izz="0.02"/>
      </inertial>
      <visual>
        <geometry>
          <mesh filename="file://$(find-pkg-share my_bot_description)/meshes/base.stl"/>
        </geometry>
      </visual>
    </link>
  </macro>
</robot>
""",
        encoding="utf-8",
    )

    main_xacro = pkg_dir / "urdf" / "robot.urdf.xacro"
    main_xacro.write_text(
        """\
<robot name="compat_bot" xmlns:xacro="http://www.ros.org/wiki/xacro">
  <xacro:arg name="prefix" default="left_"/>
  <xacro:include filename="$(find my_bot_description)/urdf/common.xacro"/>
  <body_part link_name="$(arg prefix)base" mass="${base_mass}">
    <origin xyz="0 0 0" rpy="0 0 0"/>
  </body_part>
</robot>
""",
        encoding="utf-8",
    )

    model = load_robot(main_xacro, use_xacro_cli=False)
    assert "left_base" in model.links
    link = model.links["left_base"]
    assert link.mass == pytest.approx(3.5)
    assert link.visuals[0].mesh_exists is True
    assert [w for w in model.warnings if w.code != "xacro_fallback"] == []


def test_sdf_14_to_111_cross_release_compat(tmp_path: Path) -> None:
    model_dir = tmp_path / "models" / "custom_sub"
    (model_dir / "meshes").mkdir(parents=True)
    (model_dir / "model.config").write_text(
        "<model><name>custom_sub</name><sdf version='1.8'>model.sdf</sdf></model>",
        encoding="utf-8",
    )
    trimesh.creation.box(extents=(0.1, 0.1, 0.1)).export(model_dir / "meshes" / "part.stl")
    (model_dir / "model.sdf").write_text(
        """\
<sdf version="1.8">
  <model name="custom_sub">
    <link name="sub_link">
      <inertial><mass>0.8</mass><inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia></inertial>
      <visual name="sub_vis">
        <geometry><mesh><uri>model://custom_sub/meshes/part.stl</uri></mesh></geometry>
      </visual>
    </link>
  </model>
</sdf>
""",
        encoding="utf-8",
    )

    sdf_14 = """\
<sdf version="1.4">
  <model name="classic_bot">
    <link name="base_link">
      <inertial><mass>2.0</mass><inertia><ixx>0.02</ixx><iyy>0.02</iyy><izz>0.02</izz></inertia></inertial>
    </link>
    <link name="child_link">
      <pose>0 0 0.2 0 0 1.5707963267948966</pose>
      <inertial><mass>1.0</mass><inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia></inertial>
    </link>
    <joint name="j1" type="revolute">
      <parent>base_link</parent>
      <child>child_link</child>
      <axis>
        <xyz>1 0 0</xyz>
        <use_parent_model_frame>1</use_parent_model_frame>
      </axis>
    </joint>
  </model>
</sdf>
"""
    sdf_110 = """\
<sdf version="1.10">
  <model name="modern_bot">
    <frame name="mount_frame" attached_to="base_link">
      <pose>0 0 0.2 0 0 0</pose>
    </frame>
    <link name="base_link">
      <inertial><mass>2.0</mass><inertia><ixx>0.02</ixx><iyy>0.02</iyy><izz>0.02</izz></inertia></inertial>
      <visual name="ground">
        <geometry><plane><normal>0 0 1</normal><size>1 1</size></plane></geometry>
      </visual>
      <visual name="hull">
        <geometry><ellipsoid><radii>0.1 0.2 0.3</radii></ellipsoid></geometry>
      </visual>
    </link>
    <link name="child_link">
      <pose relative_to="mount_frame">0 0 0 0 0 1.5707963267948966</pose>
      <inertial><mass>1.0</mass><inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia></inertial>
    </link>
    <joint name="j1" type="revolute">
      <parent>base_link</parent>
      <child>child_link</child>
      <axis>
        <xyz expressed_in="__model__">1 0 0</xyz>
      </axis>
    </joint>
    <include>
      <uri>model://custom_sub</uri>
      <name>attached</name>
      <pose relative_to="base_link">0 0 0.3 0 0 0</pose>
    </include>
    <include>
      <uri>model://missing_external_prop</uri>
      <name>ext_prop</name>
    </include>
    <joint name="attach_ext" type="fixed">
      <parent>base_link</parent>
      <child>ext_prop</child>
    </joint>
  </model>
</sdf>
"""
    world_file = tmp_path / "scene.sdf"
    world_file.write_text(sdf_110, encoding="utf-8")

    m_14 = parse_sdf_string(sdf_14)
    m_110 = load_robot(world_file)

    # Child rotated +90 deg about Z: model-frame axis (1, 0, 0) equals child-frame (0, -1, 0)
    assert m_14.joints["j1"].axis == pytest.approx([0.0, -1.0, 0.0], abs=1e-6)
    assert m_110.joints["j1"].axis == pytest.approx([0.0, -1.0, 0.0], abs=1e-6)
    assert "attached::sub_link" in m_110.links
    assert m_110.links["attached::sub_link"].visuals[0].mesh_exists is True
    assert "ext_prop" in m_110.links
    warning_codes = {w.code for w in m_110.warnings}
    assert "skipped_plane_geom" in warning_codes
    assert "unresolved_sdf_include" in warning_codes


def test_mujoco_2x_and_3x_cross_release_compat(tmp_path: Path) -> None:
    assets_dir = tmp_path / "assets"
    assets_dir.mkdir(parents=True)
    trimesh.creation.box(extents=(0.15, 0.15, 0.15)).export(assets_dir / "block.stl")

    mjcf_2x = """\
<mujoco model="mj2_bot">
  <compiler angle="radian" autolimits="false" coordinate="local"/>
  <worldbody>
    <body name="base">
      <geom type="box" size="0.1 0.1 0.1" mass="1.0"/>
      <body name="arm" pos="0 0 0.2">
        <joint name="unbounded_despite_range" type="hinge" axis="0 1 0" range="-1.0 1.0"/>
        <joint name="auto_limited" type="hinge" axis="0 1 0" limited="auto" range="-0.5 0.5"/>
        <geom type="box" size="0.05 0.05 0.2" mass="1.0"/>
      </body>
    </body>
  </worldbody>
</mujoco>
"""
    m2 = parse_mjcf_string(mjcf_2x)
    assert m2.joints["unbounded_despite_range"].joint_type == JointType.CONTINUOUS
    assert m2.joints["auto_limited"].joint_type == JointType.REVOLUTE
    assert m2.joints["auto_limited"].lower == pytest.approx(-0.5)

    mjcf_3x_path = tmp_path / "mj3_bot.xml"
    mjcf_3x_path.write_text(
        """\
<mujoco model="mj3_bot">
  <compiler angle="radian" assetdir="assets" autolimits="true"/>
  <default class="root_def">
    <site size="0.02"/>
    <camera fovy="65"/>
    <default class="child_def">
      <geom rgba="0.2 0.4 0.8 1.0"/>
    </default>
  </default>
  <asset>
    <mesh name="file_mesh" file="block.stl"/>
    <mesh name="inline_tet" vertex="0 0 0 0.2 0 0 0 0.2 0 0 0 0.2" face="0 1 2 0 1 3 1 2 3 0 2 3"/>
  </asset>
  <tendon>
    <spatial name="cable_tendon">
      <site site="tip_site"/>
    </spatial>
  </tendon>
  <worldbody>
    <flexcomp name="soft_patch" type="grid" count="2 2 1"/>
    <body name="base">
      <geom type="mesh" mesh="file_mesh" mass="1.0"/>
      <geom type="flex"/>
      <geom type="sdf" mesh="file_mesh"/>
      <body pos="0.1 0 0" childclass="child_def">
        <joint name="j_auto" type="hinge" axis="0 0 1" range="-1.2 1.2"/>
        <geom type="mesh" mesh="inline_tet" mass="0.5"/>
        <site name="tip_site" pos="0.05 0 0"/>
        <camera name="wrist_cam" fromto="0 0 0 0 0 0.1"/>
      </body>
    </body>
  </worldbody>
</mujoco>
""",
        encoding="utf-8",
    )

    m3 = load_robot(mjcf_3x_path)
    assert "base_body_0" in m3.links
    assert m3.joints["j_auto"].joint_type == JointType.REVOLUTE
    assert m3.joints["j_auto"].upper == pytest.approx(1.2)
    assert m3.links["base"].visuals[0].mesh_exists is True
    inline_geom = m3.links["base_body_0"].visuals[0]
    assert inline_geom.mesh_exists is True
    assert inline_geom.mesh_vertices is not None
    assert inline_geom.mesh_faces is not None
    assert inline_geom.material_rgba == pytest.approx((0.2, 0.4, 0.8, 1.0))
    assert len(m3.sensors) == 2
    assert {w.code for w in m3.warnings} >= {"skipped_flex_geom", "skipped_sdf_geom"}


def test_urdf_scalar_scale_implicit_world_and_unnamed_actuator() -> None:
    urdf_xml = """\
<robot name="compat_bot">
  <link name="base_link">
    <inertial>
      <mass value="1.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
    <visual>
      <geometry><mesh filename="meshes/frame.stl" scale=".00254"/></geometry>
    </visual>
  </link>
  <joint name="world_to_base" type="fixed">
    <parent link="world"/>
    <child link="base_link"/>
  </joint>
  <transmission name="HipTransmission">
    <joint name="world_to_base"/>
    <actuator>
      <mechanicalReduction>25</mechanicalReduction>
    </actuator>
  </transmission>
</robot>
"""
    model = parse_urdf_string(urdf_xml)
    assert "world" in model.links
    assert model.links["world"].mass == 0.0
    assert model.links["base_link"].visuals[0].scale == pytest.approx((0.00254, 0.00254, 0.00254))
    assert model.transmissions[0].actuator_names == ["HipTransmission_actuator"]
    assert model.transmissions[0].mechanical_reduction == pytest.approx(25.0)


def test_xacro_nested_insert_block_forwarding_and_root_arg_order(tmp_path: Path) -> None:
    xacro_path = tmp_path / "nested_blocks.urdf.xacro"
    xacro_path.write_text(
        """\
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="$(arg bot_name)">
  <xacro:arg name="bot_name" default="resolved_bot"/>
  <xacro:macro name="inner" params="link_name *origin">
    <link name="${link_name}"/>
    <joint name="j_${link_name}" type="fixed">
      <xacro:insert_block name="origin"/>
      <parent link="base_link"/>
      <child link="${link_name}"/>
    </joint>
  </xacro:macro>
  <xacro:macro name="outer" params="link_name *origin">
    <xacro:inner link_name="${link_name}">
      <xacro:insert_block name="origin"/>
    </xacro:inner>
  </xacro:macro>
  <link name="base_link"/>
  <xacro:outer link_name="tip_link">
    <origin xyz="0.1 0.2 0.3" rpy="0 0 0"/>
  </xacro:outer>
</robot>
""",
        encoding="utf-8",
    )
    model = load_robot(xacro_path, use_xacro_cli=False)
    assert model.name == "resolved_bot"
    assert model.joints["j_tip_link"].origin_xyz == pytest.approx([0.1, 0.2, 0.3])


def test_xacro_yaml_dict_attribute_access(tmp_path: Path) -> None:
    cfg_path = tmp_path / "inertials.yaml"
    cfg_path.write_text(
        "link0:\n  mass: 2.5\n  origin:\n    xyz: '0.1 0.2 0.3'\n",
        encoding="utf-8",
    )
    xacro_path = tmp_path / "attr_bot.urdf.xacro"
    xacro_path.write_text(
        f"""\
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="attr_bot">
  <xacro:arg name="no_prefix" default="false"/>
  <xacro:property name="cfg" value="${{xacro.load_yaml('{cfg_path.as_posix()}')}}"/>
  <xacro:property name="names" value="${{['zero', 'prefixed']}}"/>
  <xacro:property name="no_prefix_prop" value="$(arg no_prefix)"/>
  <xacro:property name="link_id" value="${{'raw' if no_prefix_prop else names[1:][0]}}"/>
  <link name="${{link_id}}_base_link">
    <inertial>
      <origin xyz="${{cfg.link0.origin.xyz}}" rpy="0 0 0"/>
      <mass value="${{cfg.link0.mass}}"/>
      <inertia ixx="0.1" ixy="0" ixz="0" iyy="0.1" iyz="0" izz="0.1"/>
    </inertial>
  </link>
</robot>
""",
        encoding="utf-8",
    )
    model = load_robot(xacro_path, use_xacro_cli=False)
    assert "prefixed_base_link" in model.links
    assert model.links["prefixed_base_link"].mass == pytest.approx(2.5)
    assert model.links["prefixed_base_link"].com_local == pytest.approx([0.1, 0.2, 0.3])

    unsafe_path = tmp_path / "unsafe_attr.urdf.xacro"
    unsafe_path.write_text(
        f"""\
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="unsafe_bot">
  <xacro:property name="cfg" value="${{xacro.load_yaml('{cfg_path.as_posix()}')}}"/>
  <link name="base_link" extra="${{cfg.__class__}}"/>
</robot>
""",
        encoding="utf-8",
    )
    with pytest.raises(XacroExpansionError, match="Forbidden attribute"):
        load_robot(unsafe_path, use_xacro_cli=False)
