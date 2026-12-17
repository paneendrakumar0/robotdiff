"""Tests for URDF, Xacro, MJCF parsers and format auto-detection."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest
import trimesh

from robotdiff.exceptions import ParseError, UnsupportedFormatError, XacroExpansionError
from robotdiff.models import GeometryKind, JointType, SourceFormat
from robotdiff.parsers import (
    detect_format,
    load_robot,
    parse_mjcf_string,
    parse_urdf_string,
    parse_xacro,
)

FIXTURES = Path(__file__).parent / "fixtures"


def test_format_auto_detection() -> None:
    assert detect_format(FIXTURES / "arm_v1.urdf") == SourceFormat.URDF
    assert detect_format(FIXTURES / "arm_v1.xml") == SourceFormat.MJCF
    assert detect_format(FIXTURES / "arm_v1.urdf.xacro") == SourceFormat.XACRO


def test_detect_format_rejects_unknown_root(tmp_path: Path) -> None:
    bad = tmp_path / "weird.xml"
    bad.write_text("<something><child/></something>", encoding="utf-8")
    with pytest.raises(UnsupportedFormatError) as exc_info:
        load_robot(bad)
    assert "weird.xml:1" in str(exc_info.value)


def test_urdf_parse_errors_include_line_numbers(tmp_path: Path) -> None:
    bad_urdf = tmp_path / "broken.urdf"
    bad_urdf.write_text(
        "<robot name='broken'>\n"
        "  <link name='base'>\n"
        "    <inertial>\n"
        "      <mass value='not_a_float'/>\n"
        "    </inertial>\n"
        "  </link>\n"
        "</robot>\n",
        encoding="utf-8",
    )
    with pytest.raises(ParseError) as exc_info:
        load_robot(bad_urdf)
    assert exc_info.value.line == 4
    assert "broken.urdf:4" in str(exc_info.value)


def test_urdf_inertial_rpy_rotates_inertia_tensor() -> None:
    # 90 deg rotation around Z swaps Ixx and Iyy in link frame
    urdf = f"""
    <robot name="rot_inertia">
      <link name="base">
        <inertial>
          <origin xyz="0 0 0" rpy="0 0 {math.pi / 2.0}"/>
          <mass value="2.0"/>
          <inertia ixx="1.0" ixy="0.0" ixz="0.0" iyy="4.0" iyz="0.0" izz="4.5"/>
        </inertial>
      </link>
    </robot>
    """
    model = parse_urdf_string(urdf)
    inertia = model.links["base"].inertia_local_3x3
    expected = np.diag([4.0, 1.0, 4.5])
    assert np.allclose(inertia, expected, atol=1e-9)


def test_urdf_mesh_resolution_and_missing_package_warning(tmp_path: Path) -> None:
    pkg_dir = tmp_path / "my_robot_pkg"
    urdf_dir = pkg_dir / "urdf"
    mesh_dir = pkg_dir / "meshes"
    urdf_dir.mkdir(parents=True)
    mesh_dir.mkdir(parents=True)

    mesh_file = mesh_dir / "part.stl"
    trimesh.creation.box(extents=(0.2, 0.2, 0.2)).export(mesh_file)

    urdf_file = urdf_dir / "robot.urdf"
    urdf_file.write_text(
        """<?xml version="1.0"?>
<robot name="mesh_test">
  <link name="base_link">
    <visual>
      <geometry>
        <mesh filename="package://my_robot_pkg/meshes/part.stl" scale="1 2 1"/>
      </geometry>
    </visual>
    <collision>
      <geometry>
        <mesh filename="package://missing_ros_pkg/meshes/ghost.stl"/>
      </geometry>
    </collision>
  </link>
</robot>
""",
        encoding="utf-8",
    )

    model = load_robot(urdf_file)
    base = model.links["base_link"]
    assert base.visuals[0].kind == GeometryKind.MESH
    assert base.visuals[0].mesh_exists is True
    assert Path(base.visuals[0].mesh_path or "") == mesh_file.resolve()
    assert base.visuals[0].scale == (1.0, 2.0, 1.0)

    assert base.collisions[0].mesh_exists is False
    assert base.collisions[0].mesh_path == "package://missing_ros_pkg/meshes/ghost.stl"
    assert any(w.code == "missing_mesh" for w in model.warnings)


def test_xacro_fallback_matches_urdf() -> None:
    urdf_model = load_robot(FIXTURES / "arm_v1.urdf")
    xacro_fallback = parse_xacro(FIXTURES / "arm_v1.urdf.xacro", use_cli=False)

    assert xacro_fallback.source_format == SourceFormat.XACRO
    assert list(xacro_fallback.links) == list(urdf_model.links)
    assert list(xacro_fallback.joints) == list(urdf_model.joints)
    for lname in urdf_model.links:
        ul = urdf_model.links[lname]
        xl = xacro_fallback.links[lname]
        assert math.isclose(ul.mass, xl.mass, rel_tol=1e-9)
        assert np.allclose(ul.com_local, xl.com_local, atol=1e-9)
        assert np.allclose(ul.inertia_local_3x3, xl.inertia_local_3x3, atol=1e-9)
    for jname in urdf_model.joints:
        uj = urdf_model.joints[jname]
        xj = xacro_fallback.joints[jname]
        assert uj.joint_type == xj.joint_type
        assert np.allclose(uj.origin_xyz, xj.origin_xyz, atol=1e-9)


def test_xacro_fallback_conditionals_includes_and_blocks(tmp_path: Path) -> None:
    inc_file = tmp_path / "macros.xacro"
    inc_file.write_text(
        """<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro">
  <xacro:macro name="make_link" params="name mass:=2.0 *geom_block">
    <link name="${name}">
      <inertial>
        <mass value="${mass}"/>
        <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
      </inertial>
      <visual>
        <xacro:insert_block name="geom_block"/>
      </visual>
    </link>
  </xacro:macro>
</robot>
""",
        encoding="utf-8",
    )
    main_file = tmp_path / "robot.xacro"
    main_file.write_text(
        """<?xml version="1.0"?>
<robot name="inc_bot" xmlns:xacro="http://www.ros.org/wiki/xacro">
  <xacro:include filename="macros.xacro"/>
  <xacro:property name="add_tip" value="true"/>
  <xacro:make_link name="base_link">
    <geometry><box size="0.2 0.2 0.1"/></geometry>
  </xacro:make_link>
  <xacro:if value="${add_tip}">
    <xacro:make_link name="tip_link" mass="1.5">
      <geometry><sphere radius="0.05"/></geometry>
    </xacro:make_link>
    <joint name="base_to_tip" type="fixed">
      <parent link="base_link"/>
      <child link="tip_link"/>
      <origin xyz="0 0 0.2"/>
    </joint>
  </xacro:if>
  <xacro:unless value="${add_tip}">
    <link name="unused_link"/>
  </xacro:unless>
</robot>
""",
        encoding="utf-8",
    )

    model = parse_xacro(main_file, use_cli=False)
    assert list(model.links) == ["base_link", "tip_link"]
    assert "unused_link" not in model.links
    assert model.links["base_link"].mass == 2.0
    assert model.links["tip_link"].mass == 1.5
    assert model.links["tip_link"].visuals[0].kind == GeometryKind.SPHERE


def test_xacro_undefined_property_raises_with_line_number(tmp_path: Path) -> None:
    bad_xacro = tmp_path / "bad.xacro"
    bad_xacro.write_text(
        "<robot name='x' xmlns:xacro='http://www.ros.org/wiki/xacro'>\n"
        "  <link name='a'><inertial><mass value='${missing_var}'/></inertial></link>\n"
        "</robot>\n",
        encoding="utf-8",
    )
    with pytest.raises(XacroExpansionError) as exc_info:
        parse_xacro(bad_xacro, use_cli=False)
    assert exc_info.value.line == 2


def test_mjcf_features_degrees_defaults_fromto_and_fullinertia(tmp_path: Path) -> None:
    mesh_dir = tmp_path / "assets"
    mesh_dir.mkdir()
    mesh_path = mesh_dir / "tip.stl"
    trimesh.creation.box(extents=(0.1, 0.1, 0.1)).export(mesh_path)

    mjcf_file = tmp_path / "robot.xml"
    mjcf_file.write_text(
        """<mujoco model="mjcf_rich">
  <compiler angle="degree" meshdir="assets"/>
  <default>
    <joint damping="0.25" frictionloss="0.05"/>
    <default class="arm_geom">
      <geom rgba="0.2 0.4 0.8 1.0"/>
    </default>
  </default>
  <asset>
    <mesh name="tip_mesh" file="tip.stl" scale="1 1 2"/>
  </asset>
  <worldbody>
    <geom type="plane" size="5 5 0.1"/>
    <body name="base_link" pos="0 0 0" childclass="arm_geom">
      <inertial pos="0 0 0.1" mass="2.0" fullinertia="0.02 0.03 0.04 0.001 0.0 0.0"/>
      <geom type="capsule" fromto="0 0 0 0 0 0.4" size="0.05"/>
      <body name="arm" pos="0 0 0.4" quat="0.70710678 0 0 0.70710678">
        <joint name="j1" type="hinge" axis="0 0 1" range="-90 90"/>
        <inertial pos="0 0 0" mass="1.0" diaginertia="0.01 0.01 0.01"/>
        <geom type="mesh" mesh="tip_mesh"/>
      </body>
    </body>
  </worldbody>
</mujoco>
""",
        encoding="utf-8",
    )

    model = load_robot(mjcf_file)
    assert model.source_format == SourceFormat.MJCF
    # Plane floor geom is skipped, so base_link is cleanly promoted as root_link
    assert model.root_link == "base_link"
    assert any(w.code == "skipped_plane_geom" for w in model.warnings)
    assert model.links["base_link"].visuals[0].kind == GeometryKind.CAPSULE
    assert math.isclose(model.links["base_link"].visuals[0].length or 0.0, 0.4, rel_tol=1e-7)
    assert math.isclose(model.links["base_link"].visuals[0].radius or 0.0, 0.05, rel_tol=1e-7)
    assert model.links["base_link"].visuals[0].material_rgba == (0.2, 0.4, 0.8, 1.0)

    # Check MJCF fullinertia ordering (Ixx, Iyy, Izz, Ixy, Ixz, Iyz)
    inertia = model.links["base_link"].inertia_local_3x3
    assert math.isclose(inertia[0, 0], 0.02)
    assert math.isclose(inertia[1, 1], 0.03)
    assert math.isclose(inertia[2, 2], 0.04)
    assert math.isclose(inertia[0, 1], 0.001)
    assert math.isclose(inertia[1, 0], 0.001)

    j1 = model.joints["j1"]
    assert j1.joint_type == JointType.REVOLUTE
    assert math.isclose(j1.lower or 0.0, -math.pi / 2.0, rel_tol=1e-7)
    assert math.isclose(j1.upper or 0.0, math.pi / 2.0, rel_tol=1e-7)
    assert j1.damping == 0.25
    assert j1.friction == 0.05
    # 90 deg rotation around Z from quat (w=cos45, 0, 0, z=sin45)
    assert math.isclose(j1.origin_rpy[2], math.pi / 2.0, rel_tol=1e-6)

    tip_geom = model.links["arm"].visuals[0]
    assert tip_geom.kind == GeometryKind.MESH
    assert tip_geom.mesh_exists is True
    assert tip_geom.scale == (1.0, 1.0, 2.0)


def test_mjcf_from_inline_string_multi_joint_body() -> None:
    xml = """<mujoco model="gimbal">
      <worldbody>
        <body name="base">
          <inertial pos="0 0 0" mass="1.0" diaginertia="0.1 0.1 0.1"/>
          <body name="gimbal_link" pos="0 0 0.5">
            <joint name="pitch" type="hinge" axis="0 1 0"/>
            <joint name="roll" type="hinge" axis="1 0 0"/>
            <inertial pos="0 0 0" mass="0.5" diaginertia="0.01 0.01 0.01"/>
          </body>
        </body>
      </worldbody>
    </mujoco>"""
    model = parse_mjcf_string(xml)
    assert model.joints["pitch"].joint_type == JointType.CONTINUOUS
    assert model.joints["roll"].joint_type == JointType.CONTINUOUS
    assert model.joints["pitch"].parent == "base"
    assert model.joints["roll"].child == "gimbal_link"


def test_mjcf_freejoint_creates_world_root() -> None:
    xml = """<mujoco model="floating_box">
      <worldbody>
        <body name="torso" pos="0 0 1.0">
          <freejoint name="root_free"/>
          <inertial pos="0 0 0" mass="5.0" diaginertia="0.1 0.1 0.1"/>
          <geom type="box" size="0.1 0.1 0.1"/>
        </body>
      </worldbody>
    </mujoco>"""
    model = parse_mjcf_string(xml)
    assert model.root_link == "world"
    assert model.joints["root_free"].joint_type == JointType.FLOATING
    assert model.joints["root_free"].dof == 6


def test_xacro_auto_falls_back_when_cli_absent(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr("shutil.which", lambda _name: None)
    model = load_robot(FIXTURES / "arm_v1.urdf.xacro")
    assert model.source_format == SourceFormat.XACRO
    assert any(w.code == "xacro_fallback" for w in model.warnings)
    assert list(model.links) == ["base_link", "link1", "link2", "link3"]

