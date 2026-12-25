"""Unit tests for the OpenUSD (.usda / binary .usd/.usdc) parser and cross-format diffs."""

from __future__ import annotations

import builtins
import math
import sys
from pathlib import Path

import numpy as np
import pytest

from robotdiff.diff_engine import diff_models
from robotdiff.exceptions import ParseError, UnsupportedFormatError
from robotdiff.kinematics import compute_kinematics, geometry_to_trimesh
from robotdiff.models import GeometryKind, JointType, SourceFormat
from robotdiff.parsers import detect_format, load_robot, parse_usd_string

FIXTURES = Path(__file__).parent / "fixtures"


def test_detect_format_and_five_way_equivalence_with_arm_v1() -> None:
    usda_path = FIXTURES / "arm_v1.usda"
    assert detect_format(usda_path) == SourceFormat.USD

    usda_model = load_robot(usda_path)
    urdf_model = load_robot(FIXTURES / "arm_v1.urdf")
    assert usda_model.source_format == SourceFormat.USD
    assert usda_model.name == "arm_3dof"
    assert set(usda_model.links) == set(urdf_model.links)
    assert set(usda_model.joints) == set(urdf_model.joints)

    # Zero diff at both zero pose and non-zero posed joint configuration
    for pose in (None, {"elbow_joint": 0.55, "wrist_joint": -0.35}):
        rep = diff_models(urdf_model, usda_model, joint_positions=pose)
        assert rep.mass_delta_kg == pytest.approx(0.0, abs=1e-9)
        assert rep.com_shift_mm == pytest.approx(0.0, abs=1e-6)
        assert rep.reach_delta_mm == pytest.approx(0.0, abs=1e-6)
        assert np.allclose(rep.inertia_total_delta, 0.0, atol=1e-9)
        assert rep.dof_delta == 0
        assert rep.regressions == []
        for gd in rep.gravity_diffs:
            assert (gd.torque_delta or 0.0) == pytest.approx(0.0, abs=1e-6)


def test_usd_xform_ops_shapes_joints_drives_and_inline_mesh(tmp_path: Path) -> None:
    usda_text = """#usda 1.0
(
    defaultPrim = "mobile_unit"
    metersPerUnit = 1.0
    upAxis = "Z"
)

def Xform "mobile_unit" (
    prepend apiSchemas = ["PhysicsArticulationRootAPI"]
)
{
    def Xform "chassis" (
        prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]
    )
    {
        float physics:mass = 4.0
        point3f physics:centerOfMass = (0.0, 0.0, 0.1)
        float3 physics:diagonalInertia = (0.1, 0.2, 0.3)
        quatf physics:principalAxes = (0.70710678, 0, 0, 0.70710678)

        def Sphere "core_sphere" (
            prepend apiSchemas = ["PhysicsCollisionAPI"]
        )
        {
            double radius = 0.12
            double3 xformOp:translate = (0, 0, 0.1)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }

        def Camera "front_cam"
        {
            double3 xformOp:translate = (0.25, 0, 0.15)
            float3 xformOp:rotateXYZ = (0, 15, 0)
            uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:rotateXYZ"]
        }
    }

    def Xform "boom" (
        prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]
    )
    {
        float physics:mass = 1.5
        point3f physics:centerOfMass = (0.25, 0, 0)
        float3 physics:diagonalInertia = (0.01, 0.04, 0.04)

        def Capsule "boom_tube"
        {
            double radius = 0.04
            double height = 0.50
            uniform token axis = "X"
            double3 xformOp:translate = (0.25, 0, 0)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }
    }

    def Xform "slider_carriage" (
        prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]
    )
    {
        float physics:mass = 0.75
        point3f physics:centerOfMass = (0, 0, 0)
        float3 physics:diagonalInertia = (0.002, 0.002, 0.002)

        def Mesh "wedge_mesh" (
            prepend apiSchemas = ["PhysicsCollisionAPI"]
        )
        {
            point3f[] points = [
                (0, 0, 0), (0.1, 0, 0), (0.1, 0.1, 0), (0, 0.1, 0), (0.05, 0.05, 0.08)
            ]
            int[] faceVertexCounts = [4, 3, 3, 3, 3]
            int[] faceVertexIndices = [0, 3, 2, 1, 0, 1, 4, 1, 2, 4, 2, 3, 4, 3, 0, 4]
        }
    }

    def PhysicsRevoluteJoint "boom_hinge" (
        prepend apiSchemas = ["PhysicsDriveAPI:angular"]
    )
    {
        rel physics:body0 = </mobile_unit/chassis>
        rel physics:body1 = </mobile_unit/boom>
        point3f physics:localPos0 = (0.1, 0, 0.2)
        quatf physics:localRot0 = (1, 0, 0, 0)
        uniform token physics:axis = "Y"
        float physics:lowerLimit = -90
        float physics:upperLimit = 45
        float drive:angular:physics:maxForce = 80.0
        float drive:angular:physics:damping = 1.2
    }

    def PhysicsPrismaticJoint "carriage_slide" (
        prepend apiSchemas = ["PhysicsDriveAPI:linear"]
    )
    {
        rel physics:body0 = </mobile_unit/boom>
        rel physics:body1 = </mobile_unit/slider_carriage>
        point3f physics:localPos0 = (0.5, 0, 0)
        uniform token physics:axis = "Z"
        float physics:lowerLimit = 0.0
        float physics:upperLimit = 0.35
        float drive:linear:physics:maxForce = 120.0
        float drive:linear:physics:damping = 4.0
    }
}
"""
    model = parse_usd_string(usda_text, source_path=tmp_path / "mobile.usda")
    assert model.name == "mobile_unit"
    assert len(model.links) == 3

    # PrincipalAxes 90 deg about Z swaps Ixx and Iyy (0.1 and 0.2 -> Ixx=0.2, Iyy=0.1)
    chassis = model.links["chassis"]
    assert np.allclose(chassis.inertia_local_3x3, np.diag([0.2, 0.1, 0.3]), atol=1e-6)
    assert len(chassis.visuals) == 1
    assert len(chassis.collisions) == 1
    assert chassis.visuals[0].kind == GeometryKind.SPHERE

    # Capsule along +X rotates Z -> +X (+90 deg around Y)
    boom = model.links["boom"]
    assert boom.visuals[0].kind == GeometryKind.CAPSULE
    assert boom.visuals[0].origin_rpy[1] == pytest.approx(math.pi / 2.0, abs=1e-6)

    # Inline quad-triangulated USD Mesh resolves cleanly to trimesh
    carriage = model.links["slider_carriage"]
    assert carriage.collisions[0].kind == GeometryKind.MESH
    assert carriage.collisions[0].mesh_exists is True
    tri = geometry_to_trimesh(carriage.collisions[0])
    assert tri is not None
    # 1 quad (2 tris) + 4 tris = 6 triangles
    assert len(tri.faces) == 6

    # Joints, limits (deg -> rad for revolute, m for prismatic), drives
    hinge = model.joints["boom_hinge"]
    assert hinge.joint_type == JointType.REVOLUTE
    assert hinge.lower == pytest.approx(-math.pi / 2.0, rel=1e-6)
    assert hinge.upper == pytest.approx(math.pi / 4.0, rel=1e-6)
    assert hinge.effort == pytest.approx(80.0)
    assert hinge.damping == pytest.approx(1.2)

    slide = model.joints["carriage_slide"]
    assert slide.joint_type == JointType.PRISMATIC
    assert slide.lower == pytest.approx(0.0)
    assert slide.upper == pytest.approx(0.35)
    assert slide.effort == pytest.approx(120.0)

    # Camera sensor frame extracted with world pose computed
    assert len(model.sensors) == 1
    assert model.sensors[0].name == "front_cam"
    assert model.sensors[0].kind == "camera"
    kin = compute_kinematics(model)
    assert kin.sensor_poses["front_cam"].world_xyz[0] == pytest.approx(0.25)


def test_usd_matrix4d_transform_and_meters_per_unit() -> None:
    usda = """#usda 1.0
(
    metersPerUnit = 0.01
    upAxis = "Z"
)
def Xform "mini" {
    def Xform "base_link" (prepend apiSchemas = ["PhysicsMassAPI"]) {
        float physics:mass = 2.0
        point3f physics:centerOfMass = (10, 0, 0)
        float3 physics:diagonalInertia = (10, 10, 10)
        def Cube "b" {
            double size = 20
        }
    }
    def Xform "tip" (prepend apiSchemas = ["PhysicsMassAPI"]) {
        float physics:mass = 1.0
        point3f physics:centerOfMass = (0, 0, 0)
        float3 physics:diagonalInertia = (1, 1, 1)
        matrix4d xformOp:transform = (
            (1, 0, 0, 0),
            (0, 1, 0, 0),
            (0, 0, 1, 0),
            (50, 0, 0, 1)
        )
        uniform token[] xformOpOrder = ["xformOp:transform"]
    }
    def PhysicsFixedJoint "j1" {
        rel physics:body0 = </mini/base_link>
        rel physics:body1 = </mini/tip>
    }
}
"""
    model = parse_usd_string(usda)
    # 10 cm -> 0.10 m; Cube size 20 cm -> 0.20 m
    assert model.links["base_link"].com_local[0] == pytest.approx(0.10)
    assert model.links["base_link"].visuals[0].size == pytest.approx((0.20, 0.20, 0.20))
    # Row-major matrix4d translation (50, 0, 0) * 0.01 -> (0.50, 0, 0) m
    assert model.joints["j1"].origin_xyz[0] == pytest.approx(0.50)


def test_binary_usd_raises_actionable_error_without_usd_core(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    crate = tmp_path / "arm.usdc"
    crate.write_bytes(b"PXR-USDC\x00\x00binarycratepayload")

    real_import = builtins.__import__

    def fake_import(name: str, *args: object, **kwargs: object) -> object:
        if name == "pxr" or name.startswith("pxr."):
            raise ImportError("No module named 'pxr'")
        return real_import(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", fake_import)
    monkeypatch.delitem(sys.modules, "pxr", raising=False)

    assert detect_format(crate) == SourceFormat.USD
    with pytest.raises(UnsupportedFormatError) as exc_info:
        load_robot(crate)
    assert "usd-core" in str(exc_info.value)
    assert ".usda" in str(exc_info.value)


def test_malformed_usda_reports_line_number(tmp_path: Path) -> None:
    bad = tmp_path / "broken.usda"
    bad.write_text('#usda 1.0\ndef Xform "robot" {\n  def Cube "c" {\n', encoding="utf-8")
    with pytest.raises(ParseError) as exc_info:
        load_robot(bad)
    assert exc_info.value.line is not None
    assert exc_info.value.line >= 3


def test_scaled_rigid_body_joint_anchor_matches_authored_pose() -> None:
    model = parse_usd_string(
        """#usda 1.0
def Xform "bot" {
    def Xform "cart" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {
        float3 xformOp:scale = (0.2, 1, 1)
        uniform token[] xformOpOrder = ["xformOp:scale"]
    }
    def Xform "pole" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {
        double3 xformOp:translate = (0.11, 0, 0.5)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
    def PhysicsFixedJoint "cart_pole" {
        rel physics:body0 = </bot/cart>
        rel physics:body1 = </bot/pole>
        point3f physics:localPos0 = (0.55, 0, 0)
        point3f physics:localPos1 = (0, 0, -0.5)
    }
}
"""
    )
    pose = compute_kinematics(model).link_transforms["pole"]
    assert np.allclose(pose[:3, 3], [0.11, 0.0, 0.5], atol=1e-9)
    assert {"usd_mass_unspecified", "usd_inertia_unspecified"} <= {
        warning.code for warning in model.warnings
    }


def test_closed_loop_usd_articulation_warns_explicitly() -> None:
    model = parse_usd_string(
        """#usda 1.0
def Xform "loop" {
    def Xform "a" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def Xform "b" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def Xform "c" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def PhysicsRevoluteJoint "ab" {
        rel physics:body0 = </loop/a>
        rel physics:body1 = </loop/b>
    }
    def PhysicsRevoluteJoint "bc" {
        rel physics:body0 = </loop/b>
        rel physics:body1 = </loop/c>
    }
    def PhysicsRevoluteJoint "ca" {
        rel physics:body0 = </loop/c>
        rel physics:body1 = </loop/a>
    }
}
"""
    )
    assert any(w.code == "unsupported_closed_loop_articulation" for w in model.warnings)


def test_multi_parent_usd_articulation_warns_explicitly() -> None:
    model = parse_usd_string(
        """#usda 1.0
def Xform "branches" {
    def Xform "a" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def Xform "b" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def Xform "c" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def PhysicsFixedJoint "ac" {
        rel physics:body0 = </branches/a>
        rel physics:body1 = </branches/c>
    }
    def PhysicsFixedJoint "bc" {
        rel physics:body0 = </branches/b>
        rel physics:body1 = </branches/c>
    }
}
"""
    )
    assert any(w.code == "unsupported_multi_parent_articulation" for w in model.warnings)


def test_usd_localpos1_pivot_rotates_around_joint_not_body_origin() -> None:
    model = parse_usd_string(
        """#usda 1.0
def Xform "pendulum" {
    def Xform "cart" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {
        double3 xformOp:translate = (0, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
    def Xform "pole" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]) {
        float physics:mass = 2.0
        double3 xformOp:translate = (0.1, 0, 0.5)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
    def PhysicsRevoluteJoint "hinge" {
        rel physics:body0 = </pendulum/cart>
        rel physics:body1 = </pendulum/pole>
        uniform token physics:axis = "X"
        point3f physics:localPos0 = (0.1, 0, 0)
        point3f physics:localPos1 = (0, 0, -0.5)
    }
}
"""
    )
    rest = compute_kinematics(model)
    assert np.allclose(rest.link_transforms["pole"][:3, 3], [0.1, 0.0, 0.5], atol=1e-9)

    rot90 = compute_kinematics(model, joint_positions={"hinge": np.pi / 2.0})
    # Swinging +90 deg around +X at (0.1, 0, 0) sends local (0, 0, +0.5) to (0.1, -0.5, 0)
    assert np.allclose(rot90.link_transforms["pole"][:3, 3], [0.1, -0.5, 0.0], atol=1e-9)

