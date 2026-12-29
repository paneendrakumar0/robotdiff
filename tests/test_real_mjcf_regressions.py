"""MJCF default inheritance and inertial issues in pinned MuJoCo models."""

import math

import numpy as np
from lxml import etree

from robotdiff.kinematics import compute_kinematics
from robotdiff.parsers.mjcf_parser import _DefaultClass, _effective_attrs, parse_mjcf_string


def test_explicit_mesh_overrides_inherited_capsule_type() -> None:
    elem = etree.fromstring(b'<geom class="collision" mesh="base_link"/>')
    defaults = {"collision": _DefaultClass(geom={"type": "capsule", "group": "3"})}
    attrs = _effective_attrs(elem, elem_kind="geom", inherited_class=None, defaults=defaults)
    assert attrs["type"] == "mesh"
    assert attrs["group"] == "3"


def test_explicit_orientation_replaces_inherited_orientation() -> None:
    elem = etree.fromstring(b'<geom class="visual" euler="0 0 1"/>')
    defaults = {"visual": _DefaultClass(geom={"quat": "1 0 0 0"})}
    attrs = _effective_attrs(elem, elem_kind="geom", inherited_class=None, defaults=defaults)
    assert attrs["euler"] == "0 0 1"
    assert "quat" not in attrs


def test_single_root_body_pose_is_preserved_in_world_frame() -> None:
    model = parse_mjcf_string(
        '<mujoco><worldbody><body name="base" pos="0 0 0.12">'
        '<body name="tip" pos="0.1 0 0"/></body></worldbody></mujoco>'
    )
    transforms = compute_kinematics(model).link_transforms
    assert model.root_link == "world"
    assert abs(transforms["base"][2, 3] - 0.12) < 1e-12
    assert abs(transforms["tip"][0, 3] - 0.1) < 1e-12
    assert abs(transforms["tip"][2, 3] - 0.12) < 1e-12


def test_primitive_geom_density_mass_and_inertia_are_calculated() -> None:
    model = parse_mjcf_string(
        '<mujoco><worldbody><body name="base">'
        '<geom type="box" size="0.1 0.1 0.1"/>'
        '</body></worldbody></mujoco>'
    )
    assert not any(w.code == "unsupported_mjcf_implicit_geom_mass" for w in model.warnings)
    assert math.isclose(model.links["base"].mass, 8.0, abs_tol=1e-12)
    assert math.isclose(
        model.links["base"].inertia_local_3x3[0, 0], 8.0 * (0.2**2 + 0.2**2) / 12,
        abs_tol=1e-12,
    )

    zero_density = parse_mjcf_string(
        '<mujoco><worldbody><body name="base">'
        '<geom type="box" size="0.1 0.1 0.1" density="0"/>'
        '</body></worldbody></mujoco>'
    )
    assert not any(
        w.code == "unsupported_mjcf_implicit_geom_mass" for w in zero_density.warnings
    )
    assert zero_density.links["base"].mass == 0.0


def test_mesh_and_capsule_derived_mass_and_inertia_match_mujoco_conventions() -> None:
    model = parse_mjcf_string(
        '<mujoco><asset><mesh name="shape" vertex="0 0 0 1 0 0 0 1 0 0 0 1" '
        'face="0 1 2 0 1 3 0 2 3 1 2 3"/></asset>'
        '<worldbody><body name="base"><geom type="mesh" mesh="shape"/>'
        '<body name="tip" pos="0 0 1"><joint name="j" axis="0 1 0"/>'
        '<geom type="capsule" size="0.05 0.2"/></body>'
        '</body></worldbody></mujoco>'
    )
    assert not any(w.code == "unsupported_mjcf_implicit_geom_mass" for w in model.warnings)
    assert math.isclose(model.links["base"].mass, 1000.0 / 6.0, rel_tol=1e-12)
    assert math.isclose(model.links["base"].com_local[0], 0.25, abs_tol=1e-12)
    expected_capsule_vol = math.pi * 0.05**2 * 0.4 + 4.0 * math.pi * 0.05**3 / 3.0
    assert math.isclose(model.links["tip"].mass, 1000.0 * expected_capsule_vol, rel_tol=1e-12)

    missing_mesh = parse_mjcf_string(
        '<mujoco><asset><mesh name="missing" file="does_not_exist.stl"/></asset>'
        '<worldbody><body name="base"><geom type="mesh" mesh="missing"/>'
        '</body></worldbody></mujoco>'
    )
    assert any(w.code == "unsupported_mjcf_implicit_geom_mass" for w in missing_mesh.warnings)


def test_mesh_mass_uses_mujoco_float32_vertex_precision() -> None:
    sides = (0.123456789, 0.234567891, 0.345678912)
    model = parse_mjcf_string(
        '<mujoco><asset><mesh name="shape" '
        f'vertex="0 0 0 {sides[0]} 0 0 0 {sides[1]} 0 0 0 {sides[2]}" '
        'face="0 1 2 0 1 3 0 2 3 1 2 3"/></asset>'
        '<worldbody><body name="base"><geom type="mesh" mesh="shape"/>'
        '</body></worldbody></mujoco>'
    )
    quantized = np.asarray(sides, dtype=np.float32).astype(np.float64)
    expected_mass = 1000.0 * float(np.prod(quantized)) / 6.0
    assert math.isclose(model.links["base"].mass, expected_mass, abs_tol=1e-12)


def test_inertiafromgeom_override_is_explicitly_warned() -> None:
    model = parse_mjcf_string(
        '<mujoco><compiler inertiafromgeom="true"/><worldbody><body name="base">'
        '<inertial mass="1" pos="0 0 0" diaginertia="0.01 0.01 0.01"/>'
        '<geom type="box" size="0.1 0.1 0.1"/>'
        '</body></worldbody></mujoco>'
    )
    assert any(w.code == "unsupported_mjcf_inertiafromgeom_override" for w in model.warnings)


def test_mjcf_equality_constraints_are_explicitly_warned() -> None:
    model = parse_mjcf_string(
        '<mujoco><worldbody><body name="base"/></worldbody>'
        '<equality><connect body1="base" body2="base" anchor="0 0 0"/>'
        '</equality></mujoco>'
    )
    assert any(w.code == "unsupported_mjcf_equality_constraints" for w in model.warnings)


def test_mesh_default_scale_and_joint_pivot_offset() -> None:
    model = parse_mjcf_string(
        '<mujoco><default><mesh scale="0.1 0.1 0.1"/></default>'
        '<asset><mesh name="tet" vertex="0 0 0 1 0 0 0 1 0 0 0 1" '
        'face="0 1 2 0 1 3 0 2 3 1 2 3"/></asset>'
        '<worldbody><body name="base"><geom type="mesh" mesh="tet"/>'
        '<body name="arm" pos="0 0 1">'
        '<joint name="j" type="hinge" axis="0 1 0" pos="0 0 0.5"/>'
        '<inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/>'
        '</body></body></worldbody></mujoco>'
    )
    assert math.isclose(model.links["base"].mass, 1.0 / 6.0, rel_tol=1e-6)
    tf_half = compute_kinematics(model, joint_positions={"j": math.pi / 2.0}).link_transforms["arm"]
    assert math.isclose(tf_half[0, 3], -0.5, abs_tol=1e-12)
    assert math.isclose(tf_half[2, 3], 1.5, abs_tol=1e-12)
