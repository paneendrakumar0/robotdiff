"""MJCF default inheritance and inertial issues in pinned MuJoCo models."""

import math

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


def test_mesh_derived_mass_remains_explicitly_unsupported() -> None:
    model = parse_mjcf_string(
        '<mujoco><asset><mesh name="shape" vertex="0 0 0 1 0 0 0 1 0 0 0 1" '
        'face="0 1 2 0 1 3 0 2 3 1 2 3"/></asset>'
        '<worldbody><body name="base"><geom type="mesh" mesh="shape"/>'
        '</body></worldbody></mujoco>'
    )
    assert any(w.code == "unsupported_mjcf_implicit_geom_mass" for w in model.warnings)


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
