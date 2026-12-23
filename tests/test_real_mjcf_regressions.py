"""MJCF default inheritance issues found in pinned MuJoCo Menagerie models."""

from lxml import etree

from robotdiff.parsers.mjcf_parser import _DefaultClass, _effective_attrs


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
