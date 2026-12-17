"""Format auto-detection and unified robot model loader."""

from __future__ import annotations

from pathlib import Path

from lxml import etree

from robotdiff.exceptions import ParseError, UnsupportedFormatError
from robotdiff.models import RobotModel, SourceFormat
from robotdiff.parsers._xml_utils import local_tag, parse_xml_file
from robotdiff.parsers.mjcf_parser import parse_mjcf_element
from robotdiff.parsers.sdf_parser import parse_sdf_element
from robotdiff.parsers.urdf_parser import parse_urdf_element
from robotdiff.parsers.xacro_parser import parse_xacro


def detect_format(path: str | Path) -> SourceFormat:
    """Detect whether a robot description file is URDF, Xacro, MJCF, or SDF."""
    file_path = Path(path)
    if not file_path.exists():
        raise ParseError("File does not exist", file_path=file_path)

    name_lower = file_path.name.lower()
    if name_lower.endswith(".xacro"):
        return SourceFormat.XACRO

    root = parse_xml_file(file_path)
    return _detect_format_from_root(root, file_path)


def load_robot(path: str | Path, *, use_xacro_cli: bool = True) -> RobotModel:
    """Load a robot description file (URDF, Xacro, MJCF, or SDF) with auto-detection."""
    file_path = Path(path)
    if not file_path.exists():
        raise ParseError("File does not exist", file_path=file_path)

    if file_path.name.lower().endswith(".xacro"):
        return parse_xacro(file_path, use_cli=use_xacro_cli)

    root = parse_xml_file(file_path)
    fmt = _detect_format_from_root(root, file_path)
    if fmt == SourceFormat.XACRO:
        return parse_xacro(file_path, use_cli=use_xacro_cli)
    if fmt == SourceFormat.MJCF:
        return parse_mjcf_element(root, source_path=file_path)
    if fmt == SourceFormat.SDF:
        return parse_sdf_element(root, source_path=file_path)
    return parse_urdf_element(root, source_path=file_path)


def _detect_format_from_root(root: etree._Element, file_path: Path) -> SourceFormat:
    tag = local_tag(root)
    if tag == "mujoco":
        return SourceFormat.MJCF
    if tag == "sdf":
        return SourceFormat.SDF
    if tag == "robot":
        if _contains_xacro_markup(root):
            return SourceFormat.XACRO
        return SourceFormat.URDF

    raise UnsupportedFormatError(
        f"Unrecognized root XML element <{tag}>; expected <robot> (URDF/Xacro), "
        "<mujoco> (MJCF), or <sdf> (SDF)",
        file_path=file_path,
        line=root.sourceline,
    )


def _contains_xacro_markup(root: etree._Element) -> bool:
    for prefix, uri in root.nsmap.items():
        if prefix == "xacro" or (uri and "xacro" in uri.lower()):
            return True
    for elem in root.iter():
        if elem.prefix == "xacro":
            return True
        if isinstance(elem.tag, str) and "xacro" in elem.tag.lower() and elem.tag.startswith("{"):
            return True
    return False
