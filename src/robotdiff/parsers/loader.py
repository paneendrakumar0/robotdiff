"""Format auto-detection and unified robot model loader."""

from __future__ import annotations

from collections.abc import Mapping
from pathlib import Path

from lxml import etree

from robotdiff.exceptions import ParseError, UnsupportedFormatError
from robotdiff.models import RobotModel, SourceFormat
from robotdiff.parsers._xml_utils import local_tag, parse_xml_file
from robotdiff.parsers.mjcf_parser import parse_mjcf_element
from robotdiff.parsers.sdf_parser import parse_sdf_element
from robotdiff.parsers.urdf_parser import parse_urdf_element
from robotdiff.parsers.usd_parser import parse_usd
from robotdiff.parsers.xacro_parser import parse_xacro

_USD_EXTENSIONS = (".usda", ".usd", ".usdc")


def detect_format(path: str | Path) -> SourceFormat:
    """Detect whether a robot description file is URDF, Xacro, MJCF, SDF, or OpenUSD."""
    file_path = Path(path)
    if not file_path.exists():
        raise ParseError("File does not exist", file_path=file_path)

    name_lower = file_path.name.lower()
    if name_lower.endswith(".xacro"):
        return SourceFormat.XACRO
    if name_lower.endswith(_USD_EXTENSIONS):
        return SourceFormat.USD

    root = parse_xml_file(file_path)
    return _detect_format_from_root(root, file_path)


def load_robot(
    path: str | Path,
    *,
    use_xacro_cli: bool = True,
    xacro_args: Mapping[str, str] | None = None,
) -> RobotModel:
    """Load a robot description (URDF, Xacro, MJCF, SDF, or OpenUSD) with auto-detection."""
    file_path = Path(path)
    if not file_path.exists():
        raise ParseError("File does not exist", file_path=file_path)

    name_lower = file_path.name.lower()
    if name_lower.endswith(".xacro"):
        return parse_xacro(file_path, use_cli=use_xacro_cli, xacro_args=xacro_args)
    if name_lower.endswith(_USD_EXTENSIONS):
        return parse_usd(file_path)

    root = parse_xml_file(file_path)
    fmt = _detect_format_from_root(root, file_path)
    if fmt == SourceFormat.XACRO:
        return parse_xacro(file_path, use_cli=use_xacro_cli, xacro_args=xacro_args)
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


_LEGACY_XACRO_ANYWHERE = frozenset({"property", "macro", "insert_block"})
_LEGACY_XACRO_ROOT_CHILDREN = frozenset({"if", "unless", "arg", "include"})


def _contains_xacro_markup(root: etree._Element) -> bool:
    for prefix, uri in root.nsmap.items():
        if prefix == "xacro" or (uri and "xacro" in uri.lower()):
            return True
    for elem in root.iter():
        if elem.prefix == "xacro":
            return True
        if isinstance(elem.tag, str) and "xacro" in elem.tag.lower() and elem.tag.startswith("{"):
            return True
        tag = local_tag(elem)
        if tag in _LEGACY_XACRO_ANYWHERE:
            return True
        if elem.getparent() is root and tag in _LEGACY_XACRO_ROOT_CHILDREN:
            return True
    return False
