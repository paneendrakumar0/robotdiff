"""Shared XML parsing, math conversion, and mesh resolution helpers."""

from __future__ import annotations

import math
import os
import warnings
from pathlib import Path
from urllib.parse import unquote, urlparse

import numpy as np
from lxml import etree
from numpy.typing import ArrayLike, NDArray
from scipy.spatial.transform import Rotation

from robotdiff.exceptions import ParseError


def create_xml_parser() -> etree.XMLParser:
    """Create a secure lxml XMLParser with line numbers preserved and entities disabled."""
    return etree.XMLParser(remove_comments=True, resolve_entities=False, huge_tree=True)


def parse_xml_file(file_path: Path) -> etree._Element:
    """Parse an XML file into an lxml root element, raising ParseError with line numbers."""
    if not file_path.exists():
        raise ParseError("File does not exist", file_path=file_path)
    if not file_path.is_file():
        raise ParseError("Path is not a regular file", file_path=file_path)
    try:
        content = file_path.read_bytes()
    except OSError as exc:
        raise ParseError(f"Failed to read file: {exc}", file_path=file_path) from exc
    return parse_xml_bytes(content, file_path=file_path)


def parse_xml_bytes(content: bytes | str, *, file_path: Path | None = None) -> etree._Element:
    """Parse XML bytes or string into an lxml root element."""
    raw = content.encode("utf-8") if isinstance(content, str) else content
    parser = create_xml_parser()
    try:
        return etree.fromstring(raw, parser=parser)
    except etree.XMLSyntaxError as exc:
        line = exc.lineno if exc.lineno is not None else None
        col = exc.position[1] if exc.position is not None else None
        raise ParseError(
            f"XML syntax error: {exc.msg or exc}",
            file_path=file_path,
            line=line,
            column=col,
        ) from exc


def local_tag(elem: etree._Element) -> str:
    """Return tag name without XML namespace prefix."""
    tag = elem.tag
    if not isinstance(tag, str):
        return ""
    if tag.startswith("{"):
        return tag.split("}", 1)[1]
    return tag


def require_attr(
    elem: etree._Element,
    attr: str,
    *,
    file_path: Path | None = None,
) -> str:
    """Fetch a required XML attribute or raise ParseError with line number."""
    val = elem.get(attr)
    if val is None or val.strip() == "":
        raise ParseError(
            f"Element <{local_tag(elem)}> is missing required attribute '{attr}'",
            file_path=file_path,
            line=elem.sourceline,
        )
    return val.strip()


def parse_float(
    raw: str,
    *,
    field_name: str,
    elem: etree._Element,
    file_path: Path | None = None,
) -> float:
    """Parse a finite float attribute value or raise ParseError with line number."""
    try:
        value = float(raw.strip())
    except ValueError as exc:
        raise ParseError(
            f"Invalid float '{raw}' for {field_name} on <{local_tag(elem)}>",
            file_path=file_path,
            line=elem.sourceline,
        ) from exc
    if not math.isfinite(value):
        raise ParseError(
            f"Non-finite float '{raw}' for {field_name} on <{local_tag(elem)}>",
            file_path=file_path,
            line=elem.sourceline,
        )
    return value


def parse_float_vector(
    raw: str,
    *,
    expected_len: int | None,
    field_name: str,
    elem: etree._Element,
    file_path: Path | None = None,
) -> list[float]:
    """Parse a whitespace-separated float vector."""
    tokens = raw.strip().split()
    if expected_len is not None and len(tokens) != expected_len:
        raise ParseError(
            f"Expected {expected_len} floats for {field_name} on <{local_tag(elem)}>, "
            f"got {len(tokens)} ('{raw}')",
            file_path=file_path,
            line=elem.sourceline,
        )
    return [
        parse_float(tok, field_name=field_name, elem=elem, file_path=file_path)
        for tok in tokens
    ]


def parse_optional_float_attr(
    elem: etree._Element,
    attr: str,
    *,
    default: float | None = None,
    file_path: Path | None = None,
) -> float | None:
    """Parse an optional float attribute from an element."""
    raw = elem.get(attr)
    if raw is None:
        return default
    return parse_float(raw, field_name=f"@{attr}", elem=elem, file_path=file_path)


def rpy_to_rotation_matrix(rpy: ArrayLike) -> NDArray[np.float64]:
    """Convert URDF extrinsic roll-pitch-yaw radians into a 3x3 rotation matrix."""
    arr = np.asarray(rpy, dtype=np.float64)
    return Rotation.from_euler("xyz", arr, degrees=False).as_matrix()


def rotation_matrix_to_rpy(rot: ArrayLike) -> NDArray[np.float64]:
    """Convert a 3x3 rotation matrix into URDF extrinsic roll-pitch-yaw radians."""
    mat = np.asarray(rot, dtype=np.float64)
    with warnings.catch_warnings():
        warnings.filterwarnings(
            "ignore",
            message="Gimbal lock detected",
            category=UserWarning,
        )
        return Rotation.from_matrix(mat).as_euler("xyz", degrees=False).astype(np.float64)


def parse_urdf_origin(
    parent_elem: etree._Element,
    *,
    file_path: Path | None = None,
) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
    """Parse a URDF <origin xyz='...' rpy='...'/> child element."""
    origin_elem = parent_elem.find("origin")
    if origin_elem is None:
        return np.zeros(3, dtype=np.float64), np.zeros(3, dtype=np.float64)

    xyz_raw = origin_elem.get("xyz")
    rpy_raw = origin_elem.get("rpy")

    xyz = (
        np.array(
            parse_float_vector(
                xyz_raw,
                expected_len=3,
                field_name="origin@xyz",
                elem=origin_elem,
                file_path=file_path,
            ),
            dtype=np.float64,
        )
        if xyz_raw is not None
        else np.zeros(3, dtype=np.float64)
    )
    rpy = (
        np.array(
            parse_float_vector(
                rpy_raw,
                expected_len=3,
                field_name="origin@rpy",
                elem=origin_elem,
                file_path=file_path,
            ),
            dtype=np.float64,
        )
        if rpy_raw is not None
        else np.zeros(3, dtype=np.float64)
    )
    return xyz, rpy


def _package_xml_matches(package_dir: Path, pkg_name: str) -> bool:
    pkg_xml = package_dir / "package.xml"
    if not pkg_xml.is_file():
        return False
    try:
        root = parse_xml_file(pkg_xml)
    except ParseError:
        return False
    name_elem = root.find("name")
    return name_elem is not None and (name_elem.text or "").strip() == pkg_name


def resolve_mesh_path(
    raw_uri: str,
    *,
    base_dir: Path | None,
    extra_dirs: list[Path] | None = None,
) -> tuple[str, bool]:
    """Resolve a mesh URI or path without requiring ROS.

    Returns `(resolved_or_raw_path, exists_on_disk)`.
    """
    uri = raw_uri.strip()
    if not uri:
        return raw_uri, False

    if uri.startswith("file://"):
        parsed = urlparse(uri)
        local_path = Path(unquote(parsed.path))
        if not local_path.is_absolute() and base_dir is not None:
            local_path = (base_dir / local_path).resolve()
        return str(local_path), local_path.is_file()

    if uri.startswith(("package://", "model://")):
        scheme = "package://" if uri.startswith("package://") else "model://"
        remainder = uri[len(scheme) :]
        parts = remainder.split("/", 1)
        if len(parts) != 2 or not parts[0] or not parts[1]:
            return uri, False
        pkg_name, rel_path = parts[0], parts[1]

        candidates: list[Path] = []
        if base_dir is not None:
            current = base_dir.resolve()
            for _ in range(8):
                if current.name == pkg_name:
                    candidates.append(current / rel_path)
                candidates.append(current / pkg_name / rel_path)
                if scheme == "package://" and _package_xml_matches(current, pkg_name):
                    candidates.append(current / rel_path)
                if current.parent == current:
                    break
                current = current.parent

        env_vars = (
            (("ROS_PACKAGE_PATH", False), ("AMENT_PREFIX_PATH", True))
            if scheme == "package://"
            else (
                ("GAZEBO_MODEL_PATH", False),
                ("GZ_SIM_RESOURCE_PATH", False),
                ("IGN_GAZEBO_RESOURCE_PATH", False),
            )
        )
        for env_var, share_subdir in env_vars:
            env_val = os.environ.get(env_var, "")
            for entry in env_val.split(os.pathsep):
                if not entry:
                    continue
                root = Path(entry)
                if share_subdir:
                    candidates.append(root / "share" / pkg_name / rel_path)
                else:
                    if root.name == pkg_name:
                        candidates.append(root / rel_path)
                    candidates.append(root / pkg_name / rel_path)

        for candidate in candidates:
            if candidate.is_file():
                return str(candidate.resolve()), True
        return uri, False

    path_obj = Path(uri)
    if path_obj.is_absolute():
        return str(path_obj), path_obj.is_file()

    search_dirs: list[Path] = []
    if extra_dirs:
        search_dirs.extend(extra_dirs)
    if base_dir is not None:
        search_dirs.append(base_dir)

    for directory in search_dirs:
        candidate = (directory / path_obj).resolve()
        if candidate.is_file():
            return str(candidate), True

    if search_dirs:
        return str((search_dirs[0] / path_obj).resolve()), False
    return uri, path_obj.is_file()
