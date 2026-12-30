"""Shared XML parsing, math conversion, and mesh resolution helpers."""

from __future__ import annotations

import json
import math
import os
import struct
import warnings
from pathlib import Path, PurePosixPath
from urllib.parse import urlparse
from urllib.request import url2pathname

import numpy as np
import trimesh
from lxml import etree
from numpy.typing import ArrayLike, NDArray
from scipy.spatial.transform import Rotation

from robotdiff.exceptions import ParseError

DEFAULT_MAX_XML_BYTES = 16 * 1024 * 1024
DEFAULT_MAX_XML_DEPTH = 256
DEFAULT_MAX_XML_ELEMENTS = 500_000
DEFAULT_MAX_MESH_BYTES = 64 * 1024 * 1024
DEFAULT_MAX_MESH_FACES = 2_000_000
DEFAULT_MAX_MESH_VERTICES = 1_000_000


def _positive_env_int(name: str, default: int) -> int:
    raw = os.environ.get(name, str(default))
    try:
        value = int(raw)
    except ValueError as exc:
        raise ParseError(f"{name} must be a positive integer") from exc
    if value <= 0:
        raise ParseError(f"{name} must be a positive integer")
    return value


def _max_xml_bytes() -> int:
    return _positive_env_int("ROBOTDIFF_MAX_XML_BYTES", DEFAULT_MAX_XML_BYTES)


def create_xml_parser() -> etree.XMLParser:
    """Create a secure lxml XMLParser with line numbers preserved and entities disabled."""
    return etree.XMLParser(
        remove_comments=True,
        resolve_entities=False,
        load_dtd=False,
        no_network=True,
        huge_tree=False,
    )


def parse_xml_file(file_path: Path) -> etree._Element:
    """Parse an XML file into an lxml root element, raising ParseError with line numbers."""
    if not file_path.exists():
        raise ParseError("File does not exist", file_path=file_path)
    if not file_path.is_file():
        raise ParseError("Path is not a regular file", file_path=file_path)
    maximum = _max_xml_bytes()
    try:
        with file_path.open("rb") as stream:
            content = stream.read(maximum + 1)
    except OSError as exc:
        raise ParseError(f"Failed to read file: {exc}", file_path=file_path) from exc
    return parse_xml_bytes(content, file_path=file_path)


def _check_xml_complexity(root: etree._Element, *, file_path: Path | None) -> None:
    max_depth = _positive_env_int("ROBOTDIFF_MAX_XML_DEPTH", DEFAULT_MAX_XML_DEPTH)
    max_elements = _positive_env_int("ROBOTDIFF_MAX_XML_ELEMENTS", DEFAULT_MAX_XML_ELEMENTS)
    stack: list[tuple[etree._Element, int]] = [(root, 1)]
    count = 0
    while stack:
        elem, depth = stack.pop()
        if depth > max_depth:
            raise ParseError(
                f"XML nesting depth exceeds {max_depth}; "
                "set ROBOTDIFF_MAX_XML_DEPTH for trusted inputs",
                file_path=file_path,
                line=elem.sourceline,
            )
        count += 1
        if count > max_elements:
            raise ParseError(
                f"XML element count exceeds {max_elements}; "
                "set ROBOTDIFF_MAX_XML_ELEMENTS for trusted inputs",
                file_path=file_path,
                line=elem.sourceline,
            )
        for child in elem:
            stack.append((child, depth + 1))


def parse_xml_bytes(content: bytes | str, *, file_path: Path | None = None) -> etree._Element:
    """Parse XML bytes or string into an lxml root element."""
    raw = content.encode("utf-8") if isinstance(content, str) else content
    maximum = _max_xml_bytes()
    if len(raw) > maximum:
        raise ParseError(
            f"XML input exceeds {maximum} bytes; set ROBOTDIFF_MAX_XML_BYTES "
            "for trusted larger models",
            file_path=file_path,
        )
    parser = create_xml_parser()
    try:
        root = etree.fromstring(raw, parser=parser)
    except etree.XMLSyntaxError as exc:
        line = exc.lineno if exc.lineno is not None else None
        col = exc.position[1] if exc.position is not None else None
        raise ParseError(
            f"XML syntax error: {exc.msg or exc}",
            file_path=file_path,
            line=line,
            column=col,
        ) from exc
    _check_xml_complexity(root, file_path=file_path)
    return root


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


def _xml_name_matches(xml_path: Path, expected_name: str) -> bool:
    if not xml_path.is_file():
        return False
    try:
        root = parse_xml_file(xml_path)
    except ParseError:
        return False
    name_elem = root.find("name")
    return name_elem is not None and (name_elem.text or "").strip() == expected_name


def _package_xml_matches(package_dir: Path, pkg_name: str) -> bool:
    return _xml_name_matches(package_dir / "package.xml", pkg_name)


def _model_config_matches(model_dir: Path, model_name: str) -> bool:
    return _xml_name_matches(model_dir / "model.config", model_name)


def _iter_uri_root_candidates(
    name: str,
    *,
    scheme: str,
    base_dir: Path | None,
) -> list[Path]:
    candidates: list[Path] = []
    pkg_map_raw = os.environ.get("ROBOTDIFF_PACKAGE_MAP", "").strip()
    if pkg_map_raw:
        try:
            pkg_map = json.loads(pkg_map_raw)
            if isinstance(pkg_map, dict) and name in pkg_map:
                candidates.append(Path(str(pkg_map[name])))
        except (ValueError, OSError):
            pass
    if base_dir is not None:
        current = base_dir.resolve()
        for _ in range(8):
            if current.name == name:
                candidates.append(current)
            candidates.append(current / name)
            if scheme == "model://":
                candidates.append(current / "models" / name)
                if _model_config_matches(current, name):
                    candidates.append(current)
            elif _package_xml_matches(current, name):
                candidates.append(current)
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
            ("AMENT_PREFIX_PATH", True),
            ("ROS_PACKAGE_PATH", False),
        )
    )
    for env_var, share_subdir in env_vars:
        env_val = os.environ.get(env_var, "")
        for entry in env_val.split(os.pathsep):
            if not entry:
                continue
            root = Path(entry)
            if share_subdir:
                candidates.append(root / "share" / name)
                if scheme == "model://":
                    candidates.append(root / "share" / name / "models" / name)
            else:
                if root.name == name:
                    candidates.append(root)
                if scheme == "package://" and _package_xml_matches(root, name):
                    candidates.append(root)
                candidates.append(root / name)
                if scheme == "model://":
                    if _model_config_matches(root, name):
                        candidates.append(root)
                    candidates.append(root / "models" / name)
    return candidates


def resolve_package_dir(pkg_name: str, *, base_dir: Path | None) -> Path | None:
    """Resolve a ROS 1/ROS 2 package root directory without requiring ROS installed."""
    for candidate in _iter_uri_root_candidates(pkg_name, scheme="package://", base_dir=base_dir):
        if candidate.is_dir():
            return candidate.resolve()
    return None


def resolve_model_dir(model_name: str, *, base_dir: Path | None) -> Path | None:
    """Resolve a Gazebo model:// root directory without requiring Gazebo installed."""
    for candidate in _iter_uri_root_candidates(model_name, scheme="model://", base_dir=base_dir):
        if candidate.is_dir():
            return candidate.resolve()
    return None


def find_workspace_anchor(base_dir: Path | None) -> Path | None:
    """Locate enclosing repository or package boundary for relative-path confinement."""
    if base_dir is None:
        return None
    cur = base_dir.resolve()
    pkg_anchor: Path | None = None
    for _ in range(10):
        if (cur / ".git").exists():
            return cur
        if (cur / "package.xml").is_file() or (cur / "model.config").is_file():
            pkg_anchor = cur
        if cur.parent == cur:
            break
        cur = cur.parent
    if pkg_anchor is not None:
        return pkg_anchor
    resolved = base_dir.resolve()
    return resolved.parent if resolved.parent != resolved else resolved


def _allowed_path_roots(base_dir: Path | None, extra_dirs: list[Path] | None = None) -> list[Path]:
    roots: list[Path] = []
    anchor = find_workspace_anchor(base_dir)
    if anchor is not None:
        roots.append(anchor)
    if extra_dirs:
        roots.extend(d.resolve() for d in extra_dirs)
    for var in (
        "ROS_PACKAGE_PATH",
        "GAZEBO_MODEL_PATH",
        "GZ_SIM_RESOURCE_PATH",
        "IGN_GAZEBO_RESOURCE_PATH",
        "AMENT_PREFIX_PATH",
    ):
        for entry in os.environ.get(var, "").split(os.pathsep):
            if entry.strip():
                roots.append(Path(entry.strip()).resolve())
    return roots


def is_path_within_allowed_roots(
    candidate: Path, *, base_dir: Path | None, extra_dirs: list[Path] | None = None
) -> bool:
    """Return True if resolved candidate stays inside workspace anchor or package roots."""
    resolved = candidate.resolve()
    roots = _allowed_path_roots(base_dir, extra_dirs=extra_dirs)
    return any(resolved.is_relative_to(r) for r in roots)


def _is_permitted_direct_target(
    resolved: Path,
    *,
    uri: str,
    base_dir: Path | None,
    extra_dirs: list[Path] | None,
) -> bool:
    if base_dir is None:
        return True
    needs_anchor = (
        ".." in uri.replace("\\", "/").split("/")
        or os.environ.get("ROBOTDIFF_STRICT_PATHS", "").strip() == "1"
    )
    if needs_anchor:
        return is_path_within_allowed_roots(resolved, base_dir=base_dir, extra_dirs=extra_dirs)
    return True


def resolve_file_uri(uri: str, *, base_dir: Path | None) -> Path:
    """Convert a local file:// URI into a cross-platform local Path."""
    parsed = urlparse(uri)
    if (
        parsed.netloc
        and len(parsed.netloc) == 2
        and parsed.netloc[0].isalpha()
        and parsed.netloc[1] == ":"
    ):
        raw_path = f"{parsed.netloc}{parsed.path}"
    elif parsed.netloc and parsed.netloc.lower() != "localhost":
        raise ParseError(f"Remote or UNC file:// host '{parsed.netloc}' is disallowed")
    else:
        raw_path = parsed.path
    local_path = Path(url2pathname(raw_path))
    if not local_path.is_absolute() and base_dir is not None:
        local_path = (base_dir / local_path).resolve()
    return local_path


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

    low = uri.lower()
    if low.startswith(("http://", "https://", "ftp://", "data:", "//", "\\\\")):
        return uri, False

    if low.startswith("file://"):
        try:
            local_path = resolve_file_uri(uri, base_dir=base_dir)
        except ParseError:
            return uri, False
        resolved = local_path.resolve()
        if not _is_permitted_direct_target(
            resolved, uri=uri, base_dir=base_dir, extra_dirs=extra_dirs
        ):
            return uri, False
        return str(resolved), resolved.is_file()

    if low.startswith(("package://", "model://")):
        scheme = "package://" if low.startswith("package://") else "model://"
        remainder = uri[len(scheme) :]
        parts = remainder.split("/", 1)
        if len(parts) != 2 or not parts[0] or not parts[1]:
            return uri, False
        pkg_name, rel_path = parts[0], parts[1]
        rel_posix = PurePosixPath(rel_path.replace("\\", "/"))
        if ".." in rel_posix.parts or rel_posix.is_absolute():
            return uri, False

        for root_dir in _iter_uri_root_candidates(pkg_name, scheme=scheme, base_dir=base_dir):
            root_res = root_dir.resolve()
            candidate = (root_res / rel_posix).resolve()
            if not candidate.is_relative_to(root_res):
                continue
            if candidate.is_file():
                return str(candidate), True
        return uri, False

    path_obj = Path(uri)
    if path_obj.is_absolute():
        resolved = path_obj.resolve()
        if not _is_permitted_direct_target(
            resolved, uri=uri, base_dir=base_dir, extra_dirs=extra_dirs
        ):
            return uri, False
        return str(resolved), resolved.is_file()

    search_dirs: list[Path] = []
    if extra_dirs:
        search_dirs.extend(extra_dirs)
    if base_dir is not None:
        search_dirs.append(base_dir)
        if base_dir.name.lower() in {
            "urdf",
            "xacro",
            "sdf",
            "mjcf",
            "xml",
            "usd",
            "robots",
        }:
            search_dirs.append(base_dir.parent)

    has_parent_hop = ".." in uri.replace("\\", "/").split("/")
    for directory in search_dirs:
        candidate = (directory / path_obj).resolve()
        if has_parent_hop and not is_path_within_allowed_roots(
            candidate, base_dir=directory, extra_dirs=extra_dirs
        ):
            continue
        if candidate.is_file():
            return str(candidate), True

    if search_dirs:
        return str((search_dirs[0] / path_obj).resolve()), False
    return uri, path_obj.is_file()


def load_bounded_mesh(mesh_file: Path) -> trimesh.Trimesh | None:
    """Load a mesh file with file-size, STL-header, vertex/face count, and finiteness checks."""
    if not mesh_file.is_file():
        return None
    max_bytes = _positive_env_int("ROBOTDIFF_MAX_MESH_BYTES", DEFAULT_MAX_MESH_BYTES)
    max_faces = _positive_env_int("ROBOTDIFF_MAX_MESH_FACES", DEFAULT_MAX_MESH_FACES)
    max_verts = _positive_env_int("ROBOTDIFF_MAX_MESH_VERTICES", DEFAULT_MAX_MESH_VERTICES)

    size_bytes = mesh_file.stat().st_size
    if size_bytes > max_bytes:
        raise ParseError(
            f"Mesh file '{mesh_file.name}' ({size_bytes} bytes) exceeds limit {max_bytes}",
            file_path=mesh_file,
        )

    if mesh_file.suffix.lower() == ".stl" and size_bytes >= 84:
        with mesh_file.open("rb") as handle:
            head = handle.read(1024)
        is_ascii = head.lstrip().lower().startswith(b"solid") and b"facet" in head.lower()
        if not is_ascii:
            tri_count = struct.unpack("<I", head[80:84])[0]
            if tri_count > max_faces:
                raise ParseError(
                    f"Binary STL '{mesh_file.name}' declares {tri_count} faces "
                    f"(limit {max_faces})",
                    file_path=mesh_file,
                )

    loaded = trimesh.load(str(mesh_file), force="mesh")
    if not isinstance(loaded, trimesh.Trimesh):
        return None
    if len(loaded.faces) > max_faces:
        raise ParseError(
            f"Mesh '{mesh_file.name}' has {len(loaded.faces)} faces, exceeding limit {max_faces}",
            file_path=mesh_file,
        )
    if len(loaded.vertices) > max_verts:
        raise ParseError(
            f"Mesh '{mesh_file.name}' has {len(loaded.vertices)} vertices "
            f"(limit {max_verts})",
            file_path=mesh_file,
        )
    if len(loaded.vertices) > 0 and not np.all(np.isfinite(loaded.vertices)):
        raise ParseError(
            f"Mesh '{mesh_file.name}' contains non-finite vertex coordinates",
            file_path=mesh_file,
        )
    return loaded
