"""Gazebo SDF (1.4 - 1.11) parser producing the unified RobotModel IR."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
from lxml import etree
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation

from robotdiff.exceptions import ParseError
from robotdiff.models import (
    Geometry,
    GeometryKind,
    Joint,
    JointType,
    Link,
    ParseWarning,
    RobotModel,
    SensorMount,
    SourceFormat,
)
from robotdiff.parsers._xml_utils import (
    local_tag,
    parse_float,
    parse_float_vector,
    parse_xml_bytes,
    parse_xml_file,
    require_attr,
    resolve_file_uri,
    resolve_mesh_path,
    resolve_model_dir,
    resolve_package_dir,
    rotation_matrix_to_rpy,
    rpy_to_rotation_matrix,
)
from robotdiff.parsers.urdf_parser import determine_root_link

_SDF_JOINT_TYPE_MAP: dict[str, JointType] = {
    "revolute": JointType.REVOLUTE,
    "continuous": JointType.CONTINUOUS,
    "prismatic": JointType.PRISMATIC,
    "fixed": JointType.FIXED,
    "ball": JointType.BALL,
    "universal": JointType.UNIVERSAL,
}


@dataclass(slots=True)
class _ParsedPose:
    transform: NDArray[np.float64]
    relative_to: str | None
    line: int | None = None


@dataclass(slots=True)
class _RawJointSpec:
    elem: etree._Element
    name: str
    joint_type: JointType
    parent: str
    child: str
    pose: _ParsedPose
    model_frame: str = "__model__"
    prefix: str = ""
    local_names: set[str] = field(default_factory=set)


@dataclass
class _SdfCollectState:
    link_elems: dict[str, etree._Element | None] = field(default_factory=dict)
    link_bases: dict[str, Path | None] = field(default_factory=dict)
    link_scopes: dict[str, tuple[str, set[str], str]] = field(default_factory=dict)
    link_poses: dict[str, _ParsedPose] = field(default_factory=dict)
    frame_poses: dict[str, _ParsedPose] = field(default_factory=dict)
    raw_joints: dict[str, _RawJointSpec] = field(default_factory=dict)
    joint_poses: dict[str, _ParsedPose] = field(default_factory=dict)
    canonical_links: dict[str, str] = field(default_factory=dict)
    unresolved_includes: dict[str, _ParsedPose] = field(default_factory=dict)
    warnings: list[ParseWarning] = field(default_factory=list)


def parse_sdf(path: str | Path) -> RobotModel:
    """Parse a Gazebo SDF file into a unified RobotModel."""
    file_path = Path(path)
    return parse_sdf_element(parse_xml_file(file_path), source_path=file_path)


def parse_sdf_string(xml_content: str | bytes, *, source_path: Path | None = None) -> RobotModel:
    """Parse an SDF XML string or bytes into a unified RobotModel."""
    return parse_sdf_element(
        parse_xml_bytes(xml_content, file_path=source_path),
        source_path=source_path,
    )


def _parse_sdf_version(root: etree._Element) -> tuple[int, int]:
    raw = (root.get("version") or "1.6").strip()
    parts = raw.split(".")
    try:
        major = int(parts[0])
        minor = int(parts[1]) if len(parts) > 1 else 0
        return (major, minor)
    except ValueError:
        return (1, 6)


def parse_sdf_element(root: etree._Element, *, source_path: Path | None = None) -> RobotModel:
    """Parse an lxml <sdf> element into a unified RobotModel."""
    if local_tag(root) != "sdf":
        raise ParseError(
            f"Expected <sdf> root element for SDF, found <{local_tag(root)}>",
            file_path=source_path,
            line=root.sourceline,
        )

    sdf_version = _parse_sdf_version(root)
    base_dir = source_path.resolve().parent if source_path is not None else None
    include_stack: set[Path] = {source_path.resolve()} if source_path is not None else set()
    state = _SdfCollectState()

    model_elem = root.find("model")
    model_pose_override: _ParsedPose | None = None
    model_name_override: str | None = None
    model_base = base_dir

    if model_elem is None:
        world_elem = root.find("world")
        if world_elem is not None:
            model_count = len(world_elem.findall("model")) + len(world_elem.findall("include"))
            if model_count > 1:
                state.warnings.append(
                    ParseWarning(
                        message=(
                            f"SDF world contains {model_count} model/include entries; "
                            "only the first resolvable model is analyzed"
                        ),
                        line=world_elem.sourceline,
                        code="unsupported_multi_model_world",
                    )
                )
            model_elem = world_elem.find("model")
            if model_elem is None:
                for inc_elem in world_elem.findall("include"):
                    loaded = _load_included_model(
                        inc_elem,
                        base_dir=base_dir,
                        default_relative="__model__",
                        include_stack=include_stack,
                        file_path=source_path,
                    )
                    if loaded is not None:
                        model_elem, model_name_override, model_pose_override, model_base = loaded
                        break

    if model_elem is None:
        raise ParseError(
            "SDF document contains no <model> element",
            file_path=source_path,
            line=root.sourceline,
        )

    model_name = (
        model_name_override or model_elem.get("name", "unnamed_robot").strip() or "unnamed_robot"
    )

    _collect_model(
        model_elem,
        prefix="",
        parent_model_frame="__model__",
        model_pose=model_pose_override,
        model_base_dir=model_base,
        include_stack=include_stack,
        source_path=source_path,
        state=state,
    )

    frame_transforms = _resolve_model_frames(
        link_poses=state.link_poses,
        joint_poses=state.joint_poses,
        frame_poses=state.frame_poses,
        file_path=source_path,
    )

    links: dict[str, Link] = {}
    sensors: list[SensorMount] = []
    if "world" in state.link_poses and "world" not in state.link_elems:
        links["world"] = Link(name="world")

    for lname, lelem in state.link_elems.items():
        if lelem is None:
            links[lname] = Link(name=lname)
            continue
        links[lname] = _parse_link(
            lelem,
            link_name=lname,
            frame_transforms=frame_transforms,
            base_dir=state.link_bases.get(lname, base_dir),
            warnings=state.warnings,
            sensors=sensors,
            state=state,
            file_path=source_path,
        )

    joints: dict[str, Joint] = {}
    for jname, jspec in state.raw_joints.items():
        t_parent = frame_transforms[jspec.parent]
        t_child = frame_transforms[jspec.child]
        t_rel = np.linalg.inv(t_parent) @ t_child
        origin_xyz = t_rel[:3, 3].copy()
        origin_rpy = rotation_matrix_to_rpy(t_rel[:3, :3])

        axis, lower, upper, effort, velocity, damping, friction = _parse_joint_details(
            jspec,
            sdf_version=sdf_version,
            frame_transforms=frame_transforms,
            file_path=source_path,
        )

        joints[jname] = Joint(
            name=jname,
            joint_type=jspec.joint_type,
            parent=jspec.parent,
            child=jspec.child,
            origin_xyz=origin_xyz,
            origin_rpy=origin_rpy,
            axis=axis,
            lower=lower,
            upper=upper,
            effort=effort,
            velocity=velocity,
            damping=damping,
            friction=friction,
            source_line=jspec.elem.sourceline,
        )

    return RobotModel(
        name=model_name,
        source_format=SourceFormat.SDF,
        links=links,
        joints=joints,
        root_link=determine_root_link(links, joints),
        source_path=source_path,
        warnings=state.warnings,
        sensors=sensors,
    )


def _qualify_sdf_ref(
    ref: str,
    *,
    prefix: str,
    local_names: set[str],
    local_model_frame: str,
    state: _SdfCollectState,
) -> str:
    if ref in ("", "world"):
        return ref
    if ref == "__model__":
        return local_model_frame
    if prefix and (
        ref in local_names
        or f"{prefix}{ref}" in state.link_poses
        or f"{prefix}{ref}" in state.frame_poses
        or f"{prefix}{ref}" in state.joint_poses
    ):
        return f"{prefix}{ref}"
    return ref


def _qualify_pose(
    pose: _ParsedPose,
    *,
    prefix: str,
    local_names: set[str],
    local_model_frame: str,
    state: _SdfCollectState,
) -> _ParsedPose:
    if pose.relative_to is None:
        return pose
    return _ParsedPose(
        transform=pose.transform,
        relative_to=_qualify_sdf_ref(
            pose.relative_to,
            prefix=prefix,
            local_names=local_names,
            local_model_frame=local_model_frame,
            state=state,
        ),
        line=pose.line,
    )


def _resolve_endpoint_name(
    raw_name: str,
    *,
    prefix: str,
    local_names: set[str],
    local_model_frame: str,
    state: _SdfCollectState,
) -> str:
    if raw_name == "world":
        return "world"
    if raw_name == "__model__":
        return local_model_frame
    candidate = f"{prefix}{raw_name}" if prefix and raw_name in local_names else raw_name
    if candidate in state.canonical_links:
        return state.canonical_links[candidate]
    if candidate not in state.link_elems:
        for inc_key, inc_pose in list(state.unresolved_includes.items()):
            if candidate == inc_key or candidate.startswith(f"{inc_key}::"):
                state.link_elems[candidate] = None
                state.link_poses[candidate] = _ParsedPose(
                    transform=np.eye(4, dtype=np.float64),
                    relative_to=inc_pose.relative_to,
                    line=inc_pose.line,
                )
                # Materialize directly at include pose so relative transforms stay exact.
                state.link_poses[candidate] = inc_pose
                return candidate
    return candidate


def _resolve_sdf_include_path(raw_uri: str, *, base_dir: Path | None) -> Path | None:
    uri = raw_uri.strip()
    if not uri:
        return None

    candidate: Path | None = None
    if uri.startswith("file://"):
        candidate = resolve_file_uri(uri, base_dir=base_dir)
    elif uri.startswith("model://"):
        rem = uri[len("model://") :]
        parts = rem.split("/", 1)
        model_dir = resolve_model_dir(parts[0], base_dir=base_dir)
        if model_dir is not None:
            candidate = model_dir / parts[1] if len(parts) == 2 and parts[1] else model_dir
    elif uri.startswith("package://"):
        rem = uri[len("package://") :]
        parts = rem.split("/", 1)
        pkg_dir = resolve_package_dir(parts[0], base_dir=base_dir)
        if pkg_dir is not None:
            candidate = pkg_dir / parts[1] if len(parts) == 2 and parts[1] else pkg_dir
    else:
        p = Path(uri)
        if p.is_absolute():
            candidate = p
        elif base_dir is not None:
            candidate = (base_dir / p).resolve()

    if candidate is None:
        return None
    if candidate.is_file():
        return candidate.resolve()
    if candidate.is_dir():
        cfg = candidate / "model.config"
        if cfg.is_file():
            try:
                cfg_root = parse_xml_file(cfg)
                sdf_elem = cfg_root.find("sdf")
                if sdf_elem is not None and (sdf_elem.text or "").strip():
                    target = (candidate / (sdf_elem.text or "").strip()).resolve()
                    if target.is_file():
                        return target
            except ParseError:
                pass
        model_sdf = candidate / "model.sdf"
        if model_sdf.is_file():
            return model_sdf.resolve()
    return None


def _derive_include_name(inc_elem: etree._Element, uri: str, index: int) -> str:
    name_elem = inc_elem.find("name")
    if name_elem is not None and (name_elem.text or "").strip():
        return (name_elem.text or "").strip()
    cleaned = uri.rstrip("/").split("/")[-1]
    if cleaned.endswith(".sdf"):
        cleaned = cleaned[:-4]
    return cleaned or f"included_{index}"


def _load_included_model(
    inc_elem: etree._Element,
    *,
    base_dir: Path | None,
    default_relative: str,
    include_stack: set[Path],
    file_path: Path | None,
) -> tuple[etree._Element, str, _ParsedPose | None, Path] | None:
    uri_elem = inc_elem.find("uri")
    if uri_elem is None or not (uri_elem.text or "").strip():
        return None
    uri = (uri_elem.text or "").strip()
    resolved = _resolve_sdf_include_path(uri, base_dir=base_dir)
    if resolved is None:
        return None
    if resolved in include_stack:
        raise ParseError(
            f"Circular SDF <include> detected for '{uri}'",
            file_path=file_path,
            line=inc_elem.sourceline,
        )
    inc_root = parse_xml_file(resolved)
    if local_tag(inc_root) != "sdf":
        raise ParseError(
            f"Included SDF file '{uri}' has root <{local_tag(inc_root)}>, expected <sdf>",
            file_path=resolved,
            line=inc_root.sourceline,
        )
    inc_model = inc_root.find("model")
    if inc_model is None:
        raise ParseError(
            f"Included SDF file '{uri}' contains no <model> element",
            file_path=resolved,
            line=inc_root.sourceline,
        )
    name_elem = inc_elem.find("name")
    inc_name = (
        (name_elem.text or "").strip()
        if name_elem is not None and (name_elem.text or "").strip()
        else (inc_model.get("name") or "").strip() or _derive_include_name(inc_elem, uri, 0)
    )
    pose_elem = inc_elem.find("pose")
    pose_override = (
        _parse_pose_element(pose_elem, default_relative=default_relative, file_path=file_path)
        if pose_elem is not None
        else None
    )
    return inc_model, inc_name, pose_override, resolved


def _collect_model(
    model_elem: etree._Element,
    *,
    prefix: str,
    parent_model_frame: str,
    model_pose: _ParsedPose | None,
    model_base_dir: Path | None,
    include_stack: set[Path],
    source_path: Path | None,
    state: _SdfCollectState,
) -> None:
    model_frame_key = f"{prefix}__model__"
    if prefix:
        resolved_model_pose = model_pose or _parse_pose_element(
            model_elem.find("pose"),
            default_relative=parent_model_frame,
            file_path=source_path,
        )
        state.frame_poses[model_frame_key] = resolved_model_pose
        sub_alias = prefix[:-2]
        if sub_alias not in state.frame_poses and sub_alias not in state.link_poses:
            state.frame_poses[sub_alias] = _ParsedPose(
                transform=np.eye(4, dtype=np.float64),
                relative_to=model_frame_key,
                line=resolved_model_pose.line,
            )

    local_names: set[str] = set()
    direct_links = model_elem.findall("link")
    for elem in direct_links:
        local_names.add(require_attr(elem, "name", file_path=source_path))
    for elem in model_elem.findall("joint"):
        local_names.add(require_attr(elem, "name", file_path=source_path))
    for elem in model_elem.findall("frame"):
        local_names.add(require_attr(elem, "name", file_path=source_path))
    for elem in model_elem.findall("model"):
        local_names.add(require_attr(elem, "name", file_path=source_path))
    for idx, inc_elem in enumerate(model_elem.findall("include")):
        uri_elem = inc_elem.find("uri")
        uri_txt = (uri_elem.text or "").strip() if uri_elem is not None else ""
        local_names.add(_derive_include_name(inc_elem, uri_txt, idx))

    if prefix and direct_links:
        canonical = (model_elem.get("canonical_link") or "").strip()
        first_link = require_attr(direct_links[0], "name", file_path=source_path)
        state.canonical_links[prefix[:-2]] = f"{prefix}{canonical or first_link}"

    for elem in model_elem.findall("frame"):
        fname = require_attr(elem, "name", file_path=source_path)
        scoped_fname = f"{prefix}{fname}"
        attached_to = (elem.get("attached_to") or "").strip()
        default_rel = (
            _qualify_sdf_ref(
                attached_to,
                prefix=prefix,
                local_names=local_names,
                local_model_frame=model_frame_key,
                state=state,
            )
            if attached_to
            else model_frame_key
        )
        fpose = _qualify_pose(
            _parse_pose_element(
                elem.find("pose"), default_relative=default_rel, file_path=source_path
            ),
            prefix=prefix,
            local_names=local_names,
            local_model_frame=model_frame_key,
            state=state,
        )
        state.frame_poses[scoped_fname] = fpose

    for elem in direct_links:
        raw_lname = require_attr(elem, "name", file_path=source_path)
        scoped_lname = f"{prefix}{raw_lname}"
        if scoped_lname in state.link_elems:
            raise ParseError(
                f"Duplicate link name '{scoped_lname}'",
                file_path=source_path,
                line=elem.sourceline,
            )
        state.link_elems[scoped_lname] = elem
        state.link_bases[scoped_lname] = model_base_dir
        state.link_scopes[scoped_lname] = (prefix, local_names, model_frame_key)
        state.link_poses[scoped_lname] = _qualify_pose(
            _parse_pose_element(
                elem.find("pose"), default_relative=model_frame_key, file_path=source_path
            ),
            prefix=prefix,
            local_names=local_names,
            local_model_frame=model_frame_key,
            state=state,
        )
        for lframe in elem.findall("frame"):
            lfname = require_attr(lframe, "name", file_path=source_path)
            lf_pose = _qualify_pose(
                _parse_pose_element(
                    lframe.find("pose"), default_relative=scoped_lname, file_path=source_path
                ),
                prefix=prefix,
                local_names=local_names,
                local_model_frame=model_frame_key,
                state=state,
            )
            state.frame_poses[f"{prefix}{lfname}"] = lf_pose

    for sub_elem in model_elem.findall("model"):
        sub_name = require_attr(sub_elem, "name", file_path=source_path)
        sub_pose = _qualify_pose(
            _parse_pose_element(
                sub_elem.find("pose"), default_relative=model_frame_key, file_path=source_path
            ),
            prefix=prefix,
            local_names=local_names,
            local_model_frame=model_frame_key,
            state=state,
        )
        _collect_model(
            sub_elem,
            prefix=f"{prefix}{sub_name}::",
            parent_model_frame=model_frame_key,
            model_pose=sub_pose,
            model_base_dir=model_base_dir,
            include_stack=include_stack,
            source_path=source_path,
            state=state,
        )

    for idx, inc_elem in enumerate(model_elem.findall("include")):
        uri_elem = inc_elem.find("uri")
        if uri_elem is None or not (uri_elem.text or "").strip():
            state.warnings.append(
                ParseWarning(
                    message="Skipping SDF <include> missing <uri> element",
                    line=inc_elem.sourceline,
                    code="unresolved_sdf_include",
                )
            )
            continue
        uri_txt = (uri_elem.text or "").strip()
        loaded = _load_included_model(
            inc_elem,
            base_dir=model_base_dir,
            default_relative=model_frame_key,
            include_stack=include_stack,
            file_path=source_path,
        )
        if loaded is not None:
            inc_model, inc_name, inc_pose, resolved_inc_file = loaded
            qualified_pose = (
                _qualify_pose(
                    inc_pose,
                    prefix=prefix,
                    local_names=local_names,
                    local_model_frame=model_frame_key,
                    state=state,
                )
                if inc_pose is not None
                else None
            )
            include_stack.add(resolved_inc_file)
            try:
                _collect_model(
                    inc_model,
                    prefix=f"{prefix}{inc_name}::",
                    parent_model_frame=model_frame_key,
                    model_pose=qualified_pose,
                    model_base_dir=resolved_inc_file.parent,
                    include_stack=include_stack,
                    source_path=resolved_inc_file,
                    state=state,
                )
            finally:
                include_stack.discard(resolved_inc_file)
        else:
            inc_name = _derive_include_name(inc_elem, uri_txt, idx)
            scoped_inc = f"{prefix}{inc_name}"
            inc_pose = _qualify_pose(
                _parse_pose_element(
                    inc_elem.find("pose"),
                    default_relative=model_frame_key,
                    file_path=source_path,
                ),
                prefix=prefix,
                local_names=local_names,
                local_model_frame=model_frame_key,
                state=state,
            )
            state.unresolved_includes[scoped_inc] = inc_pose
            state.frame_poses[scoped_inc] = inc_pose
            state.warnings.append(
                ParseWarning(
                    message=(
                        f"Could not resolve SDF <include uri='{uri_txt}'>; "
                        "using placeholder link fallback"
                    ),
                    line=inc_elem.sourceline,
                    code="unresolved_sdf_include",
                )
            )

    for elem in model_elem.findall("joint"):
        raw_jname = require_attr(elem, "name", file_path=source_path)
        scoped_jname = f"{prefix}{raw_jname}"
        if scoped_jname in state.raw_joints:
            raise ParseError(
                f"Duplicate joint name '{scoped_jname}'",
                file_path=source_path,
                line=elem.sourceline,
            )
        raw_type = require_attr(elem, "type", file_path=source_path).lower()
        if raw_type not in _SDF_JOINT_TYPE_MAP:
            raise ParseError(
                f"Unsupported SDF joint type '{raw_type}' on joint '{scoped_jname}'",
                file_path=source_path,
                line=elem.sourceline,
            )
        parent_raw = _require_child_text(
            elem, "parent", owner=f"joint '{scoped_jname}'", file_path=source_path
        )
        child_raw = _require_child_text(
            elem, "child", owner=f"joint '{scoped_jname}'", file_path=source_path
        )
        parent_name = _resolve_endpoint_name(
            parent_raw,
            prefix=prefix,
            local_names=local_names,
            local_model_frame=model_frame_key,
            state=state,
        )
        child_name = _resolve_endpoint_name(
            child_raw,
            prefix=prefix,
            local_names=local_names,
            local_model_frame=model_frame_key,
            state=state,
        )

        if parent_name == "world" and "world" not in state.link_elems:
            state.link_poses["world"] = _ParsedPose(
                transform=np.eye(4, dtype=np.float64), relative_to="__model__"
            )
        elif parent_name not in state.link_elems and parent_name != model_frame_key:
            raise ParseError(
                f"Joint '{scoped_jname}' references unknown parent link '{parent_name}'",
                file_path=source_path,
                line=elem.sourceline,
            )
        if child_name not in state.link_elems:
            raise ParseError(
                f"Joint '{scoped_jname}' references unknown child link '{child_name}'",
                file_path=source_path,
                line=elem.sourceline,
            )
        jpose = _qualify_pose(
            _parse_pose_element(
                elem.find("pose"), default_relative=child_name, file_path=source_path
            ),
            prefix=prefix,
            local_names=local_names,
            local_model_frame=model_frame_key,
            state=state,
        )
        state.raw_joints[scoped_jname] = _RawJointSpec(
            elem=elem,
            name=scoped_jname,
            joint_type=_SDF_JOINT_TYPE_MAP[raw_type],
            parent=parent_name,
            child=child_name,
            pose=jpose,
            model_frame=model_frame_key,
            prefix=prefix,
            local_names=local_names,
        )
        state.joint_poses[scoped_jname] = jpose


def _resolve_model_frames(
    *,
    link_poses: dict[str, _ParsedPose],
    joint_poses: dict[str, _ParsedPose],
    frame_poses: dict[str, _ParsedPose],
    file_path: Path | None,
) -> dict[str, NDArray[np.float64]]:
    resolved: dict[str, NDArray[np.float64]] = {
        "__model__": np.eye(4, dtype=np.float64),
        "": np.eye(4, dtype=np.float64),
        "world": np.eye(4, dtype=np.float64),
    }
    visiting: set[str] = set()

    def _resolve(name: str) -> NDArray[np.float64]:
        if name in resolved:
            return resolved[name]
        if name in visiting:
            pose_line = (
                link_poses[name].line
                if name in link_poses
                else (
                    joint_poses[name].line
                    if name in joint_poses
                    else (frame_poses[name].line if name in frame_poses else None)
                )
            )
            raise ParseError(
                f"Cyclic <pose relative_to=...> reference involving '{name}'",
                file_path=file_path,
                line=pose_line,
            )
        if name in link_poses:
            spec = link_poses[name]
            default_parent = "__model__"
        elif name in joint_poses:
            spec = joint_poses[name]
            default_parent = "__model__"
        elif name in frame_poses:
            spec = frame_poses[name]
            default_parent = "__model__"
        else:
            raise ParseError(
                f"Unknown <pose relative_to='{name}'> frame reference",
                file_path=file_path,
            )

        visiting.add(name)
        parent_name = spec.relative_to if spec.relative_to is not None else default_parent
        t_parent = _resolve(parent_name)
        mat = t_parent @ spec.transform
        visiting.remove(name)
        resolved[name] = mat
        return mat

    for lname in link_poses:
        _resolve(lname)
    for fname in frame_poses:
        _resolve(fname)
    for jname in joint_poses:
        _resolve(jname)
    return resolved


def _parse_pose_element(
    pose_elem: etree._Element | None,
    *,
    default_relative: str,
    file_path: Path | None,
) -> _ParsedPose:
    if pose_elem is None or not (pose_elem.text or "").strip():
        return _ParsedPose(
            transform=np.eye(4, dtype=np.float64),
            relative_to=default_relative,
            line=pose_elem.sourceline if pose_elem is not None else None,
        )

    rel_to = pose_elem.get("relative_to")
    relative_to = rel_to.strip() if rel_to is not None and rel_to.strip() else default_relative
    rot_fmt = (pose_elem.get("rotation_format") or "euler_rpy").strip().lower()
    use_deg = (pose_elem.get("degrees") or "false").strip().lower() == "true"

    vals = parse_float_vector(
        pose_elem.text or "",
        expected_len=None,
        field_name="pose",
        elem=pose_elem,
        file_path=file_path,
    )
    mat = np.eye(4, dtype=np.float64)
    if rot_fmt == "quat_xyzw":
        if len(vals) != 7:
            raise ParseError(
                f"SDF quat_xyzw <pose> requires 7 floats, got {len(vals)}",
                file_path=file_path,
                line=pose_elem.sourceline,
            )
        mat[:3, 3] = np.array(vals[:3], dtype=np.float64)
        q = np.array(vals[3:], dtype=np.float64)
        q_norm = float(np.linalg.norm(q))
        if q_norm < 1e-12:
            raise ParseError(
                "Zero-norm quaternion in <pose>",
                file_path=file_path,
                line=pose_elem.sourceline,
            )
        mat[:3, :3] = Rotation.from_quat(q / q_norm).as_matrix()
    elif rot_fmt == "euler_rpy":
        if len(vals) != 6:
            raise ParseError(
                f"SDF euler_rpy <pose> requires 6 floats, got {len(vals)}",
                file_path=file_path,
                line=pose_elem.sourceline,
            )
        mat[:3, 3] = np.array(vals[:3], dtype=np.float64)
        rpy = np.radians(vals[3:]) if use_deg else np.array(vals[3:], dtype=np.float64)
        mat[:3, :3] = rpy_to_rotation_matrix(rpy)
    else:
        raise ParseError(
            f"Unsupported SDF pose rotation_format '{rot_fmt}'",
            file_path=file_path,
            line=pose_elem.sourceline,
        )

    return _ParsedPose(transform=mat, relative_to=relative_to, line=pose_elem.sourceline)


def _local_pose_in_link(
    pose: _ParsedPose,
    *,
    link_name: str,
    frame_transforms: dict[str, NDArray[np.float64]],
    state: _SdfCollectState,
    file_path: Path | None,
) -> tuple[NDArray[np.float64], NDArray[np.float64], NDArray[np.float64]]:
    rel = pose.relative_to or link_name
    if rel != link_name and link_name in state.link_scopes:
        prefix, local_names, model_frame_key = state.link_scopes[link_name]
        rel = _qualify_sdf_ref(
            rel,
            prefix=prefix,
            local_names=local_names,
            local_model_frame=model_frame_key,
            state=state,
        )
    if rel == link_name:
        mat = pose.transform
    else:
        if rel not in frame_transforms:
            raise ParseError(
                f"Unknown <pose relative_to='{rel}'> inside link '{link_name}'",
                file_path=file_path,
                line=pose.line,
            )
        mat = np.linalg.inv(frame_transforms[link_name]) @ frame_transforms[rel] @ pose.transform
    return mat[:3, 3].copy(), rotation_matrix_to_rpy(mat[:3, :3]), mat[:3, :3].copy()


def _parse_link(
    elem: etree._Element,
    *,
    link_name: str,
    frame_transforms: dict[str, NDArray[np.float64]],
    base_dir: Path | None,
    warnings: list[ParseWarning],
    sensors: list[SensorMount],
    state: _SdfCollectState,
    file_path: Path | None,
) -> Link:
    mass = 0.0
    com_local = np.zeros(3, dtype=np.float64)
    inertia_local = np.zeros((3, 3), dtype=np.float64)
    has_inertial = False

    if (inertial_elem := elem.find("inertial")) is not None:
        has_inertial = True
        ipose = _parse_pose_element(
            inertial_elem.find("pose"), default_relative=link_name, file_path=file_path
        )
        com_local, _, rot = _local_pose_in_link(
            ipose,
            link_name=link_name,
            frame_transforms=frame_transforms,
            state=state,
            file_path=file_path,
        )

        if (mass_elem := inertial_elem.find("mass")) is not None and (mass_elem.text or "").strip():
            mass = parse_float(
                mass_elem.text or "",
                field_name="inertial/mass",
                elem=mass_elem,
                file_path=file_path,
            )

        if (inertia_elem := inertial_elem.find("inertia")) is not None:
            ixx = _text_float(inertia_elem, "ixx", required=True, file_path=file_path)
            iyy = _text_float(inertia_elem, "iyy", required=True, file_path=file_path)
            izz = _text_float(inertia_elem, "izz", required=True, file_path=file_path)
            ixy = _text_float(inertia_elem, "ixy", default=0.0, file_path=file_path)
            ixz = _text_float(inertia_elem, "ixz", default=0.0, file_path=file_path)
            iyz = _text_float(inertia_elem, "iyz", default=0.0, file_path=file_path)
            inertia_mat = np.array(
                [[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]],
                dtype=np.float64,
            )
            inertia_local = rot @ inertia_mat @ rot.T

    visuals: list[Geometry] = []
    for vis in elem.findall("visual"):
        geom = _parse_geom_container(
            vis,
            link_name=link_name,
            frame_transforms=frame_transforms,
            base_dir=base_dir,
            warnings=warnings,
            state=state,
            file_path=file_path,
        )
        if geom is not None:
            visuals.append(geom)

    collisions: list[Geometry] = []
    for col in elem.findall("collision"):
        geom = _parse_geom_container(
            col,
            link_name=link_name,
            frame_transforms=frame_transforms,
            base_dir=base_dir,
            warnings=warnings,
            state=state,
            file_path=file_path,
        )
        if geom is not None:
            collisions.append(geom)

    for idx, sensor_elem in enumerate(elem.findall("sensor")):
        sname = (sensor_elem.get("name") or f"{link_name}_sensor_{idx}").strip()
        skind = (sensor_elem.get("type") or "sensor").strip().lower() or "sensor"
        spose = _parse_pose_element(
            sensor_elem.find("pose"), default_relative=link_name, file_path=file_path
        )
        s_xyz, s_rpy, _ = _local_pose_in_link(
            spose,
            link_name=link_name,
            frame_transforms=frame_transforms,
            state=state,
            file_path=file_path,
        )
        sensors.append(
            SensorMount(
                name=sname,
                kind=skind,
                parent_link=link_name,
                origin_xyz=s_xyz,
                origin_rpy=s_rpy,
                source_line=sensor_elem.sourceline,
            )
        )

    return Link(
        name=link_name,
        mass=mass,
        com_local=com_local,
        inertia_local_3x3=inertia_local,
        visuals=visuals,
        collisions=collisions,
        has_inertial=has_inertial,
        source_line=elem.sourceline,
    )


def _parse_geom_container(
    container: etree._Element,
    *,
    link_name: str,
    frame_transforms: dict[str, NDArray[np.float64]],
    base_dir: Path | None,
    warnings: list[ParseWarning],
    state: _SdfCollectState,
    file_path: Path | None,
) -> Geometry | None:
    gpose = _parse_pose_element(
        container.find("pose"), default_relative=link_name, file_path=file_path
    )
    xyz, rpy, _ = _local_pose_in_link(
        gpose,
        link_name=link_name,
        frame_transforms=frame_transforms,
        state=state,
        file_path=file_path,
    )

    geom_elem = container.find("geometry")
    if geom_elem is None:
        raise ParseError(
            f"<{local_tag(container)}> on link '{link_name}' is missing <geometry>",
            file_path=file_path,
            line=container.sourceline,
        )

    rgba: tuple[float, float, float, float] | None = None
    if (mat_elem := container.find("material")) is not None:
        diff_elem = mat_elem.find("diffuse")
        if diff_elem is not None and (diff_elem.text or "").strip():
            vec = parse_float_vector(
                diff_elem.text or "",
                expected_len=4,
                field_name="material/diffuse",
                elem=diff_elem,
                file_path=file_path,
            )
            rgba = (vec[0], vec[1], vec[2], vec[3])

    shape_children = [c for c in geom_elem if isinstance(c.tag, str)]
    if not shape_children:
        raise ParseError(
            f"<geometry> on link '{link_name}' contains no shape element",
            file_path=file_path,
            line=geom_elem.sourceline,
        )
    shape = shape_children[0]
    tag = local_tag(shape)
    geom_name = container.get("name")

    if tag in ("plane", "heightmap"):
        code = "skipped_plane_geom" if tag == "plane" else "skipped_unsupported_geom"
        warnings.append(
            ParseWarning(
                message=f"Skipping SDF <{tag}> geom on '{link_name}'",
                line=shape.sourceline,
                link_name=link_name,
                code=code,
            )
        )
        return None

    if tag == "box":
        size_elem = shape.find("size")
        if size_elem is None or not (size_elem.text or "").strip():
            raise ParseError(
                f"SDF <box> on link '{link_name}' missing <size>",
                file_path=file_path,
                line=shape.sourceline,
            )
        dims = parse_float_vector(
            size_elem.text or "",
            expected_len=3,
            field_name="box/size",
            elem=size_elem,
            file_path=file_path,
        )
        return Geometry(
            kind=GeometryKind.BOX,
            size=(dims[0], dims[1], dims[2]),
            origin_xyz=xyz,
            origin_rpy=rpy,
            name=geom_name,
            material_rgba=rgba,
        )

    if tag in ("cylinder", "capsule"):
        kind = GeometryKind.CYLINDER if tag == "cylinder" else GeometryKind.CAPSULE
        radius = _text_float(shape, "radius", required=True, file_path=file_path)
        length = _text_float(shape, "length", required=True, file_path=file_path)
        return Geometry(
            kind=kind,
            radius=radius,
            length=length,
            origin_xyz=xyz,
            origin_rpy=rpy,
            name=geom_name,
            material_rgba=rgba,
        )

    if tag == "sphere":
        radius = _text_float(shape, "radius", required=True, file_path=file_path)
        return Geometry(
            kind=GeometryKind.SPHERE,
            radius=radius,
            origin_xyz=xyz,
            origin_rpy=rpy,
            name=geom_name,
            material_rgba=rgba,
        )

    if tag == "ellipsoid":
        radii_elem = shape.find("radii")
        if radii_elem is None or not (radii_elem.text or "").strip():
            raise ParseError(
                f"SDF <ellipsoid> on link '{link_name}' missing <radii>",
                file_path=file_path,
                line=shape.sourceline,
            )
        radii = parse_float_vector(
            radii_elem.text or "",
            expected_len=3,
            field_name="ellipsoid/radii",
            elem=radii_elem,
            file_path=file_path,
        )
        if math.isclose(radii[0], radii[1]) and math.isclose(radii[1], radii[2]):
            return Geometry(
                kind=GeometryKind.SPHERE,
                radius=radii[0],
                origin_xyz=xyz,
                origin_rpy=rpy,
                name=geom_name,
                material_rgba=rgba,
            )
        warnings.append(
            ParseWarning(
                message=f"Approximating SDF ellipsoid geom on '{link_name}' by bounding box",
                line=shape.sourceline,
                link_name=link_name,
                code="approximated_ellipsoid",
            )
        )
        return Geometry(
            kind=GeometryKind.BOX,
            size=(2.0 * radii[0], 2.0 * radii[1], 2.0 * radii[2]),
            origin_xyz=xyz,
            origin_rpy=rpy,
            name=geom_name,
            material_rgba=rgba,
        )

    if tag == "mesh":
        raw_uri = _require_child_text(
            shape, "uri", owner=f"mesh on '{link_name}'", file_path=file_path
        )
        scale = (1.0, 1.0, 1.0)
        if (scale_elem := shape.find("scale")) is not None and (scale_elem.text or "").strip():
            svec = parse_float_vector(
                scale_elem.text or "",
                expected_len=3,
                field_name="mesh/scale",
                elem=scale_elem,
                file_path=file_path,
            )
            scale = (svec[0], svec[1], svec[2])
        resolved, exists = resolve_mesh_path(raw_uri, base_dir=base_dir)
        if not exists:
            warnings.append(
                ParseWarning(
                    message=f"Mesh file not found for link '{link_name}': '{raw_uri}'",
                    line=shape.sourceline,
                    link_name=link_name,
                    code="missing_mesh",
                )
            )
        return Geometry(
            kind=GeometryKind.MESH,
            mesh_path=resolved,
            scale=scale,
            origin_xyz=xyz,
            origin_rpy=rpy,
            name=geom_name,
            mesh_exists=exists,
            mesh_raw_uri=raw_uri,
            material_rgba=rgba,
            source_line=shape.sourceline,
        )

    raise ParseError(
        f"Unsupported SDF geometry element <{tag}> on link '{link_name}'",
        file_path=file_path,
        line=shape.sourceline,
    )


def _parse_joint_details(
    spec: _RawJointSpec,
    *,
    sdf_version: tuple[int, int],
    frame_transforms: dict[str, NDArray[np.float64]],
    file_path: Path | None,
) -> tuple[
    NDArray[np.float64],
    float | None,
    float | None,
    float | None,
    float | None,
    float | None,
    float | None,
]:
    axis = np.array([1.0, 0.0, 0.0], dtype=np.float64)
    lower: float | None = None
    upper: float | None = None
    effort: float | None = None
    velocity: float | None = None
    damping: float | None = None
    friction: float | None = None

    axis_elem = spec.elem.find("axis")
    if axis_elem is not None:
        xyz_elem = axis_elem.find("xyz")
        if xyz_elem is not None and (xyz_elem.text or "").strip():
            raw_axis = np.array(
                parse_float_vector(
                    xyz_elem.text or "",
                    expected_len=3,
                    field_name="axis/xyz",
                    elem=xyz_elem,
                    file_path=file_path,
                ),
                dtype=np.float64,
            )
            expressed_in = (xyz_elem.get("expressed_in") or "").strip()
            if expressed_in:
                if expressed_in == "__model__":
                    expressed_in = spec.model_frame
                elif spec.prefix and expressed_in in spec.local_names:
                    expressed_in = f"{spec.prefix}{expressed_in}"
            else:
                use_model = axis_elem.find("use_parent_model_frame")
                if use_model is not None:
                    is_model_frame = (use_model.text or "").strip().lower() in ("1", "true")
                    expressed_in = spec.model_frame if is_model_frame else spec.name
                elif sdf_version < (1, 5):
                    # SDF 1.4 expressed joint axis in parent model frame by default.
                    expressed_in = spec.model_frame
                else:
                    expressed_in = spec.name
            if expressed_in not in frame_transforms:
                raise ParseError(
                    f"Unknown axis expressed_in='{expressed_in}' on joint '{spec.name}'",
                    file_path=file_path,
                    line=xyz_elem.sourceline,
                )
            axis_model = frame_transforms[expressed_in][:3, :3] @ raw_axis
            axis = frame_transforms[spec.child][:3, :3].T @ axis_model

        if (limit_elem := axis_elem.find("limit")) is not None:
            lower = _optional_limit_float(limit_elem, "lower", file_path=file_path)
            upper = _optional_limit_float(limit_elem, "upper", file_path=file_path)
            effort = _optional_limit_float(limit_elem, "effort", file_path=file_path)
            velocity = _optional_limit_float(limit_elem, "velocity", file_path=file_path)

        if (dyn_elem := axis_elem.find("dynamics")) is not None:
            damping = _optional_text_float(dyn_elem, "damping", file_path=file_path)
            friction = _optional_text_float(dyn_elem, "friction", file_path=file_path)

    return axis, lower, upper, effort, velocity, damping, friction


def _require_child_text(
    parent: etree._Element,
    tag: str,
    *,
    owner: str,
    file_path: Path | None,
) -> str:
    child = parent.find(tag)
    if child is None or not (child.text or "").strip():
        raise ParseError(
            f"{owner} is missing <{tag}> element",
            file_path=file_path,
            line=parent.sourceline,
        )
    return (child.text or "").strip()


def _text_float(
    parent: etree._Element,
    tag: str,
    *,
    required: bool = False,
    default: float = 0.0,
    file_path: Path | None,
) -> float:
    elem = parent.find(tag)
    if elem is None or not (elem.text or "").strip():
        if required:
            raise ParseError(
                f"<{local_tag(parent)}> is missing <{tag}>",
                file_path=file_path,
                line=parent.sourceline,
            )
        return default
    return parse_float(elem.text or "", field_name=tag, elem=elem, file_path=file_path)


def _optional_text_float(
    parent: etree._Element,
    tag: str,
    *,
    file_path: Path | None,
) -> float | None:
    elem = parent.find(tag)
    if elem is None or not (elem.text or "").strip():
        return None
    return parse_float(elem.text or "", field_name=tag, elem=elem, file_path=file_path)


def _optional_limit_float(
    parent: etree._Element,
    tag: str,
    *,
    file_path: Path | None,
) -> float | None:
    elem = parent.find(tag)
    if elem is None or not (elem.text or "").strip():
        return None
    raw = (elem.text or "").strip()
    try:
        val = float(raw)
    except ValueError as exc:
        raise ParseError(
            f"Invalid float '{raw}' for limit/{tag}",
            file_path=file_path,
            line=elem.sourceline,
        ) from exc
    # SDF uses +-inf to indicate unbounded joint limits.
    if not math.isfinite(val):
        return None
    return val
