"""Gazebo SDF (1.6 - 1.10) parser producing the unified RobotModel IR."""

from __future__ import annotations

import math
from dataclasses import dataclass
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
    resolve_mesh_path,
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


def parse_sdf_element(root: etree._Element, *, source_path: Path | None = None) -> RobotModel:
    """Parse an lxml <sdf> element into a unified RobotModel."""
    if local_tag(root) != "sdf":
        raise ParseError(
            f"Expected <sdf> root element for SDF, found <{local_tag(root)}>",
            file_path=source_path,
            line=root.sourceline,
        )

    model_elem = root.find("model")
    if model_elem is None:
        world_elem = root.find("world")
        if world_elem is not None:
            model_elem = world_elem.find("model")
    if model_elem is None:
        raise ParseError(
            "SDF document contains no <model> element",
            file_path=source_path,
            line=root.sourceline,
        )

    model_name = model_elem.get("name", "unnamed_robot").strip() or "unnamed_robot"
    base_dir = source_path.resolve().parent if source_path is not None else None
    warnings: list[ParseWarning] = []

    link_elems: dict[str, etree._Element] = {}
    link_poses: dict[str, _ParsedPose] = {}
    for elem in model_elem.findall("link"):
        lname = require_attr(elem, "name", file_path=source_path)
        if lname in link_elems:
            raise ParseError(
                f"Duplicate link name '{lname}'",
                file_path=source_path,
                line=elem.sourceline,
            )
        link_elems[lname] = elem
        link_poses[lname] = _parse_pose_element(
            elem.find("pose"), default_relative="__model__", file_path=source_path
        )

    raw_joints: dict[str, _RawJointSpec] = {}
    joint_poses: dict[str, _ParsedPose] = {}
    for elem in model_elem.findall("joint"):
        jname = require_attr(elem, "name", file_path=source_path)
        if jname in raw_joints:
            raise ParseError(
                f"Duplicate joint name '{jname}'",
                file_path=source_path,
                line=elem.sourceline,
            )
        raw_type = require_attr(elem, "type", file_path=source_path).lower()
        if raw_type not in _SDF_JOINT_TYPE_MAP:
            raise ParseError(
                f"Unsupported SDF joint type '{raw_type}' on joint '{jname}'",
                file_path=source_path,
                line=elem.sourceline,
            )
        parent_name = _require_child_text(
            elem, "parent", owner=f"joint '{jname}'", file_path=source_path
        )
        child_name = _require_child_text(
            elem, "child", owner=f"joint '{jname}'", file_path=source_path
        )
        if parent_name == "world" and "world" not in link_elems:
            link_poses["world"] = _ParsedPose(
                transform=np.eye(4, dtype=np.float64), relative_to="__model__"
            )
        elif parent_name not in link_elems and parent_name != "__model__":
            raise ParseError(
                f"Joint '{jname}' references unknown parent link '{parent_name}'",
                file_path=source_path,
                line=elem.sourceline,
            )
        if child_name not in link_elems:
            raise ParseError(
                f"Joint '{jname}' references unknown child link '{child_name}'",
                file_path=source_path,
                line=elem.sourceline,
            )
        jpose = _parse_pose_element(
            elem.find("pose"), default_relative=child_name, file_path=source_path
        )
        raw_joints[jname] = _RawJointSpec(
            elem=elem,
            name=jname,
            joint_type=_SDF_JOINT_TYPE_MAP[raw_type],
            parent=parent_name,
            child=child_name,
            pose=jpose,
        )
        joint_poses[jname] = jpose

    frame_transforms = _resolve_model_frames(
        link_poses=link_poses,
        joint_poses=joint_poses,
        file_path=source_path,
    )

    links: dict[str, Link] = {}
    sensors: list[SensorMount] = []
    if "world" in link_poses and "world" not in link_elems:
        links["world"] = Link(name="world")

    for lname, lelem in link_elems.items():
        links[lname] = _parse_link(
            lelem,
            link_name=lname,
            frame_transforms=frame_transforms,
            base_dir=base_dir,
            warnings=warnings,
            sensors=sensors,
            file_path=source_path,
        )

    joints: dict[str, Joint] = {}
    for jname, jspec in raw_joints.items():
        parent_key = "__model__" if jspec.parent == "__model__" else jspec.parent
        t_parent = frame_transforms[parent_key]
        t_child = frame_transforms[jspec.child]
        t_rel = np.linalg.inv(t_parent) @ t_child
        origin_xyz = t_rel[:3, 3].copy()
        origin_rpy = rotation_matrix_to_rpy(t_rel[:3, :3])

        axis, lower, upper, effort, velocity, damping, friction = _parse_joint_details(
            jspec,
            frame_transforms=frame_transforms,
            file_path=source_path,
        )

        joints[jname] = Joint(
            name=jname,
            joint_type=jspec.joint_type,
            parent="__model__" if jspec.parent == "__model__" else jspec.parent,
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
        warnings=warnings,
        sensors=sensors,
    )


def _resolve_model_frames(
    *,
    link_poses: dict[str, _ParsedPose],
    joint_poses: dict[str, _ParsedPose],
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
                else (joint_poses[name].line if name in joint_poses else None)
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
    file_path: Path | None,
) -> tuple[NDArray[np.float64], NDArray[np.float64], NDArray[np.float64]]:
    rel = pose.relative_to or link_name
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
            ipose, link_name=link_name, frame_transforms=frame_transforms, file_path=file_path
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

    visuals = [
        _parse_geom_container(
            vis,
            link_name=link_name,
            frame_transforms=frame_transforms,
            base_dir=base_dir,
            warnings=warnings,
            file_path=file_path,
        )
        for vis in elem.findall("visual")
    ]
    collisions = [
        _parse_geom_container(
            col,
            link_name=link_name,
            frame_transforms=frame_transforms,
            base_dir=base_dir,
            warnings=warnings,
            file_path=file_path,
        )
        for col in elem.findall("collision")
    ]

    for idx, sensor_elem in enumerate(elem.findall("sensor")):
        sname = (sensor_elem.get("name") or f"{link_name}_sensor_{idx}").strip()
        skind = (sensor_elem.get("type") or "sensor").strip().lower() or "sensor"
        spose = _parse_pose_element(
            sensor_elem.find("pose"), default_relative=link_name, file_path=file_path
        )
        s_xyz, s_rpy, _ = _local_pose_in_link(
            spose, link_name=link_name, frame_transforms=frame_transforms, file_path=file_path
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
    file_path: Path | None,
) -> Geometry:
    gpose = _parse_pose_element(
        container.find("pose"), default_relative=link_name, file_path=file_path
    )
    xyz, rpy, _ = _local_pose_in_link(
        gpose, link_name=link_name, frame_transforms=frame_transforms, file_path=file_path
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
            if not expressed_in:
                use_model = axis_elem.find("use_parent_model_frame")
                is_model_frame = (
                    use_model is not None
                    and (use_model.text or "").strip().lower() in ("1", "true")
                )
                expressed_in = "__model__" if is_model_frame else spec.name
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
