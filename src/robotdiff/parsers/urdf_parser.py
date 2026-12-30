"""URDF parser producing the unified RobotModel IR."""

from __future__ import annotations

from collections import deque
from pathlib import Path

import numpy as np
from lxml import etree

from robotdiff.exceptions import ParseError
from robotdiff.models import (
    ControlJointConfig,
    ControlSensorConfig,
    Geometry,
    GeometryKind,
    Joint,
    JointType,
    Link,
    ParseWarning,
    RobotModel,
    Ros2ControlSystem,
    SensorMount,
    SourceFormat,
    Transmission,
    TransmissionActuator,
    TransmissionJoint,
)
from robotdiff.parsers._xml_utils import (
    local_tag,
    parse_float,
    parse_float_vector,
    parse_optional_float_attr,
    parse_urdf_origin,
    parse_xml_bytes,
    parse_xml_file,
    require_attr,
    resolve_mesh_path,
    rpy_to_rotation_matrix,
)

_URDF_JOINT_TYPES = {
    JointType.REVOLUTE,
    JointType.CONTINUOUS,
    JointType.PRISMATIC,
    JointType.FIXED,
    JointType.FLOATING,
    JointType.PLANAR,
}


def parse_urdf(path: str | Path) -> RobotModel:
    """Parse a URDF file into a unified RobotModel."""
    file_path = Path(path)
    root = parse_xml_file(file_path)
    return parse_urdf_element(root, source_path=file_path, source_format=SourceFormat.URDF)


def parse_urdf_string(
    xml_content: str | bytes,
    *,
    source_path: Path | None = None,
    source_format: SourceFormat | str = SourceFormat.URDF,
) -> RobotModel:
    """Parse a URDF XML string or bytes into a unified RobotModel."""
    root = parse_xml_bytes(xml_content, file_path=source_path)
    return parse_urdf_element(root, source_path=source_path, source_format=source_format)


def parse_urdf_element(
    root: etree._Element,
    *,
    source_path: Path | None = None,
    source_format: SourceFormat | str = SourceFormat.URDF,
) -> RobotModel:
    """Parse an lxml <robot> element into a unified RobotModel."""
    if local_tag(root) != "robot":
        raise ParseError(
            f"Expected <robot> root element for URDF, found <{local_tag(root)}>",
            file_path=source_path,
            line=root.sourceline,
        )

    robot_name = root.get("name", "unnamed_robot").strip() or "unnamed_robot"
    base_dir = source_path.resolve().parent if source_path is not None else None
    warnings: list[ParseWarning] = []

    materials = _parse_materials(root, file_path=source_path)
    links: dict[str, Link] = {}
    joints: dict[str, Joint] = {}
    sensors: list[SensorMount] = []

    for elem in root.findall("link"):
        link = _parse_link(
            elem,
            base_dir=base_dir,
            materials=materials,
            warnings=warnings,
            file_path=source_path,
        )
        if link.name in links:
            raise ParseError(
                f"Duplicate link name '{link.name}'",
                file_path=source_path,
                line=elem.sourceline,
            )
        links[link.name] = link
        for idx, sensor_elem in enumerate(elem.findall("sensor")):
            sensors.append(
                _parse_urdf_sensor(
                    sensor_elem,
                    parent_link=link.name,
                    fallback_name=f"{link.name}_sensor_{idx}",
                    file_path=source_path,
                )
            )

    for elem in root.findall("joint"):
        joint = _parse_joint(elem, links=links, file_path=source_path)
        if joint.name in joints:
            raise ParseError(
                f"Duplicate joint name '{joint.name}'",
                file_path=source_path,
                line=elem.sourceline,
            )
        joints[joint.name] = joint

    root_link = determine_root_link(links, joints)
    _parse_gazebo_sensors(
        root,
        links=links,
        joints=joints,
        root_link=root_link,
        sensors=sensors,
        warnings=warnings,
        file_path=source_path,
    )

    ros2_controls = _parse_ros2_controls(root, file_path=source_path)
    transmissions = _parse_transmissions(root, file_path=source_path)

    return RobotModel(
        name=robot_name,
        source_format=SourceFormat(source_format),
        links=links,
        joints=joints,
        root_link=root_link,
        source_path=source_path,
        warnings=warnings,
        sensors=sensors,
        ros2_controls=ros2_controls,
        transmissions=transmissions,
    )


def _parse_materials(
    root: etree._Element,
    *,
    file_path: Path | None,
) -> dict[str, tuple[float, float, float, float]]:
    materials: dict[str, tuple[float, float, float, float]] = {}
    for mat_elem in root.findall("material"):
        name = mat_elem.get("name")
        color_elem = mat_elem.find("color")
        if name and color_elem is not None and color_elem.get("rgba"):
            rgba = parse_float_vector(
                color_elem.get("rgba", ""),
                expected_len=4,
                field_name="color@rgba",
                elem=color_elem,
                file_path=file_path,
            )
            materials[name.strip()] = (rgba[0], rgba[1], rgba[2], rgba[3])
    return materials


def _parse_link(
    elem: etree._Element,
    *,
    base_dir: Path | None,
    materials: dict[str, tuple[float, float, float, float]],
    warnings: list[ParseWarning],
    file_path: Path | None,
) -> Link:
    name = require_attr(elem, "name", file_path=file_path)

    mass = 0.0
    com_local = np.zeros(3, dtype=np.float64)
    inertia_local = np.zeros((3, 3), dtype=np.float64)
    has_inertial = False

    inertial_elem = elem.find("inertial")
    if inertial_elem is not None:
        has_inertial = True
        xyz, rpy = parse_urdf_origin(inertial_elem, file_path=file_path)
        com_local = xyz

        mass_elem = inertial_elem.find("mass")
        if mass_elem is not None:
            mass_raw = require_attr(mass_elem, "value", file_path=file_path)
            mass = parse_float(
                mass_raw,
                field_name="mass@value",
                elem=mass_elem,
                file_path=file_path,
            )

        inertia_elem = inertial_elem.find("inertia")
        if inertia_elem is not None:
            ixx = parse_float(
                require_attr(inertia_elem, "ixx", file_path=file_path),
                field_name="inertia@ixx",
                elem=inertia_elem,
                file_path=file_path,
            )
            iyy = parse_float(
                require_attr(inertia_elem, "iyy", file_path=file_path),
                field_name="inertia@iyy",
                elem=inertia_elem,
                file_path=file_path,
            )
            izz = parse_float(
                require_attr(inertia_elem, "izz", file_path=file_path),
                field_name="inertia@izz",
                elem=inertia_elem,
                file_path=file_path,
            )
            ixy = parse_optional_float_attr(
                inertia_elem, "ixy", default=0.0, file_path=file_path
            ) or 0.0
            ixz = parse_optional_float_attr(
                inertia_elem, "ixz", default=0.0, file_path=file_path
            ) or 0.0
            iyz = parse_optional_float_attr(
                inertia_elem, "iyz", default=0.0, file_path=file_path
            ) or 0.0

            inertia_inertial = np.array(
                [
                    [ixx, ixy, ixz],
                    [ixy, iyy, iyz],
                    [ixz, iyz, izz],
                ],
                dtype=np.float64,
            )
            # Rotate inertia tensor from inertial frame into link frame (at CoM)
            rot = rpy_to_rotation_matrix(rpy)
            inertia_local = rot @ inertia_inertial @ rot.T

    visuals = [
        _parse_geom_container(
            vis_elem,
            link_name=name,
            base_dir=base_dir,
            materials=materials,
            warnings=warnings,
            file_path=file_path,
        )
        for vis_elem in elem.findall("visual")
    ]
    collisions = [
        _parse_geom_container(
            col_elem,
            link_name=name,
            base_dir=base_dir,
            materials=materials,
            warnings=warnings,
            file_path=file_path,
        )
        for col_elem in elem.findall("collision")
    ]

    return Link(
        name=name,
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
    base_dir: Path | None,
    materials: dict[str, tuple[float, float, float, float]],
    warnings: list[ParseWarning],
    file_path: Path | None,
) -> Geometry:
    xyz, rpy = parse_urdf_origin(container, file_path=file_path)
    geom_elem = container.find("geometry")
    if geom_elem is None:
        raise ParseError(
            f"<{local_tag(container)}> on link '{link_name}' is missing <geometry>",
            file_path=file_path,
            line=container.sourceline,
        )

    rgba: tuple[float, float, float, float] | None = None
    mat_elem = container.find("material")
    if mat_elem is not None:
        color_elem = mat_elem.find("color")
        if color_elem is not None and color_elem.get("rgba") is not None:
            vec = parse_float_vector(
                color_elem.get("rgba", ""),
                expected_len=4,
                field_name="color@rgba",
                elem=color_elem,
                file_path=file_path,
            )
            rgba = (vec[0], vec[1], vec[2], vec[3])
        elif mat_elem.get("name") in materials:
            rgba = materials[mat_elem.get("name", "")]

    shape_children = [child for child in geom_elem if isinstance(child.tag, str)]
    if not shape_children:
        raise ParseError(
            f"<geometry> on link '{link_name}' contains no shape element",
            file_path=file_path,
            line=geom_elem.sourceline,
        )
    shape = shape_children[0]
    shape_tag = local_tag(shape)
    geom_name = container.get("name")

    if shape_tag == "box":
        dims = parse_float_vector(
            require_attr(shape, "size", file_path=file_path),
            expected_len=3,
            field_name="box@size",
            elem=shape,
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

    if shape_tag == "cylinder":
        radius = parse_float(
            require_attr(shape, "radius", file_path=file_path),
            field_name="cylinder@radius",
            elem=shape,
            file_path=file_path,
        )
        length = parse_float(
            require_attr(shape, "length", file_path=file_path),
            field_name="cylinder@length",
            elem=shape,
            file_path=file_path,
        )
        return Geometry(
            kind=GeometryKind.CYLINDER,
            radius=radius,
            length=length,
            origin_xyz=xyz,
            origin_rpy=rpy,
            name=geom_name,
            material_rgba=rgba,
        )

    if shape_tag == "sphere":
        radius = parse_float(
            require_attr(shape, "radius", file_path=file_path),
            field_name="sphere@radius",
            elem=shape,
            file_path=file_path,
        )
        return Geometry(
            kind=GeometryKind.SPHERE,
            radius=radius,
            origin_xyz=xyz,
            origin_rpy=rpy,
            name=geom_name,
            material_rgba=rgba,
        )

    if shape_tag == "capsule":
        radius = parse_float(
            require_attr(shape, "radius", file_path=file_path),
            field_name="capsule@radius",
            elem=shape,
            file_path=file_path,
        )
        length = parse_float(
            require_attr(shape, "length", file_path=file_path),
            field_name="capsule@length",
            elem=shape,
            file_path=file_path,
        )
        return Geometry(
            kind=GeometryKind.CAPSULE,
            radius=radius,
            length=length,
            origin_xyz=xyz,
            origin_rpy=rpy,
            name=geom_name,
            material_rgba=rgba,
        )

    if shape_tag == "mesh":
        raw_uri = require_attr(shape, "filename", file_path=file_path)
        scale_raw = shape.get("scale")
        scale = (1.0, 1.0, 1.0)
        if scale_raw is not None:
            tokens = scale_raw.strip().split()
            if len(tokens) == 1:
                scalar = parse_float(
                    tokens[0], field_name="mesh@scale", elem=shape, file_path=file_path
                )
                scale = (scalar, scalar, scalar)
            else:
                svec = parse_float_vector(
                    scale_raw,
                    expected_len=3,
                    field_name="mesh@scale",
                    elem=shape,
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
        f"Unsupported geometry element <{shape_tag}> on link '{link_name}'",
        file_path=file_path,
        line=shape.sourceline,
    )


def _parse_joint(
    elem: etree._Element,
    *,
    links: dict[str, Link],
    file_path: Path | None,
) -> Joint:
    name = require_attr(elem, "name", file_path=file_path)
    raw_type = require_attr(elem, "type", file_path=file_path)
    try:
        joint_type = JointType(raw_type)
    except ValueError as exc:
        raise ParseError(
            f"Unsupported URDF joint type '{raw_type}' on joint '{name}'",
            file_path=file_path,
            line=elem.sourceline,
        ) from exc
    if joint_type not in _URDF_JOINT_TYPES:
        raise ParseError(
            f"Joint type '{raw_type}' is not valid in URDF on joint '{name}'",
            file_path=file_path,
            line=elem.sourceline,
        )

    parent_elem = elem.find("parent")
    if parent_elem is None:
        raise ParseError(
            f"Joint '{name}' is missing <parent> element",
            file_path=file_path,
            line=elem.sourceline,
        )
    parent = require_attr(parent_elem, "link", file_path=file_path)
    if parent not in links:
        if parent == "world":
            links["world"] = Link(name="world", mass=0.0, has_inertial=False)
        else:
            raise ParseError(
                f"Joint '{name}' references unknown parent link '{parent}'",
                file_path=file_path,
                line=parent_elem.sourceline,
            )

    child_elem = elem.find("child")
    if child_elem is None:
        raise ParseError(
            f"Joint '{name}' is missing <child> element",
            file_path=file_path,
            line=elem.sourceline,
        )
    child = require_attr(child_elem, "link", file_path=file_path)
    if child not in links:
        raise ParseError(
            f"Joint '{name}' references unknown child link '{child}'",
            file_path=file_path,
            line=child_elem.sourceline,
        )

    xyz, rpy = parse_urdf_origin(elem, file_path=file_path)

    axis = np.array([1.0, 0.0, 0.0], dtype=np.float64)
    axis_elem = elem.find("axis")
    if axis_elem is not None and axis_elem.get("xyz") is not None:
        axis = np.array(
            parse_float_vector(
                axis_elem.get("xyz", ""),
                expected_len=3,
                field_name="axis@xyz",
                elem=axis_elem,
                file_path=file_path,
            ),
            dtype=np.float64,
        )

    lower: float | None = None
    upper: float | None = None
    effort: float | None = None
    velocity: float | None = None
    limit_elem = elem.find("limit")
    if limit_elem is not None:
        lower = parse_optional_float_attr(limit_elem, "lower", file_path=file_path)
        upper = parse_optional_float_attr(limit_elem, "upper", file_path=file_path)
        effort = parse_optional_float_attr(limit_elem, "effort", file_path=file_path)
        velocity = parse_optional_float_attr(limit_elem, "velocity", file_path=file_path)

    damping: float | None = None
    friction: float | None = None
    dynamics_elem = elem.find("dynamics")
    if dynamics_elem is not None:
        damping = parse_optional_float_attr(dynamics_elem, "damping", file_path=file_path)
        friction = parse_optional_float_attr(dynamics_elem, "friction", file_path=file_path)

    mimic_joint: str | None = None
    mimic_multiplier = 1.0
    mimic_offset = 0.0
    mimic_elem = elem.find("mimic")
    if mimic_elem is not None:
        mimic_joint = require_attr(mimic_elem, "joint", file_path=file_path)
        mult_val = parse_optional_float_attr(mimic_elem, "multiplier", file_path=file_path)
        off_val = parse_optional_float_attr(mimic_elem, "offset", file_path=file_path)
        if mult_val is not None:
            mimic_multiplier = mult_val
        if off_val is not None:
            mimic_offset = off_val

    return Joint(
        name=name,
        joint_type=joint_type,
        parent=parent,
        child=child,
        origin_xyz=xyz,
        origin_rpy=rpy,
        axis=axis,
        lower=lower,
        upper=upper,
        effort=effort,
        velocity=velocity,
        damping=damping,
        friction=friction,
        mimic_joint=mimic_joint,
        mimic_multiplier=mimic_multiplier,
        mimic_offset=mimic_offset,
        source_line=elem.sourceline,
    )


def determine_root_link(links: dict[str, Link], joints: dict[str, Joint]) -> str | None:
    """Identify the primary root link (zero in-degree, preferring largest connected subtree)."""
    if not links:
        return None

    in_degree: dict[str, int] = dict.fromkeys(links, 0)
    children_map: dict[str, list[str]] = {name: [] for name in links}
    for joint in joints.values():
        if joint.child in in_degree:
            in_degree[joint.child] += 1
        if joint.parent in children_map:
            children_map[joint.parent].append(joint.child)

    roots = [name for name, deg in in_degree.items() if deg == 0]
    if not roots:
        # Fallback if cyclic graph: pick first declared link
        return next(iter(links))
    if len(roots) == 1:
        return roots[0]

    def _subtree_size(start: str) -> int:
        seen = {start}
        queue: deque[str] = deque([start])
        while queue:
            curr = queue.popleft()
            for nxt in children_map.get(curr, ()):
                if nxt not in seen:
                    seen.add(nxt)
                    queue.append(nxt)
        return len(seen)

    return max(roots, key=_subtree_size)


def _parse_gazebo_sensors(
    root: etree._Element,
    *,
    links: dict[str, Link],
    joints: dict[str, Joint],
    root_link: str | None,
    sensors: list[SensorMount],
    warnings: list[ParseWarning],
    file_path: Path | None,
) -> None:
    for g_elem in root.findall("gazebo"):
        sensor_elems = g_elem.findall("sensor")
        if not sensor_elems:
            continue
        raw_ref = (g_elem.get("reference") or "").strip()
        if not raw_ref:
            parent_link = root_link or ""
        elif raw_ref in links:
            parent_link = raw_ref
        elif raw_ref in joints:
            parent_link = joints[raw_ref].child
        else:
            warnings.append(
                ParseWarning(
                    message=f"<gazebo reference='{raw_ref}'> does not match any link or joint",
                    line=g_elem.sourceline,
                    code="unknown_sensor_parent",
                )
            )
            continue

        if not parent_link:
            continue

        for idx, s_elem in enumerate(sensor_elems):
            sensors.append(
                _parse_urdf_sensor(
                    s_elem,
                    parent_link=parent_link,
                    fallback_name=f"{parent_link}_sensor_{idx}",
                    file_path=file_path,
                )
            )


def _parse_urdf_sensor(
    sensor_elem: etree._Element,
    *,
    parent_link: str,
    fallback_name: str,
    file_path: Path | None,
) -> SensorMount:
    name = (sensor_elem.get("name") or fallback_name).strip() or fallback_name
    kind = (sensor_elem.get("type") or "sensor").strip().lower() or "sensor"

    xyz = np.zeros(3, dtype=np.float64)
    rpy = np.zeros(3, dtype=np.float64)
    if sensor_elem.find("origin") is not None:
        xyz, rpy = parse_urdf_origin(sensor_elem, file_path=file_path)
    elif (pose_elem := sensor_elem.find("pose")) is not None and (pose_elem.text or "").strip():
        vals = parse_float_vector(
            pose_elem.text or "",
            expected_len=6,
            field_name="sensor/pose",
            elem=pose_elem,
            file_path=file_path,
        )
        xyz = np.array(vals[:3], dtype=np.float64)
        rpy = np.array(vals[3:], dtype=np.float64)

    return SensorMount(
        name=name,
        kind=kind,
        parent_link=parent_link,
        origin_xyz=xyz,
        origin_rpy=rpy,
        source_line=sensor_elem.sourceline,
    )


def _parse_param_dict(
    container: etree._Element,
    *,
    file_path: Path | None,
) -> dict[str, str]:
    params: dict[str, str] = {}
    for param_elem in container.findall("param"):
        pname = require_attr(param_elem, "name", file_path=file_path)
        if param_elem.text is not None and param_elem.text.strip():
            pval = param_elem.text.strip()
        else:
            pval = (param_elem.get("value") or "").strip()
        params[pname] = pval
    return params


def _parse_control_interfaces(
    joint_elem: etree._Element,
    *,
    tag: str,
    prefix: str,
    initial_values: dict[str, float],
    interface_params: dict[str, dict[str, str]],
    override_initial: bool,
    file_path: Path | None,
) -> list[str]:
    names: list[str] = []
    for iface_elem in joint_elem.findall(tag):
        iface_name = require_attr(iface_elem, "name", file_path=file_path)
        if iface_name not in names:
            names.append(iface_name)
        params = _parse_param_dict(iface_elem, file_path=file_path)
        if params:
            interface_params[f"{prefix}:{iface_name}"] = params
        raw_init = params.get("initial_value")
        if raw_init is None:
            raw_init = iface_elem.get("initial_value")
        if raw_init is not None and raw_init.strip():
            val = parse_float(
                raw_init,
                field_name=f"{tag}/initial_value",
                elem=iface_elem,
                file_path=file_path,
            )
            if override_initial or iface_name not in initial_values:
                initial_values[iface_name] = val
    return names


def _parse_ros2_controls(
    root: etree._Element,
    *,
    file_path: Path | None,
) -> list[Ros2ControlSystem]:
    systems: list[Ros2ControlSystem] = []
    for idx, rc_elem in enumerate(root.findall("ros2_control")):
        name = (rc_elem.get("name") or "").strip() or f"ros2_control_{idx}"
        control_type = (rc_elem.get("type") or "system").strip().lower() or "system"

        hardware_plugin: str | None = None
        hardware_params = _parse_param_dict(rc_elem, file_path=file_path)
        hw_elem = rc_elem.find("hardware")
        if hw_elem is not None:
            plugin_elem = hw_elem.find("plugin")
            if plugin_elem is not None and (plugin_elem.text or "").strip():
                hardware_plugin = (plugin_elem.text or "").strip()
            hardware_params.update(_parse_param_dict(hw_elem, file_path=file_path))

        joints: dict[str, ControlJointConfig] = {}
        for j_elem in rc_elem.findall("joint"):
            jname = require_attr(j_elem, "name", file_path=file_path)
            initial_values: dict[str, float] = {}
            interface_params: dict[str, dict[str, str]] = {}

            cmd_ifaces = _parse_control_interfaces(
                j_elem,
                tag="command_interface",
                prefix="command",
                initial_values=initial_values,
                interface_params=interface_params,
                override_initial=False,
                file_path=file_path,
            )
            state_ifaces = _parse_control_interfaces(
                j_elem,
                tag="state_interface",
                prefix="state",
                initial_values=initial_values,
                interface_params=interface_params,
                override_initial=True,
                file_path=file_path,
            )

            j_params = _parse_param_dict(j_elem, file_path=file_path)
            mimic_joint = j_params.pop("mimic", None) or j_params.pop("mimic_joint", None)
            mimic_multiplier = 1.0
            mimic_offset = 0.0
            if "multiplier" in j_params:
                raw_mult = j_params.pop("multiplier")
                if raw_mult:
                    mimic_multiplier = parse_float(
                        raw_mult,
                        field_name="ros2_control/joint/multiplier",
                        elem=j_elem,
                        file_path=file_path,
                    )
            if "offset" in j_params:
                raw_off = j_params.pop("offset")
                if raw_off:
                    mimic_offset = parse_float(
                        raw_off,
                        field_name="ros2_control/joint/offset",
                        elem=j_elem,
                        file_path=file_path,
                    )
            if (mimic_elem := j_elem.find("mimic")) is not None:
                mimic_joint = require_attr(mimic_elem, "joint", file_path=file_path)
                mult_attr = parse_optional_float_attr(mimic_elem, "multiplier", file_path=file_path)
                off_attr = parse_optional_float_attr(mimic_elem, "offset", file_path=file_path)
                if mult_attr is not None:
                    mimic_multiplier = mult_attr
                if off_attr is not None:
                    mimic_offset = off_attr

            if "initial_value" in j_params:
                raw_j_init = j_params.pop("initial_value")
                if raw_j_init:
                    init_key = state_ifaces[0] if state_ifaces else "position"
                    initial_values.setdefault(
                        init_key,
                        parse_float(
                            raw_j_init,
                            field_name="ros2_control/joint/initial_value",
                            elem=j_elem,
                            file_path=file_path,
                        ),
                    )

            joints[jname] = ControlJointConfig(
                name=jname,
                command_interfaces=cmd_ifaces,
                state_interfaces=state_ifaces,
                initial_values=initial_values,
                mimic_joint=mimic_joint.strip() if mimic_joint else None,
                mimic_multiplier=mimic_multiplier,
                mimic_offset=mimic_offset,
                params=j_params,
                interface_params=interface_params,
                source_line=j_elem.sourceline,
            )

        sensors: dict[str, ControlSensorConfig] = {}
        for s_elem in rc_elem.findall("sensor"):
            sname = require_attr(s_elem, "name", file_path=file_path)
            s_states = [
                require_attr(si, "name", file_path=file_path)
                for si in s_elem.findall("state_interface")
            ]
            s_params = _parse_param_dict(s_elem, file_path=file_path)
            sensors[sname] = ControlSensorConfig(
                name=sname,
                state_interfaces=s_states,
                params=s_params,
                source_line=s_elem.sourceline,
            )

        systems.append(
            Ros2ControlSystem(
                name=name,
                control_type=control_type,
                hardware_plugin=hardware_plugin,
                hardware_params=hardware_params,
                joints=joints,
                sensors=sensors,
                source_line=rc_elem.sourceline,
            )
        )
    return systems


def _parse_optional_reduction(
    elem: etree._Element,
    *,
    file_path: Path | None,
) -> float | None:
    for tag in ("mechanicalReduction", "mechanical_reduction"):
        red_elem = elem.find(tag)
        if red_elem is not None and (red_elem.text or "").strip():
            return parse_float(
                red_elem.text or "",
                field_name=tag,
                elem=red_elem,
                file_path=file_path,
            )
    return None


def _parse_hardware_interfaces(container: etree._Element) -> list[str]:
    ifaces: list[str] = []
    for hi_elem in container.findall("hardwareInterface"):
        text = (hi_elem.text or "").strip()
        if text and text not in ifaces:
            ifaces.append(text)
    return ifaces


def _parse_transmissions(
    root: etree._Element,
    *,
    file_path: Path | None,
) -> list[Transmission]:
    tr_elems = list(root.findall("transmission"))
    for rc_elem in root.findall("ros2_control"):
        tr_elems.extend(rc_elem.findall("transmission"))

    transmissions: list[Transmission] = []
    for idx, tr_elem in enumerate(tr_elems):
        tname = (tr_elem.get("name") or "").strip() or f"transmission_{idx}"
        type_elem = tr_elem.find("type")
        if type_elem is None:
            type_elem = tr_elem.find("plugin")
        tr_type = (
            (type_elem.text or "").strip() or None if type_elem is not None else None
        )
        tr_reduction = _parse_optional_reduction(tr_elem, file_path=file_path)

        t_joints: list[TransmissionJoint] = []
        joint_reductions: list[float | None] = []
        for j_elem in tr_elem.findall("joint"):
            jname = require_attr(j_elem, "name", file_path=file_path)
            t_joints.append(
                TransmissionJoint(
                    name=jname,
                    hardware_interfaces=_parse_hardware_interfaces(j_elem),
                    role=(j_elem.get("role") or "").strip() or None,
                    source_line=j_elem.sourceline,
                )
            )
            joint_reductions.append(_parse_optional_reduction(j_elem, file_path=file_path))

        t_actuators: list[TransmissionActuator] = []
        act_elems = tr_elem.findall("actuator")
        for a_idx, a_elem in enumerate(act_elems):
            raw_aname = (a_elem.get("name") or "").strip()
            aname = raw_aname or (
                f"{tname}_actuator" if len(act_elems) == 1 else f"{tname}_actuator_{a_idx}"
            )
            red = _parse_optional_reduction(a_elem, file_path=file_path)
            if red is None and a_idx < len(joint_reductions):
                red = joint_reductions[a_idx]
            if red is None:
                red = tr_reduction
            t_actuators.append(
                TransmissionActuator(
                    name=aname,
                    hardware_interfaces=_parse_hardware_interfaces(a_elem),
                    mechanical_reduction=red,
                    role=(a_elem.get("role") or "").strip() or None,
                    source_line=a_elem.sourceline,
                )
            )

        transmissions.append(
            Transmission(
                name=tname,
                transmission_type=tr_type,
                joints=t_joints,
                actuators=t_actuators,
                source_line=tr_elem.sourceline,
            )
        )
    return transmissions
