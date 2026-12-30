"""MuJoCo MJCF (.xml) parser producing the unified RobotModel IR."""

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
    resolve_mesh_path,
    rotation_matrix_to_rpy,
)
from robotdiff.parsers.urdf_parser import determine_root_link

_ORIENTATION_ATTRS = ("quat", "axisangle", "euler", "xyaxes", "zaxis")


@dataclass(slots=True)
class _CompilerConfig:
    angle_degrees: bool = True
    eulerseq: str = "xyz"
    meshdir: Path | None = None
    strippath: bool = False
    autolimits: bool = True
    inertiafromgeom: str = "auto"
    inertiagrouprange: tuple[int, int] = (0, 5)


_ACTUATOR_TAGS = frozenset(
    {
        "motor",
        "position",
        "velocity",
        "intvelocity",
        "damper",
        "cylinder",
        "muscle",
        "adhesion",
        "general",
    }
)


@dataclass(slots=True)
class _MeshAsset:
    name: str
    raw_file: str
    scale: tuple[float, float, float]
    vertices: NDArray[np.float64] | None = None
    faces: NDArray[np.int64] | None = None
    inertia_mode: str = "legacy"
    refpos: tuple[float, float, float] = (0.0, 0.0, 0.0)
    refquat: tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0)


@dataclass
class _DefaultClass:
    geom: dict[str, str] = field(default_factory=dict)
    joint: dict[str, str] = field(default_factory=dict)
    mesh: dict[str, str] = field(default_factory=dict)
    actuator: dict[str, str] = field(default_factory=dict)
    site: dict[str, str] = field(default_factory=dict)
    camera: dict[str, str] = field(default_factory=dict)
    tendon: dict[str, str] = field(default_factory=dict)


@dataclass
class _MjcfContext:
    compiler: _CompilerConfig
    defaults: dict[str, _DefaultClass]
    meshes: dict[str, _MeshAsset]
    materials: dict[str, tuple[float, float, float, float]]
    actuator_efforts: dict[str, float]
    base_dir: Path | None
    file_path: Path | None
    warnings: list[ParseWarning] = field(default_factory=list)
    links: dict[str, Link] = field(default_factory=dict)
    joints: dict[str, Joint] = field(default_factory=dict)
    sensors: list[SensorMount] = field(default_factory=list)
    mesh_mass_cache: dict[
        tuple[str, bool], tuple[float, NDArray[np.float64], NDArray[np.float64], bool]
    ] = field(default_factory=dict)


def parse_mjcf(path: str | Path) -> RobotModel:
    """Parse a MuJoCo MJCF XML file into a unified RobotModel."""
    file_path = Path(path)
    return parse_mjcf_element(parse_xml_file(file_path), source_path=file_path)


def parse_mjcf_string(xml_content: str | bytes, *, source_path: Path | None = None) -> RobotModel:
    """Parse a MuJoCo MJCF XML string or bytes into a unified RobotModel."""
    return parse_mjcf_element(
        parse_xml_bytes(xml_content, file_path=source_path),
        source_path=source_path,
    )


def parse_mjcf_element(root: etree._Element, *, source_path: Path | None = None) -> RobotModel:
    """Parse an lxml <mujoco> element into a unified RobotModel."""
    if local_tag(root) != "mujoco":
        raise ParseError(
            f"Expected <mujoco> root element for MJCF, found <{local_tag(root)}>",
            file_path=source_path,
            line=root.sourceline,
        )

    robot_name = root.get("model", "unnamed_robot").strip() or "unnamed_robot"
    base_dir = source_path.resolve().parent if source_path is not None else None
    include_stack = {source_path.resolve()} if source_path is not None else set()
    _expand_mjcf_includes(
        root,
        current_dir=base_dir,
        include_stack=include_stack,
        file_path=source_path,
    )
    warnings: list[ParseWarning] = []
    for equality in root.findall("equality"):
        constraints = [child for child in equality if isinstance(child.tag, str)]
        if constraints:
            warnings.append(
                ParseWarning(
                    message=(
                        "MJCF equality constraints are not modeled; constrained "
                        "kinematics and dynamics may differ from MuJoCo"
                    ),
                    line=equality.sourceline,
                    code="unsupported_mjcf_equality_constraints",
                )
            )

    compiler = _parse_compiler(root, base_dir=base_dir, file_path=source_path, warnings=warnings)
    defaults = _parse_defaults(root)
    meshes, materials = _parse_assets(
        root, compiler=compiler, defaults=defaults, file_path=source_path
    )
    actuator_efforts = _parse_actuator_efforts(root, defaults=defaults, file_path=source_path)

    worldbodies = root.findall("worldbody")
    if not worldbodies:
        raise ParseError(
            "MJCF file is missing <worldbody> element",
            file_path=source_path,
            line=root.sourceline,
        )

    ctx = _MjcfContext(
        compiler=compiler,
        defaults=defaults,
        meshes=meshes,
        materials=materials,
        actuator_efforts=actuator_efforts,
        base_dir=base_dir,
        file_path=source_path,
        warnings=warnings,
    )

    world_vis: list[Geometry] = []
    world_col: list[Geometry] = []
    world_sensors: list[SensorMount] = []
    top_bodies: list[etree._Element] = []
    for wb in worldbodies:
        vis_part, col_part, _, _ = _parse_geoms(
            wb, owner_name="world", childclass=None, ctx=ctx
        )
        world_vis.extend(vis_part)
        world_col.extend(col_part)
        world_sensors.extend(
            _parse_body_sensors(wb, owner_name="world", inherited_class=None, ctx=ctx)
        )
        top_bodies.extend(child for child in wb if local_tag(child) == "body")

    has_top_joints = len(top_bodies) == 1 and any(
        local_tag(c) in ("joint", "freejoint") for c in top_bodies[0]
    )
    has_top_pose = False
    if len(top_bodies) == 1:
        top_pos, top_rot = _parse_pose(
            dict(top_bodies[0].attrib),
            elem=top_bodies[0],
            compiler=ctx.compiler,
            file_path=ctx.file_path,
        )
        has_top_pose = not (
            np.allclose(top_pos, 0.0, atol=1e-12)
            and np.allclose(top_rot, np.eye(3), atol=1e-12)
        )
    need_world_link = (
        bool(world_vis or world_col or world_sensors)
        or len(top_bodies) != 1
        or has_top_joints
        or has_top_pose
    )

    if need_world_link:
        ctx.links["world"] = Link(name="world", visuals=world_vis, collisions=world_col)
        ctx.sensors.extend(world_sensors)
        for idx, body_elem in enumerate(top_bodies):
            _parse_body_tree(
                body_elem,
                parent_name="world",
                inherited_class=None,
                body_index=idx,
                ctx=ctx,
            )
    elif len(top_bodies) == 1:
        _parse_body_tree(
            top_bodies[0],
            parent_name=None,
            inherited_class=None,
            body_index=0,
            ctx=ctx,
        )

    return RobotModel(
        name=robot_name,
        source_format=SourceFormat.MJCF,
        links=ctx.links,
        joints=ctx.joints,
        root_link=determine_root_link(ctx.links, ctx.joints),
        source_path=source_path,
        warnings=ctx.warnings,
        sensors=ctx.sensors,
    )


def _expand_mjcf_includes(
    container: etree._Element,
    *,
    current_dir: Path | None,
    include_stack: set[Path],
    file_path: Path | None,
) -> None:
    """Recursively expand MuJoCo <include file='...'/> elements in document order."""
    include_base = current_dir
    comp_elem = container.find("compiler")
    if (
        comp_elem is not None
        and comp_elem.get("includedir") is not None
        and current_dir is not None
    ):
        raw_incdir = Path(comp_elem.get("includedir", "").strip())
        include_base = (
            raw_incdir if raw_incdir.is_absolute() else (current_dir / raw_incdir)
        ).resolve()

    idx = 0
    while idx < len(container):
        child = container[idx]
        if not isinstance(child.tag, str):
            idx += 1
            continue
        if local_tag(child) == "include":
            raw_file = require_attr(child, "file", file_path=file_path)
            if include_base is None:
                raise ParseError(
                    f"MJCF <include file='{raw_file}'> requires a file-backed model path",
                    file_path=file_path,
                    line=child.sourceline,
                )
            inc_candidate = Path(raw_file.strip())
            inc_path = (
                inc_candidate if inc_candidate.is_absolute() else (include_base / inc_candidate)
            ).resolve()
            if not inc_path.is_file():
                raise ParseError(
                    f"MJCF include file not found: '{raw_file}'",
                    file_path=file_path,
                    line=child.sourceline,
                )
            if inc_path in include_stack:
                raise ParseError(
                    f"Circular MJCF <include> detected for '{raw_file}'",
                    file_path=file_path,
                    line=child.sourceline,
                )

            inc_root = parse_xml_file(inc_path)
            if local_tag(inc_root) not in ("mujoco", "mujocoinclude"):
                raise ParseError(
                    f"Expected <mujoco> or <mujocoinclude> root in included file '{raw_file}', "
                    f"found <{local_tag(inc_root)}>",
                    file_path=inc_path,
                    line=inc_root.sourceline,
                )
            include_stack.add(inc_path)
            try:
                _expand_mjcf_includes(
                    inc_root,
                    current_dir=inc_path.parent,
                    include_stack=include_stack,
                    file_path=inc_path,
                )
            finally:
                include_stack.discard(inc_path)

            spliced = [sub for sub in inc_root if isinstance(sub.tag, str)]
            container.remove(child)
            for offset, sub in enumerate(spliced):
                container.insert(idx + offset, sub)
            idx += len(spliced)
            continue

        _expand_mjcf_includes(
            child,
            current_dir=current_dir,
            include_stack=include_stack,
            file_path=file_path,
        )
        idx += 1


def _parse_compiler(
    root: etree._Element,
    *,
    base_dir: Path | None,
    file_path: Path | None,
    warnings: list[ParseWarning],
) -> _CompilerConfig:
    cfg = _CompilerConfig()
    comp_elem = root.find("compiler")
    if comp_elem is None:
        return cfg

    angle_attr = comp_elem.get("angle")
    if angle_attr is not None:
        norm = angle_attr.strip().lower()
        if norm == "radian":
            cfg.angle_degrees = False
        elif norm == "degree":
            cfg.angle_degrees = True
        else:
            raise ParseError(
                f"Invalid compiler@angle '{angle_attr}', expected 'degree' or 'radian'",
                file_path=file_path,
                line=comp_elem.sourceline,
            )

    if (eulerseq := comp_elem.get("eulerseq")) is not None:
        cfg.eulerseq = eulerseq.strip()

    raw_meshdir = comp_elem.get("meshdir") or comp_elem.get("assetdir")
    if raw_meshdir is not None:
        mdir = Path(raw_meshdir.strip())
        if not mdir.is_absolute() and base_dir is not None:
            mdir = (base_dir / mdir).resolve()
        cfg.meshdir = mdir

    if (strippath := comp_elem.get("strippath")) is not None:
        cfg.strippath = strippath.strip().lower() == "true"

    if (autolimits := comp_elem.get("autolimits")) is not None:
        cfg.autolimits = autolimits.strip().lower() == "true"

    if (inertiafromgeom := comp_elem.get("inertiafromgeom")) is not None:
        cfg.inertiafromgeom = inertiafromgeom.strip().lower()

    if (group_range := comp_elem.get("inertiagrouprange")) is not None:
        values = parse_float_vector(
            group_range, expected_len=2, field_name="compiler@inertiagrouprange",
            elem=comp_elem, file_path=file_path,
        )
        if any(not value.is_integer() for value in values) or values[0] > values[1]:
            raise ParseError("Invalid compiler@inertiagrouprange", file_path=file_path)
        cfg.inertiagrouprange = (int(values[0]), int(values[1]))

    coord = comp_elem.get("coordinate")
    if coord is not None and coord.strip().lower() == "global":
        warnings.append(
            ParseWarning(
                message="MJCF compiler@coordinate='global' is deprecated; poses treated as local",
                line=comp_elem.sourceline,
                code="global_coordinate",
            )
        )

    return cfg


def _parse_defaults(root: etree._Element) -> dict[str, _DefaultClass]:
    defaults: dict[str, _DefaultClass] = {"": _DefaultClass()}

    def _walk(elem: etree._Element, parent_def: _DefaultClass) -> None:
        class_name = elem.get("class", "").strip()
        existing = defaults.get(class_name) if class_name in defaults else parent_def
        current = _DefaultClass(
            geom=dict(existing.geom),
            joint=dict(existing.joint),
            mesh=dict(existing.mesh),
            actuator=dict(existing.actuator),
            site=dict(existing.site),
            camera=dict(existing.camera),
            tendon=dict(existing.tendon),
        )
        for child in elem:
            tag = local_tag(child)
            if tag == "geom":
                current.geom.update(child.attrib)
            elif tag == "joint":
                current.joint.update(child.attrib)
            elif tag == "mesh":
                current.mesh.update(child.attrib)
            elif tag == "site":
                current.site.update(child.attrib)
            elif tag == "camera":
                current.camera.update(child.attrib)
            elif tag == "tendon":
                current.tendon.update(child.attrib)
            elif tag in _ACTUATOR_TAGS:
                current.actuator.update(child.attrib)
        defaults[class_name] = current
        for sub_def in elem.findall("default"):
            _walk(sub_def, current)

    for top_def in root.findall("default"):
        _walk(top_def, defaults[""])
    return defaults


def _effective_attrs(
    elem: etree._Element,
    *,
    elem_kind: str,
    inherited_class: str | None,
    defaults: dict[str, _DefaultClass],
) -> dict[str, str]:
    cls = elem.get("class", inherited_class or "").strip()
    def_obj = defaults.get(cls, defaults.get("", _DefaultClass()))
    if elem_kind == "geom":
        base = dict(def_obj.geom)
    elif elem_kind == "joint":
        base = dict(def_obj.joint)
    elif elem_kind == "mesh":
        base = dict(def_obj.mesh)
    elif elem_kind == "site":
        base = dict(def_obj.site)
    elif elem_kind == "camera":
        base = dict(def_obj.camera)
    elif elem_kind == "tendon":
        base = dict(def_obj.tendon)
    else:
        base = dict(def_obj.actuator)
    if any(key in elem.attrib for key in _ORIENTATION_ATTRS):
        for key in _ORIENTATION_ATTRS:
            base.pop(key, None)
    if elem_kind == "geom" and "mesh" in elem.attrib and "type" not in elem.attrib:
        base.pop("type", None)
        base["type"] = "mesh"
    base.update(elem.attrib)
    return base


def _parse_assets(
    root: etree._Element,
    *,
    compiler: _CompilerConfig,
    defaults: dict[str, _DefaultClass],
    file_path: Path | None,
) -> tuple[dict[str, _MeshAsset], dict[str, tuple[float, float, float, float]]]:
    meshes: dict[str, _MeshAsset] = {}
    materials: dict[str, tuple[float, float, float, float]] = {}

    for asset_elem in root.findall("asset"):
        for mesh_elem in asset_elem.findall("mesh"):
            attrs = _effective_attrs(
                mesh_elem, elem_kind="mesh", inherited_class=None, defaults=defaults
            )
            raw_file = attrs.get("file", "").strip()
            name = attrs.get("name", "").strip() or (Path(raw_file).stem if raw_file else "")
            if not name:
                raise ParseError(
                    "<mesh> inside <asset> requires 'name' or 'file'",
                    file_path=file_path,
                    line=mesh_elem.sourceline,
                )
            if compiler.strippath and raw_file:
                raw_file = Path(raw_file).name

            scale = (1.0, 1.0, 1.0)
            if (scale_raw := attrs.get("scale")) is not None:
                svec = parse_float_vector(
                    scale_raw,
                    expected_len=3,
                    field_name="mesh@scale",
                    elem=mesh_elem,
                    file_path=file_path,
                )
                scale = (svec[0], svec[1], svec[2])

            vertices: NDArray[np.float64] | None = None
            faces: NDArray[np.int64] | None = None
            if (vert_raw := attrs.get("vertex")) is not None and vert_raw.strip():
                vlist = parse_float_vector(
                    vert_raw,
                    expected_len=None,
                    field_name="mesh@vertex",
                    elem=mesh_elem,
                    file_path=file_path,
                )
                if len(vlist) % 3 != 0 or not vlist:
                    raise ParseError(
                        "MJCF mesh@vertex length must be a non-empty multiple of 3",
                        file_path=file_path,
                        line=mesh_elem.sourceline,
                    )
                vertices = np.array(vlist, dtype=np.float64).reshape((-1, 3))
            if (face_raw := attrs.get("face")) is not None and face_raw.strip():
                ftokens = face_raw.strip().split()
                if len(ftokens) % 3 != 0:
                    raise ParseError(
                        "MJCF mesh@face length must be a multiple of 3",
                        file_path=file_path,
                        line=mesh_elem.sourceline,
                    )
                try:
                    faces = np.array([int(t) for t in ftokens], dtype=np.int64).reshape((-1, 3))
                except ValueError as exc:
                    raise ParseError(
                        "Invalid integer index in MJCF mesh@face",
                        file_path=file_path,
                        line=mesh_elem.sourceline,
                    ) from exc

            inertia_mode = (attrs.get("inertia") or "legacy").strip().lower()
            if inertia_mode not in ("legacy", "exact", "convex", "shell"):
                inertia_mode = "legacy"
            refpos = (0.0, 0.0, 0.0)
            if (rp_raw := attrs.get("refpos")) is not None:
                rp_vec = parse_float_vector(
                    rp_raw,
                    expected_len=3,
                    field_name="mesh@refpos",
                    elem=mesh_elem,
                    file_path=file_path,
                )
                refpos = (rp_vec[0], rp_vec[1], rp_vec[2])
            refquat = (1.0, 0.0, 0.0, 0.0)
            if (rq_raw := attrs.get("refquat")) is not None:
                rq_vec = parse_float_vector(
                    rq_raw,
                    expected_len=4,
                    field_name="mesh@refquat",
                    elem=mesh_elem,
                    file_path=file_path,
                )
                refquat = (rq_vec[0], rq_vec[1], rq_vec[2], rq_vec[3])

            meshes[name] = _MeshAsset(
                name=name,
                raw_file=raw_file,
                scale=scale,
                vertices=vertices,
                faces=faces,
                inertia_mode=inertia_mode,
                refpos=refpos,
                refquat=refquat,
            )

        for mat_elem in asset_elem.findall("material"):
            name = mat_elem.get("name", "").strip()
            if name and (rgba_raw := mat_elem.get("rgba")) is not None:
                rvec = parse_float_vector(
                    rgba_raw,
                    expected_len=4,
                    field_name="material@rgba",
                    elem=mat_elem,
                    file_path=file_path,
                )
                materials[name] = (rvec[0], rvec[1], rvec[2], rvec[3])

    return meshes, materials


def _parse_actuator_efforts(
    root: etree._Element,
    *,
    defaults: dict[str, _DefaultClass],
    file_path: Path | None,
) -> dict[str, float]:
    efforts: dict[str, float] = {}
    for act_block in root.findall("actuator"):
        for act_elem in act_block:
            if not isinstance(act_elem.tag, str):
                continue
            attrs = _effective_attrs(
                act_elem,
                elem_kind="actuator",
                inherited_class=None,
                defaults=defaults,
            )
            joint_name = attrs.get("joint")
            if not joint_name:
                continue
            range_str = attrs.get("forcerange")
            if range_str is None and local_tag(act_elem) == "motor":
                range_str = attrs.get("ctrlrange")
            if range_str is not None:
                vals = parse_float_vector(
                    range_str,
                    expected_len=2,
                    field_name="actuator@forcerange",
                    elem=act_elem,
                    file_path=file_path,
                )
                efforts[joint_name] = max(abs(vals[0]), abs(vals[1]))
    return efforts


def _parse_pose(
    attrs: dict[str, str],
    *,
    elem: etree._Element,
    compiler: _CompilerConfig,
    file_path: Path | None,
) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
    pos = np.zeros(3, dtype=np.float64)
    if "pos" in attrs:
        pos = np.array(
            parse_float_vector(
                attrs["pos"],
                expected_len=3,
                field_name="pos",
                elem=elem,
                file_path=file_path,
            ),
            dtype=np.float64,
        )

    present_orients = [k for k in _ORIENTATION_ATTRS if k in attrs]
    if len(present_orients) > 1:
        raise ParseError(
            f"Multiple orientation attributes {present_orients} on <{local_tag(elem)}>",
            file_path=file_path,
            line=elem.sourceline,
        )

    rot = np.eye(3, dtype=np.float64)
    if "quat" in attrs:
        q = parse_float_vector(
            attrs["quat"], expected_len=4, field_name="quat", elem=elem, file_path=file_path
        )
        # MJCF quaternions are scalar-first (w, x, y, z); SciPy expects (x, y, z, w).
        q_xyzw = np.array([q[1], q[2], q[3], q[0]], dtype=np.float64)
        norm = float(np.linalg.norm(q_xyzw))
        if norm < 1e-12:
            raise ParseError(
                "Zero-norm quaternion on element", file_path=file_path, line=elem.sourceline
            )
        rot = Rotation.from_quat(q_xyzw / norm).as_matrix()

    elif "euler" in attrs:
        eul = parse_float_vector(
            attrs["euler"], expected_len=3, field_name="euler", elem=elem, file_path=file_path
        )
        # MuJoCo lowercase sequences denote intrinsic rotations (inverse casing of SciPy).
        rot = Rotation.from_euler(
            compiler.eulerseq.swapcase(), eul, degrees=compiler.angle_degrees
        ).as_matrix()

    elif "axisangle" in attrs:
        aa = parse_float_vector(
            attrs["axisangle"],
            expected_len=4,
            field_name="axisangle",
            elem=elem,
            file_path=file_path,
        )
        axis = np.array(aa[:3], dtype=np.float64)
        norm = float(np.linalg.norm(axis))
        if norm < 1e-12:
            raise ParseError(
                "Zero-norm axis in axisangle", file_path=file_path, line=elem.sourceline
            )
        angle = math.radians(aa[3]) if compiler.angle_degrees else aa[3]
        rot = Rotation.from_rotvec((axis / norm) * angle).as_matrix()

    elif "xyaxes" in attrs:
        vals = parse_float_vector(
            attrs["xyaxes"], expected_len=6, field_name="xyaxes", elem=elem, file_path=file_path
        )
        x_raw = np.array(vals[:3], dtype=np.float64)
        y_raw = np.array(vals[3:], dtype=np.float64)
        x_norm = float(np.linalg.norm(x_raw))
        if x_norm < 1e-12:
            raise ParseError("Zero X axis in xyaxes", file_path=file_path, line=elem.sourceline)
        x_axis = x_raw / x_norm
        y_orth = y_raw - np.dot(y_raw, x_axis) * x_axis
        y_norm = float(np.linalg.norm(y_orth))
        if y_norm < 1e-12:
            raise ParseError(
                "Collinear X and Y axes in xyaxes", file_path=file_path, line=elem.sourceline
            )
        y_axis = y_orth / y_norm
        rot = np.column_stack((x_axis, y_axis, np.cross(x_axis, y_axis)))

    elif "zaxis" in attrs:
        z_raw = np.array(
            parse_float_vector(
                attrs["zaxis"], expected_len=3, field_name="zaxis", elem=elem, file_path=file_path
            ),
            dtype=np.float64,
        )
        rot = _rotation_from_zaxis(z_raw, elem=elem, file_path=file_path)

    return pos, rot


def _rotation_from_zaxis(
    z_vec: NDArray[np.float64],
    *,
    elem: etree._Element,
    file_path: Path | None,
) -> NDArray[np.float64]:
    norm = float(np.linalg.norm(z_vec))
    if norm < 1e-12:
        raise ParseError("Zero vector for zaxis/fromto", file_path=file_path, line=elem.sourceline)
    z_unit = z_vec / norm
    z_ref = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    dot = float(np.clip(np.dot(z_ref, z_unit), -1.0, 1.0))
    if dot > 1.0 - 1e-12:
        return np.eye(3, dtype=np.float64)
    if dot < -1.0 + 1e-12:
        return Rotation.from_rotvec(np.array([math.pi, 0.0, 0.0])).as_matrix()
    cross = np.cross(z_ref, z_unit)
    axis = cross / float(np.linalg.norm(cross))
    return Rotation.from_rotvec(axis * math.acos(dot)).as_matrix()


def _parse_fromto_pose(
    raw_fromto: str,
    *,
    field_name: str,
    elem: etree._Element,
    file_path: Path | None,
) -> tuple[NDArray[np.float64], NDArray[np.float64], float]:
    ft = parse_float_vector(
        raw_fromto,
        expected_len=6,
        field_name=field_name,
        elem=elem,
        file_path=file_path,
    )
    p1 = np.array(ft[:3], dtype=np.float64)
    p2 = np.array(ft[3:], dtype=np.float64)
    diff = p2 - p1
    length = float(np.linalg.norm(diff))
    pos = 0.5 * (p1 + p2)
    rot = _rotation_from_zaxis(diff, elem=elem, file_path=file_path)
    return pos, rot, length


def _parse_body_tree(
    body_elem: etree._Element,
    *,
    parent_name: str | None,
    inherited_class: str | None,
    body_index: int = 0,
    ctx: _MjcfContext,
) -> None:
    raw_name = (body_elem.get("name") or "").strip()
    body_name = raw_name or f"{parent_name or 'world'}_body_{body_index}"
    if body_name in ctx.links:
        raise ParseError(
            f"Duplicate body/link name '{body_name}'",
            file_path=ctx.file_path,
            line=body_elem.sourceline,
        )

    childclass = body_elem.get("childclass") or inherited_class
    body_pos, body_rot = _parse_pose(
        dict(body_elem.attrib),
        elem=body_elem,
        compiler=ctx.compiler,
        file_path=ctx.file_path,
    )
    body_rpy = rotation_matrix_to_rpy(body_rot)

    visuals, collisions, geom_masses, unsupported_geom_mass = _parse_geoms(
        body_elem, owner_name=body_name, childclass=childclass, ctx=ctx
    )

    mass = 0.0
    com_local = np.zeros(3, dtype=np.float64)
    inertia_local = np.zeros((3, 3), dtype=np.float64)
    has_inertial = False

    if (inertial_elem := body_elem.find("inertial")) is not None:
        has_inertial = True
        mass, com_local, inertia_local = _parse_inertial(inertial_elem, ctx=ctx)
        if ctx.compiler.inertiafromgeom == "true" and body_elem.find("geom") is not None:
            ctx.warnings.append(
                ParseWarning(
                    message=(
                        f"MJCF body '{body_name}' uses inertiafromgeom=true; MuJoCo overrides "
                        "the explicit inertial with geometry-derived mass and inertia"
                    ),
                    line=body_elem.sourceline,
                    link_name=body_name,
                    code="unsupported_mjcf_inertiafromgeom_override",
                )
            )
    elif ctx.compiler.inertiafromgeom != "false" and geom_masses:
        has_inertial = True
        mass, com_local, inertia_local = _combine_geom_inertias(geom_masses)

    if (
        inertial_elem is None
        and ctx.compiler.inertiafromgeom != "false"
        and unsupported_geom_mass
    ):
        ctx.warnings.append(
            ParseWarning(
                message=(
                    f"MJCF body '{body_name}' has geometry-derived mass or inertia "
                    "RobotDiff cannot calculate exactly, so total "
                    "mass, CoM, composite inertia, and gravity loads may be incorrect"
                ),
                line=body_elem.sourceline,
                link_name=body_name,
                code="unsupported_mjcf_implicit_geom_mass",
            )
        )

    ctx.links[body_name] = Link(
        name=body_name,
        mass=mass,
        com_local=com_local,
        inertia_local_3x3=inertia_local,
        visuals=visuals,
        collisions=collisions,
        has_inertial=has_inertial,
        source_line=body_elem.sourceline,
    )
    ctx.sensors.extend(
        _parse_body_sensors(body_elem, owner_name=body_name, inherited_class=childclass, ctx=ctx)
    )

    if parent_name is not None:
        _attach_body_joints(
            body_elem,
            parent_name=parent_name,
            body_name=body_name,
            body_pos=body_pos,
            body_rpy=body_rpy,
            childclass=childclass,
            ctx=ctx,
        )

    for idx, child_body in enumerate(body_elem.findall("body")):
        _parse_body_tree(
            child_body,
            parent_name=body_name,
            inherited_class=childclass,
            body_index=idx,
            ctx=ctx,
        )


def _parse_body_sensors(
    container: etree._Element,
    *,
    owner_name: str,
    inherited_class: str | None,
    ctx: _MjcfContext,
) -> list[SensorMount]:
    out: list[SensorMount] = []
    cam_idx = 0
    site_idx = 0
    for child in container:
        if not isinstance(child.tag, str):
            continue
        tag = local_tag(child)
        if tag not in ("camera", "site"):
            continue
        attrs = _effective_attrs(
            child,
            elem_kind=tag,
            inherited_class=inherited_class,
            defaults=ctx.defaults,
        )
        if tag == "site" and "fromto" in attrs:
            pos, rot, _ = _parse_fromto_pose(
                attrs["fromto"], field_name="site@fromto", elem=child, file_path=ctx.file_path
            )
        else:
            pos, rot = _parse_pose(
                attrs, elem=child, compiler=ctx.compiler, file_path=ctx.file_path
            )
        rpy = rotation_matrix_to_rpy(rot)
        if tag == "camera":
            name = attrs.get("name") or f"{owner_name}_camera_{cam_idx}"
            cam_idx += 1
        else:
            name = attrs.get("name") or f"{owner_name}_site_{site_idx}"
            site_idx += 1
        out.append(
            SensorMount(
                name=name.strip(),
                kind=tag,
                parent_link=owner_name,
                origin_xyz=pos,
                origin_rpy=rpy,
                source_line=child.sourceline,
            )
        )
    return out


def _attach_body_joints(
    body_elem: etree._Element,
    *,
    parent_name: str,
    body_name: str,
    body_pos: NDArray[np.float64],
    body_rpy: NDArray[np.float64],
    childclass: str | None,
    ctx: _MjcfContext,
) -> None:
    joint_elems = [c for c in body_elem if local_tag(c) in ("joint", "freejoint")]
    if not joint_elems:
        jname = f"{parent_name}_to_{body_name}_fixed"
        if jname in ctx.joints:
            raise ParseError(
                f"Duplicate generated fixed joint name '{jname}'",
                file_path=ctx.file_path,
                line=body_elem.sourceline,
            )
        ctx.joints[jname] = Joint(
            name=jname,
            joint_type=JointType.FIXED,
            parent=parent_name,
            child=body_name,
            origin_xyz=body_pos,
            origin_rpy=body_rpy,
            source_line=body_elem.sourceline,
        )
        return

    # Chain joints via zero-mass virtual links when a body has multiple joints or joint@pos offsets.
    body_rot = Rotation.from_euler("xyz", body_rpy, degrees=False).as_matrix()
    joint_offsets: list[NDArray[np.float64]] = []
    for j_elem in joint_elems:
        if local_tag(j_elem) == "freejoint":
            joint_offsets.append(np.zeros(3, dtype=np.float64))
            continue
        j_attrs = _effective_attrs(
            j_elem, elem_kind="joint", inherited_class=childclass, defaults=ctx.defaults
        )
        if "pos" in j_attrs:
            joint_offsets.append(
                np.array(
                    parse_float_vector(
                        j_attrs["pos"],
                        expected_len=3,
                        field_name="joint@pos",
                        elem=j_elem,
                        file_path=ctx.file_path,
                    ),
                    dtype=np.float64,
                )
            )
        else:
            joint_offsets.append(np.zeros(3, dtype=np.float64))

    needs_return_offset = bool(np.any(np.abs(joint_offsets[-1]) > 1e-12))
    curr_parent = parent_name
    for idx, (j_elem, jpos) in enumerate(zip(joint_elems, joint_offsets, strict=True)):
        is_first = idx == 0
        is_final_body = (idx == len(joint_elems) - 1) and not needs_return_offset
        next_child = body_name if is_final_body else f"{body_name}__virtual_joint_{idx}"
        if not is_final_body:
            ctx.links[next_child] = Link(name=next_child)
        origin_xyz = body_pos + body_rot @ jpos if is_first else jpos - joint_offsets[idx - 1]
        origin_rpy = body_rpy if is_first else np.zeros(3, dtype=np.float64)
        joint = _parse_mjcf_joint(
            j_elem,
            parent_name=curr_parent,
            child_name=next_child,
            origin_xyz=origin_xyz,
            origin_rpy=origin_rpy,
            inherited_class=childclass,
            ctx=ctx,
        )
        if joint.name in ctx.joints:
            raise ParseError(
                f"Duplicate joint name '{joint.name}'",
                file_path=ctx.file_path,
                line=j_elem.sourceline,
            )
        ctx.joints[joint.name] = joint
        curr_parent = next_child

    if needs_return_offset:
        ret_name = f"{body_name}__joint_offset_fixed"
        ctx.joints[ret_name] = Joint(
            name=ret_name,
            joint_type=JointType.FIXED,
            parent=curr_parent,
            child=body_name,
            origin_xyz=-joint_offsets[-1],
            origin_rpy=np.zeros(3, dtype=np.float64),
            source_line=body_elem.sourceline,
        )


def _parse_inertial(
    elem: etree._Element,
    *,
    ctx: _MjcfContext,
) -> tuple[float, NDArray[np.float64], NDArray[np.float64]]:
    pos, rot = _parse_pose(
        dict(elem.attrib), elem=elem, compiler=ctx.compiler, file_path=ctx.file_path
    )
    mass = parse_float(
        require_attr(elem, "mass", file_path=ctx.file_path),
        field_name="inertial@mass",
        elem=elem,
        file_path=ctx.file_path,
    )

    inertia_mat = np.zeros((3, 3), dtype=np.float64)
    if elem.get("fullinertia") is not None:
        # MJCF order: Ixx, Iyy, Izz, Ixy, Ixz, Iyz.
        vals = parse_float_vector(
            elem.get("fullinertia", ""),
            expected_len=6,
            field_name="inertial@fullinertia",
            elem=elem,
            file_path=ctx.file_path,
        )
        ixx, iyy, izz, ixy, ixz, iyz = vals
        inertia_mat = np.array(
            [[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]],
            dtype=np.float64,
        )
    elif elem.get("diaginertia") is not None:
        vals = parse_float_vector(
            elem.get("diaginertia", ""),
            expected_len=3,
            field_name="inertial@diaginertia",
            elem=elem,
            file_path=ctx.file_path,
        )
        inertia_mat = np.diag(np.array(vals, dtype=np.float64))

    return mass, pos, rot @ inertia_mat @ rot.T


@dataclass(frozen=True, slots=True)
class _GeomInertial:
    mass: float
    com_body: NDArray[np.float64]
    inertia_com_body: NDArray[np.float64]


def _parse_geoms(
    container: etree._Element,
    *,
    owner_name: str,
    childclass: str | None,
    ctx: _MjcfContext,
) -> tuple[list[Geometry], list[Geometry], list[_GeomInertial], bool]:
    visuals: list[Geometry] = []
    collisions: list[Geometry] = []
    geom_inertials: list[_GeomInertial] = []
    unsupported_geom_mass = False

    for geom_elem in container.findall("geom"):
        attrs = _effective_attrs(
            geom_elem,
            elem_kind="geom",
            inherited_class=childclass,
            defaults=ctx.defaults,
        )
        geom = _parse_single_geom(geom_elem, attrs=attrs, owner_name=owner_name, ctx=ctx)
        if geom is None:
            continue

        contype = int(
            parse_float(
                attrs.get("contype", "1"),
                field_name="geom@contype",
                elem=geom_elem,
                file_path=ctx.file_path,
            )
        )
        conaffinity = int(
            parse_float(
                attrs.get("conaffinity", "1"),
                field_name="geom@conaffinity",
                elem=geom_elem,
                file_path=ctx.file_path,
            )
        )
        group = int(
            parse_float(
                attrs.get("group", "0"),
                field_name="geom@group",
                elem=geom_elem,
                file_path=ctx.file_path,
            )
        )
        alpha = geom.material_rgba[3] if geom.material_rgba is not None else 1.0

        is_visual_only = contype == 0 and conaffinity == 0
        is_collision_only = (group == 3 or alpha == 0.0) and not is_visual_only

        if is_visual_only:
            visuals.append(geom)
        elif is_collision_only:
            collisions.append(geom)
        else:
            visuals.append(geom)
            collisions.append(geom)

        if ctx.compiler.inertiafromgeom == "false":
            continue
        if not (ctx.compiler.inertiagrouprange[0] <= group <= ctx.compiler.inertiagrouprange[1]):
            continue

        contrib, supported = _geom_mass_contribution(
            geom,
            geom_elem=geom_elem,
            attrs=attrs,
            ctx=ctx,
        )
        if contrib is not None:
            geom_inertials.append(contrib)
        if not supported:
            unsupported_geom_mass = True

    return visuals, collisions, geom_inertials, unsupported_geom_mass


def _parse_single_geom(
    geom_elem: etree._Element,
    *,
    attrs: dict[str, str],
    owner_name: str,
    ctx: _MjcfContext,
) -> Geometry | None:
    geom_type = attrs.get("type", "sphere").strip().lower()
    geom_name = attrs.get("name")

    rgba: tuple[float, float, float, float] | None = None
    if "rgba" in attrs:
        rvec = parse_float_vector(
            attrs["rgba"],
            expected_len=4,
            field_name="geom@rgba",
            elem=geom_elem,
            file_path=ctx.file_path,
        )
        rgba = (rvec[0], rvec[1], rvec[2], rvec[3])
    elif "material" in attrs and attrs["material"] in ctx.materials:
        rgba = ctx.materials[attrs["material"]]

    if geom_type in ("plane", "hfield", "sdf", "flex"):
        code = "skipped_plane_geom" if geom_type == "plane" else f"skipped_{geom_type}_geom"
        desc = "infinite/plane" if geom_type == "plane" else geom_type
        ctx.warnings.append(
            ParseWarning(
                message=f"Skipping MJCF {desc} geom on '{owner_name}'",
                line=geom_elem.sourceline,
                link_name=owner_name,
                code=code,
            )
        )
        return None

    fromto_len: float | None = None
    if "fromto" in attrs:
        ft = parse_float_vector(
            attrs["fromto"],
            expected_len=6,
            field_name="geom@fromto",
            elem=geom_elem,
            file_path=ctx.file_path,
        )
        p1 = np.array(ft[:3], dtype=np.float64)
        p2 = np.array(ft[3:], dtype=np.float64)
        diff = p2 - p1
        fromto_len = float(np.linalg.norm(diff))
        pos = 0.5 * (p1 + p2)
        rot = _rotation_from_zaxis(diff, elem=geom_elem, file_path=ctx.file_path)
    else:
        pos, rot = _parse_pose(
            attrs, elem=geom_elem, compiler=ctx.compiler, file_path=ctx.file_path
        )
    rpy = rotation_matrix_to_rpy(rot)

    size_vals: list[float] = []
    if "size" in attrs:
        size_vals = parse_float_vector(
            attrs["size"],
            expected_len=None,
            field_name="geom@size",
            elem=geom_elem,
            file_path=ctx.file_path,
        )

    # MJCF primitive sizes specify half-extents / half-lengths.
    if geom_type == "box":
        if fromto_len is not None:
            if not size_vals:
                raise ParseError(
                    "Box geom with fromto requires size",
                    file_path=ctx.file_path,
                    line=geom_elem.sourceline,
                )
            sx = 2.0 * size_vals[0]
            sy = 2.0 * size_vals[1] if len(size_vals) >= 2 else sx
            sz = fromto_len
        else:
            if len(size_vals) != 3:
                raise ParseError(
                    f"Box geom requires 3 size half-extents, got {len(size_vals)}",
                    file_path=ctx.file_path,
                    line=geom_elem.sourceline,
                )
            sx, sy, sz = (2.0 * size_vals[0], 2.0 * size_vals[1], 2.0 * size_vals[2])
        return Geometry(
            kind=GeometryKind.BOX,
            size=(sx, sy, sz),
            origin_xyz=pos,
            origin_rpy=rpy,
            name=geom_name,
            material_rgba=rgba,
        )

    if geom_type == "sphere":
        if not size_vals:
            raise ParseError(
                "Sphere geom requires size radius",
                file_path=ctx.file_path,
                line=geom_elem.sourceline,
            )
        return Geometry(
            kind=GeometryKind.SPHERE,
            radius=size_vals[0],
            origin_xyz=pos,
            origin_rpy=rpy,
            name=geom_name,
            material_rgba=rgba,
        )

    if geom_type in ("cylinder", "capsule"):
        kind = GeometryKind.CYLINDER if geom_type == "cylinder" else GeometryKind.CAPSULE
        if fromto_len is not None:
            if not size_vals:
                raise ParseError(
                    f"{geom_type} geom with fromto requires size radius",
                    file_path=ctx.file_path,
                    line=geom_elem.sourceline,
                )
            radius, length = size_vals[0], fromto_len
        else:
            if len(size_vals) < 2:
                raise ParseError(
                    f"{geom_type} geom requires 2 size values (radius, half-length)",
                    file_path=ctx.file_path,
                    line=geom_elem.sourceline,
                )
            radius, length = size_vals[0], 2.0 * size_vals[1]
        return Geometry(
            kind=kind,
            radius=radius,
            length=length,
            origin_xyz=pos,
            origin_rpy=rpy,
            name=geom_name,
            material_rgba=rgba,
        )

    if geom_type == "ellipsoid":
        if len(size_vals) != 3:
            raise ParseError(
                f"Ellipsoid geom requires 3 radii, got {len(size_vals)}",
                file_path=ctx.file_path,
                line=geom_elem.sourceline,
            )
        if math.isclose(size_vals[0], size_vals[1]) and math.isclose(size_vals[1], size_vals[2]):
            return Geometry(
                kind=GeometryKind.SPHERE,
                radius=size_vals[0],
                origin_xyz=pos,
                origin_rpy=rpy,
                name=geom_name,
                material_rgba=rgba,
            )
        ctx.warnings.append(
            ParseWarning(
                message=f"Approximating MJCF ellipsoid geom on '{owner_name}' by bounding box",
                line=geom_elem.sourceline,
                link_name=owner_name,
                code="approximated_ellipsoid",
            )
        )
        return Geometry(
            kind=GeometryKind.BOX,
            size=(2.0 * size_vals[0], 2.0 * size_vals[1], 2.0 * size_vals[2]),
            origin_xyz=pos,
            origin_rpy=rpy,
            name=geom_name,
            material_rgba=rgba,
        )

    if geom_type == "mesh":
        mesh_ref = attrs.get("mesh", "").strip()
        if not mesh_ref:
            raise ParseError(
                f"Mesh geom on '{owner_name}' missing 'mesh' attribute",
                file_path=ctx.file_path,
                line=geom_elem.sourceline,
            )
        asset = ctx.meshes.get(mesh_ref)
        if asset is None:
            raise ParseError(
                f"Mesh geom on '{owner_name}' references unknown asset mesh '{mesh_ref}'",
                file_path=ctx.file_path,
                line=geom_elem.sourceline,
            )
        if asset.vertices is not None and not asset.raw_file:
            return Geometry(
                kind=GeometryKind.MESH,
                mesh_path=None,
                scale=asset.scale,
                origin_xyz=pos,
                origin_rpy=rpy,
                name=geom_name,
                mesh_exists=True,
                mesh_raw_uri=f"inline:{mesh_ref}",
                material_rgba=rgba,
                mesh_vertices=asset.vertices,
                mesh_faces=asset.faces,
                source_line=geom_elem.sourceline,
            )
        extra_dirs = [ctx.compiler.meshdir] if ctx.compiler.meshdir is not None else []
        resolved, exists = resolve_mesh_path(
            asset.raw_file, base_dir=ctx.base_dir, extra_dirs=extra_dirs
        )
        if not exists:
            ctx.warnings.append(
                ParseWarning(
                    message=f"Mesh file not found for link '{owner_name}': '{asset.raw_file}'",
                    line=geom_elem.sourceline,
                    link_name=owner_name,
                    code="missing_mesh",
                )
            )
        return Geometry(
            kind=GeometryKind.MESH,
            mesh_path=resolved,
            scale=asset.scale,
            origin_xyz=pos,
            origin_rpy=rpy,
            name=geom_name,
            mesh_exists=exists,
            mesh_raw_uri=asset.raw_file,
            material_rgba=rgba,
            mesh_vertices=asset.vertices,
            mesh_faces=asset.faces,
            source_line=geom_elem.sourceline,
        )

    raise ParseError(
        f"Unsupported MJCF geom type '{geom_type}' on body '{owner_name}'",
        file_path=ctx.file_path,
        line=geom_elem.sourceline,
    )


def _geom_mass_contribution(
    geom: Geometry,
    *,
    geom_elem: etree._Element,
    attrs: dict[str, str],
    ctx: _MjcfContext,
) -> tuple[_GeomInertial | None, bool]:
    explicit_mass: float | None = None
    density = 1000.0
    if "mass" in attrs:
        explicit_mass = parse_float(
            attrs["mass"],
            field_name="geom@mass",
            elem=geom_elem,
            file_path=ctx.file_path,
        )
        if explicit_mass <= 0.0:
            return None, True
    else:
        density = parse_float(
            attrs.get("density", "1000"),
            field_name="geom@density",
            elem=geom_elem,
            file_path=ctx.file_path,
        )
        if density <= 0.0:
            return None, True

    shell_flag = attrs.get("shellinertia", "false").strip().lower() == "true"
    geom_type = attrs.get("type", "sphere").strip().lower()
    rot = Rotation.from_euler("xyz", geom.origin_rpy, degrees=False).as_matrix()

    if geom.kind == GeometryKind.MESH:
        mesh_ref = attrs.get("mesh", "").strip()
        unit_measure, com_local, unit_inertia, ok = _mjcf_mesh_unit_mass_props(
            geom, mesh_ref=mesh_ref, shell_override=shell_flag, ctx=ctx
        )
        if not ok or unit_measure <= 0.0:
            if explicit_mass is not None:
                return _GeomInertial(
                    mass=explicit_mass,
                    com_body=geom.origin_xyz.copy(),
                    inertia_com_body=np.zeros((3, 3), dtype=np.float64),
                ), False
            return None, False
        mass = explicit_mass if explicit_mass is not None else density * unit_measure
        scale_factor = explicit_mass / unit_measure if explicit_mass is not None else density
        return _GeomInertial(
            mass=mass,
            com_body=geom.origin_xyz + rot @ com_local,
            inertia_com_body=rot @ (unit_inertia * scale_factor) @ rot.T,
        ), True

    if shell_flag:
        if explicit_mass is not None:
            return _GeomInertial(
                mass=explicit_mass,
                com_body=geom.origin_xyz.copy(),
                inertia_com_body=np.zeros((3, 3), dtype=np.float64),
            ), False
        return None, False

    radii: tuple[float, float, float] | None = None
    if geom_type == "ellipsoid" and "size" in attrs:
        sv = parse_float_vector(
            attrs["size"],
            expected_len=3,
            field_name="geom@size",
            elem=geom_elem,
            file_path=ctx.file_path,
        )
        radii = (sv[0], sv[1], sv[2])

    volume, unit_inertia = _primitive_volume_and_unit_inertia(
        geom, geom_type=geom_type, radii=radii
    )
    if volume is None or volume <= 0.0:
        if explicit_mass is not None:
            return _GeomInertial(
                mass=explicit_mass,
                com_body=geom.origin_xyz.copy(),
                inertia_com_body=np.zeros((3, 3), dtype=np.float64),
            ), False
        return None, False

    mass = explicit_mass if explicit_mass is not None else density * volume
    return _GeomInertial(
        mass=mass,
        com_body=geom.origin_xyz.copy(),
        inertia_com_body=rot @ (unit_inertia * mass) @ rot.T,
    ), True


def _primitive_volume_and_unit_inertia(
    geom: Geometry,
    *,
    geom_type: str,
    radii: tuple[float, float, float] | None,
) -> tuple[float | None, NDArray[np.float64]]:
    """Return (volume, unit-mass 3x3 inertia in geom frame) for analytical primitives."""
    if geom_type == "ellipsoid" and radii is not None:
        rx, ry, rz = radii
        vol = 4.0 * math.pi * rx * ry * rz / 3.0
        diag = np.diag(
            [
                0.2 * (ry * ry + rz * rz),
                0.2 * (rx * rx + rz * rz),
                0.2 * (rx * rx + ry * ry),
            ]
        )
        return vol, diag
    if geom.kind == GeometryKind.BOX and geom.size is not None:
        x, y, z = geom.size
        vol = x * y * z
        diag = np.diag([(y * y + z * z) / 12.0, (x * x + z * z) / 12.0, (x * x + y * y) / 12.0])
        return vol, diag
    if geom.kind == GeometryKind.SPHERE and geom.radius is not None:
        r = geom.radius
        vol = 4.0 * math.pi * r**3 / 3.0
        val = 0.4 * r * r
        return vol, np.diag([val, val, val])
    if geom.kind == GeometryKind.CYLINDER and geom.radius is not None and geom.length is not None:
        r = geom.radius
        h = geom.length
        vol = math.pi * r * r * h
        ixx = (3.0 * r * r + h * h) / 12.0
        izz = 0.5 * r * r
        return vol, np.diag([ixx, ixx, izz])
    if geom.kind == GeometryKind.CAPSULE and geom.radius is not None and geom.length is not None:
        r = geom.radius
        h = geom.length
        v_cyl = math.pi * r * r * h
        v_sph = 4.0 * math.pi * r**3 / 3.0
        vol = v_cyl + v_sph
        if vol <= 0.0:
            return 0.0, np.zeros((3, 3), dtype=np.float64)
        f_c = v_cyl / vol
        f_s = v_sph / vol
        ixx = f_c * (0.25 * r * r + h * h / 12.0) + f_s * (
            0.4 * r * r + 0.25 * h * h + 0.375 * r * h
        )
        izz = f_c * (0.5 * r * r) + f_s * (0.4 * r * r)
        return vol, np.diag([ixx, ixx, izz])
    return None, np.zeros((3, 3), dtype=np.float64)


def _mjcf_mesh_unit_mass_props(
    geom: Geometry,
    *,
    mesh_ref: str,
    shell_override: bool,
    ctx: _MjcfContext,
) -> tuple[float, NDArray[np.float64], NDArray[np.float64], bool]:
    """Compute MuJoCo-convention (unit_volume_or_area, com, unit_inertia, ok) for a mesh geom."""
    cache_key = (mesh_ref, shell_override)
    if cache_key in ctx.mesh_mass_cache:
        return ctx.mesh_mass_cache[cache_key]

    zeros3 = np.zeros(3, dtype=np.float64)
    zeros33 = np.zeros((3, 3), dtype=np.float64)
    fail = (0.0, zeros3, zeros33, False)

    asset = ctx.meshes.get(mesh_ref)
    if asset is None:
        ctx.mesh_mass_cache[cache_key] = fail
        return fail

    try:
        import trimesh

        verts: NDArray[np.float64] | None = None
        faces: NDArray[np.int64] | None = None
        if asset.vertices is not None and asset.faces is not None and len(asset.faces) > 0:
            verts = np.asarray(asset.vertices, dtype=np.float64)
            faces = np.asarray(asset.faces, dtype=np.int64)
        elif asset.vertices is not None and len(asset.vertices) >= 4:
            hull = trimesh.points.PointCloud(
                np.asarray(asset.vertices, dtype=np.float64)
            ).convex_hull
            verts = np.asarray(hull.vertices, dtype=np.float64)
            faces = np.asarray(hull.faces, dtype=np.int64)
        elif geom.mesh_exists and geom.mesh_path is not None and Path(geom.mesh_path).is_file():
            loaded = trimesh.load(str(geom.mesh_path), force="mesh", process=False)
            if isinstance(loaded, trimesh.Scene):
                geoms = list(loaded.dump())
                loaded = trimesh.util.concatenate(geoms) if geoms else None
            if isinstance(loaded, trimesh.Trimesh) and len(loaded.vertices) > 0:
                if len(loaded.faces) > 0:
                    verts = np.asarray(loaded.vertices, dtype=np.float64)
                    faces = np.asarray(loaded.faces, dtype=np.int64)
                elif len(loaded.vertices) >= 4:
                    hull = trimesh.points.PointCloud(np.asarray(loaded.vertices)).convex_hull
                    verts = np.asarray(hull.vertices, dtype=np.float64)
                    faces = np.asarray(hull.faces, dtype=np.int64)

        if verts is None or faces is None or len(verts) == 0 or len(faces) == 0:
            ctx.mesh_mass_cache[cache_key] = fail
            return fail

        # MuJoCo stores compiled mesh vertices as float32. Integrate those
        # vertices in float64 so mesh-derived mass matches its compiled model.
        verts = verts.astype(np.float32).astype(np.float64)
        faces = faces.astype(np.int64, copy=True)

        # Match mjCMesh::ApplyTransformations + scale handedness flip
        if asset.refpos != (0.0, 0.0, 0.0):
            verts -= np.asarray(asset.refpos, dtype=np.float64)
        if asset.refquat != (1.0, 0.0, 0.0, 0.0):
            w, x, y, z = asset.refquat
            qnorm = math.sqrt(w * w + x * x + y * y + z * z)
            if qnorm > 1e-12:
                rmat = Rotation.from_quat([x / qnorm, y / qnorm, z / qnorm, w / qnorm]).as_matrix()
                verts = verts @ rmat
        scale_arr = np.asarray(asset.scale, dtype=np.float64)
        if not np.allclose(scale_arr, 1.0):
            verts *= scale_arr
        if scale_arr[0] * scale_arr[1] * scale_arr[2] < 0.0:
            faces[:, [1, 2]] = faces[:, [2, 1]]

        mode = "shell" if shell_override else asset.inertia_mode
        if mode == "convex":
            hull = trimesh.Trimesh(vertices=verts, faces=faces, process=False).convex_hull
            verts = np.asarray(hull.vertices, dtype=np.float64)
            faces = np.asarray(hull.faces, dtype=np.int64)
            if len(faces) == 0:
                ctx.mesh_mass_cache[cache_key] = fail
                return fail

        v0 = verts[faces[:, 0]]
        v1 = verts[faces[:, 1]]
        v2 = verts[faces[:, 2]]
        centers = (v0 + v1 + v2) / 3.0
        cross = np.cross(v1 - v0, v2 - v0)
        double_area = np.linalg.norm(cross, axis=1)
        area = 0.5 * double_area
        total_area = float(np.sum(area))
        if total_area < 1e-15:
            ctx.mesh_mass_cache[cache_key] = fail
            return fail

        normals = np.zeros_like(cross)
        valid = double_area > 1e-15
        normals[valid] = cross[valid] / double_area[valid, None]
        facecen = np.sum(area[:, None] * centers, axis=0) / total_area

        if mode == "shell":
            com = (
                np.sum(area[:, None] * (0.75 * centers + 0.25 * facecen[None, :]), axis=0)
                / total_area
            )
            w = area
            denom = 12.0
        else:
            vol1 = np.sum((centers - facecen[None, :]) * normals, axis=1) * area / 3.0
            if mode == "legacy":
                vol1 = np.abs(vol1)
            tot_v1 = float(np.sum(vol1))
            if tot_v1 < 1e-15:
                ctx.mesh_mass_cache[cache_key] = fail
                return fail
            com = (
                np.sum(vol1[:, None] * (0.75 * centers + 0.25 * facecen[None, :]), axis=0)
                / tot_v1
            )
            d0 = v0 - com[None, :]
            d1 = v1 - com[None, :]
            d2 = v2 - com[None, :]
            c_rel = (d0 + d1 + d2) / 3.0
            w = np.sum(c_rel * normals, axis=1) * area / 3.0
            if mode == "legacy":
                w = np.abs(w)
            denom = 20.0

        d0 = v0 - com[None, :]
        d1 = v1 - com[None, :]
        d2 = v2 - com[None, :]
        unit_measure = float(np.sum(w))
        if unit_measure < 1e-15:
            ctx.mesh_mass_cache[cache_key] = fail
            return fail

        pairs = ((0, 0), (1, 1), (2, 2), (0, 1), (0, 2), (1, 2))
        products = np.zeros(6, dtype=np.float64)
        w_scaled = w / denom
        for idx, (a, b) in enumerate(pairs):
            term = (
                2.0 * (d0[:, a] * d0[:, b] + d1[:, a] * d1[:, b] + d2[:, a] * d2[:, b])
                + d0[:, a] * d1[:, b]
                + d0[:, b] * d1[:, a]
                + d0[:, a] * d2[:, b]
                + d0[:, b] * d2[:, a]
                + d1[:, a] * d2[:, b]
                + d1[:, b] * d2[:, a]
            )
            products[idx] = float(np.sum(w_scaled * term))

        unit_inertia = np.array(
            [
                [products[1] + products[2], -products[3], -products[4]],
                [-products[3], products[0] + products[2], -products[5]],
                [-products[4], -products[5], products[0] + products[1]],
            ],
            dtype=np.float64,
        )
        res = (unit_measure, com, unit_inertia, True)
        ctx.mesh_mass_cache[cache_key] = res
        return res
    except Exception:
        ctx.mesh_mass_cache[cache_key] = fail
        return fail


def _combine_geom_inertias(
    geom_inertials: list[_GeomInertial],
) -> tuple[float, NDArray[np.float64], NDArray[np.float64]]:
    total_mass = sum(g.mass for g in geom_inertials)
    if total_mass <= 0.0:
        return total_mass, np.zeros(3, dtype=np.float64), np.zeros((3, 3), dtype=np.float64)

    com = np.zeros(3, dtype=np.float64)
    for g in geom_inertials:
        com += g.mass * g.com_body
    com /= total_mass

    total_inertia = np.zeros((3, 3), dtype=np.float64)
    for g in geom_inertials:
        r = g.com_body - com
        shift = g.mass * (float(np.dot(r, r)) * np.eye(3, dtype=np.float64) - np.outer(r, r))
        total_inertia += g.inertia_com_body + shift

    return total_mass, com, total_inertia


def _parse_mjcf_joint(
    elem: etree._Element,
    *,
    parent_name: str,
    child_name: str,
    origin_xyz: NDArray[np.float64],
    origin_rpy: NDArray[np.float64],
    inherited_class: str | None,
    ctx: _MjcfContext,
) -> Joint:
    if local_tag(elem) == "freejoint":
        name = elem.get("name", f"{child_name}_free_joint").strip()
        return Joint(
            name=name,
            joint_type=JointType.FLOATING,
            parent=parent_name,
            child=child_name,
            origin_xyz=origin_xyz,
            origin_rpy=origin_rpy,
            axis=np.array([0.0, 0.0, 1.0], dtype=np.float64),
            source_line=elem.sourceline,
        )

    attrs = _effective_attrs(
        elem, elem_kind="joint", inherited_class=inherited_class, defaults=ctx.defaults
    )
    name = attrs.get("name", "").strip() or f"{parent_name}_to_{child_name}_joint"
    raw_type = attrs.get("type", "hinge").strip().lower()

    axis = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    if "axis" in attrs:
        axis = np.array(
            parse_float_vector(
                attrs["axis"],
                expected_len=3,
                field_name="joint@axis",
                elem=elem,
                file_path=ctx.file_path,
            ),
            dtype=np.float64,
        )

    range_vals: list[float] | None = None
    if "range" in attrs:
        range_vals = parse_float_vector(
            attrs["range"],
            expected_len=2,
            field_name="joint@range",
            elem=elem,
            file_path=ctx.file_path,
        )

    limited_raw = attrs.get("limited")
    limited_norm = limited_raw.strip().lower() if limited_raw is not None else None
    if limited_norm == "auto":
        is_limited = range_vals is not None
    elif limited_norm is not None:
        is_limited = limited_norm == "true"
    else:
        is_limited = range_vals is not None and ctx.compiler.autolimits

    lower: float | None = None
    upper: float | None = None
    if raw_type == "hinge":
        if is_limited and range_vals is not None:
            joint_type = JointType.REVOLUTE
            lower = math.radians(range_vals[0]) if ctx.compiler.angle_degrees else range_vals[0]
            upper = math.radians(range_vals[1]) if ctx.compiler.angle_degrees else range_vals[1]
        else:
            joint_type = JointType.CONTINUOUS
    elif raw_type == "slide":
        joint_type = JointType.PRISMATIC
        if is_limited and range_vals is not None:
            lower, upper = range_vals[0], range_vals[1]
    elif raw_type == "free":
        joint_type = JointType.FLOATING
    elif raw_type == "ball":
        joint_type = JointType.BALL
        if is_limited and range_vals is not None:
            lower = math.radians(range_vals[0]) if ctx.compiler.angle_degrees else range_vals[0]
            upper = math.radians(range_vals[1]) if ctx.compiler.angle_degrees else range_vals[1]
    else:
        raise ParseError(
            f"Unsupported MJCF joint type '{raw_type}' on joint '{name}'",
            file_path=ctx.file_path,
            line=elem.sourceline,
        )

    damping = (
        parse_float(
            attrs["damping"], field_name="joint@damping", elem=elem, file_path=ctx.file_path
        )
        if "damping" in attrs
        else None
    )
    friction = (
        parse_float(
            attrs["frictionloss"],
            field_name="joint@frictionloss",
            elem=elem,
            file_path=ctx.file_path,
        )
        if "frictionloss" in attrs
        else None
    )

    effort: float | None = None
    if "actuatorfrcrange" in attrs:
        frange = parse_float_vector(
            attrs["actuatorfrcrange"],
            expected_len=2,
            field_name="joint@actuatorfrcrange",
            elem=elem,
            file_path=ctx.file_path,
        )
        effort = max(abs(frange[0]), abs(frange[1]))
    elif name in ctx.actuator_efforts:
        effort = ctx.actuator_efforts[name]

    default_q = 0.0
    if "ref" in attrs:
        ref_val = parse_float(
            attrs["ref"], field_name="joint@ref", elem=elem, file_path=ctx.file_path
        )
        default_q = (
            math.radians(ref_val)
            if ctx.compiler.angle_degrees and raw_type == "hinge"
            else ref_val
        )

    return Joint(
        name=name,
        joint_type=joint_type,
        parent=parent_name,
        child=child_name,
        origin_xyz=origin_xyz,
        origin_rpy=origin_rpy,
        axis=axis,
        lower=lower,
        upper=upper,
        effort=effort,
        velocity=None,
        damping=damping,
        friction=friction,
        default_q=default_q,
        source_line=elem.sourceline,
    )
