"""Forward kinematics, center-of-mass, Parallel Axis Theorem inertia, and reach analysis."""

from __future__ import annotations

import math
from collections import deque
from collections.abc import Mapping
from dataclasses import dataclass, field, replace
from functools import lru_cache
from pathlib import Path

import numpy as np
import trimesh
from numpy.typing import ArrayLike, NDArray
from scipy.spatial.transform import Rotation

from robotdiff.coordinates import JointCoordinateMap, build_joint_coordinate_map
from robotdiff.models import Geometry, GeometryKind, Joint, JointType, RobotModel
from robotdiff.parsers._xml_utils import load_bounded_mesh, rotation_matrix_to_rpy

GRAVITY_VECTOR = np.array([0.0, 0.0, -9.80665], dtype=np.float64)


@dataclass(slots=True)
class JointGravityLoad:
    """Static gravity load; a mimic follower has no independent effort utilization."""

    joint_name: str
    joint_type: JointType
    torque_nm: float
    unit: str
    downstream_mass_kg: float
    effort_limit: float | None
    utilization_pct: float | None


@dataclass(slots=True)
class SensorPose:
    """Evaluated mount and world-frame pose for a mounted robot sensor or site."""

    name: str
    kind: str
    parent_link: str
    mount_xyz: NDArray[np.float64]
    mount_rpy: NDArray[np.float64]
    world_transform: NDArray[np.float64]
    world_xyz: NDArray[np.float64]
    world_rpy: NDArray[np.float64]


@dataclass(slots=True)
class KinematicsSummary:
    """Computed physical and kinematic properties of a robot at a configuration."""

    link_transforms: dict[str, NDArray[np.float64]]
    link_com_world: dict[str, NDArray[np.float64]]
    total_mass_kg: float
    com_world_m: NDArray[np.float64]
    inertia_total_3x3: NDArray[np.float64]
    principal_inertia: NDArray[np.float64]
    bbox_min_m: NDArray[np.float64]
    bbox_max_m: NDArray[np.float64]
    reach_m: float
    reach_mm: float
    dof_count: int
    gravity_loads: dict[str, JointGravityLoad] = field(default_factory=dict)
    sensor_poses: dict[str, SensorPose] = field(default_factory=dict)
    unreachable_links: list[str] = field(default_factory=list)
    cycle_joints: list[str] = field(default_factory=list)
    runtime_warnings: list[str] = field(default_factory=list)


def se3_from_xyz_rpy(xyz: ArrayLike, rpy: ArrayLike) -> NDArray[np.float64]:
    """Build a 4x4 SE(3) homogeneous transform from translation and extrinsic XYZ RPY."""
    mat = np.eye(4, dtype=np.float64)
    mat[:3, :3] = Rotation.from_euler(
        "xyz", np.asarray(rpy, dtype=np.float64), degrees=False
    ).as_matrix()
    mat[:3, 3] = np.asarray(xyz, dtype=np.float64)
    return mat


def _joint_motion_transform(joint: Joint, q: float) -> NDArray[np.float64]:
    if q == 0.0:
        return np.eye(4, dtype=np.float64)
    axis_norm = float(np.linalg.norm(joint.axis))
    if axis_norm < 1e-12:
        return np.eye(4, dtype=np.float64)
    axis_unit = joint.axis / axis_norm

    mat = np.eye(4, dtype=np.float64)
    if joint.joint_type in (JointType.REVOLUTE, JointType.CONTINUOUS):
        mat[:3, :3] = Rotation.from_rotvec(axis_unit * q).as_matrix()
    elif joint.joint_type == JointType.PRISMATIC:
        mat[:3, 3] = axis_unit * q
    return mat


@lru_cache(maxsize=256)
def _load_cached_mesh(
    path_str: str,
    mtime_ns: int,
    size_bytes: int,
    scale: tuple[float, float, float],
) -> trimesh.Trimesh | None:
    loaded = load_bounded_mesh(Path(path_str))
    if isinstance(loaded, trimesh.Trimesh):
        mesh = loaded.copy()
        scale_arr = np.asarray(scale, dtype=np.float64)
        if not np.allclose(scale_arr, 1.0):
            mesh.apply_scale(scale_arr)
        return mesh
    return None


def geometry_to_trimesh(geom: Geometry) -> trimesh.Trimesh | None:
    """Instantiate a trimesh.Trimesh for a Geometry primitive or mesh file."""
    if geom.kind == GeometryKind.BOX and geom.size is not None:
        return trimesh.creation.box(extents=geom.size)
    if geom.kind == GeometryKind.SPHERE and geom.radius is not None:
        return trimesh.creation.icosphere(subdivisions=3, radius=geom.radius)
    if geom.kind == GeometryKind.CYLINDER and geom.radius is not None and geom.length is not None:
        return trimesh.creation.cylinder(radius=geom.radius, height=geom.length)
    if geom.kind == GeometryKind.CAPSULE and geom.radius is not None and geom.length is not None:
        return trimesh.creation.capsule(radius=geom.radius, height=geom.length)
    if geom.kind == GeometryKind.MESH:
        if (
            geom.mesh_vertices is not None
            and geom.mesh_faces is not None
            and len(geom.mesh_faces) > 0
        ):
            mesh = trimesh.Trimesh(
                vertices=geom.mesh_vertices.copy(),
                faces=geom.mesh_faces.copy(),
                process=False,
            )
            scale_arr = np.asarray(geom.scale, dtype=np.float64)
            if not np.allclose(scale_arr, 1.0):
                mesh.apply_scale(scale_arr)
            return mesh
        if geom.mesh_exists and geom.mesh_path is not None:
            mesh_file = Path(geom.mesh_path)
            if mesh_file.is_file():
                st = mesh_file.stat()
                cached = _load_cached_mesh(
                    str(mesh_file), st.st_mtime_ns, st.st_size, geom.scale
                )
                return cached.copy() if cached is not None else None
    return None


def compute_kinematics(
    model: RobotModel,
    *,
    joint_positions: Mapping[str, float] | None = None,
    base_transform: ArrayLike | None = None,
) -> KinematicsSummary:
    """Compute FK transforms, total mass, CoM, Parallel Axis inertia, workspace bbox, and DOFs."""
    if base_transform is None:
        t_base = np.eye(4, dtype=np.float64)
    else:
        t_base = np.asarray(base_transform, dtype=np.float64)
        if t_base.shape != (4, 4) or not np.all(np.isfinite(t_base)):
            raise ValueError("base_transform must be a finite 4x4 SE(3) matrix")

    if not model.links or model.root_link is None or model.root_link not in model.links:
        zeros3 = np.zeros(3, dtype=np.float64)
        return KinematicsSummary(
            link_transforms={},
            link_com_world={},
            total_mass_kg=0.0,
            com_world_m=zeros3.copy(),
            inertia_total_3x3=np.zeros((3, 3), dtype=np.float64),
            principal_inertia=zeros3.copy(),
            bbox_min_m=zeros3.copy(),
            bbox_max_m=zeros3.copy(),
            reach_m=0.0,
            reach_mm=0.0,
            dof_count=0,
            unreachable_links=list(model.links.keys()),
        )

    coordinates = build_joint_coordinate_map(model, joint_positions)

    children_joints: dict[str, list[Joint]] = {name: [] for name in model.links}
    for joint in model.joints.values():
        if joint.parent in children_joints:
            children_joints[joint.parent].append(joint)

    link_transforms: dict[str, NDArray[np.float64]] = {model.root_link: t_base.copy()}
    joint_origin_transforms: dict[str, NDArray[np.float64]] = {}
    tree_children: dict[str, list[str]] = {name: [] for name in model.links}
    cycle_joints: list[str] = []
    traversed_joints: list[Joint] = []

    queue: deque[str] = deque([model.root_link])
    while queue:
        parent_name = queue.popleft()
        t_parent = link_transforms[parent_name]
        for joint in children_joints.get(parent_name, ()):
            if joint.child in link_transforms:
                cycle_joints.append(joint.name)
                continue
            q = coordinates.positions[joint.name]
            t_origin = se3_from_xyz_rpy(joint.origin_xyz, joint.origin_rpy)
            t_joint_origin = t_parent @ t_origin
            t_motion = _joint_motion_transform(joint, q)
            joint_origin_transforms[joint.name] = t_joint_origin
            t_child = t_joint_origin @ t_motion
            if np.any(joint.child_origin_xyz) or np.any(joint.child_origin_rpy):
                t_child = t_child @ se3_from_xyz_rpy(
                    joint.child_origin_xyz, joint.child_origin_rpy
                )
            link_transforms[joint.child] = t_child
            tree_children[parent_name].append(joint.child)
            traversed_joints.append(joint)
            queue.append(joint.child)

    unreachable_links = [name for name in model.links if name not in link_transforms]
    dof_count = sum(joint.dof for joint in traversed_joints)

    base_pos = link_transforms[model.root_link][:3, 3]
    link_com_world: dict[str, NDArray[np.float64]] = {}
    total_mass = 0.0
    weighted_com = np.zeros(3, dtype=np.float64)

    for link_name, t_world in link_transforms.items():
        link = model.links[link_name]
        rot = t_world[:3, :3]
        pos = t_world[:3, 3]
        com_w = rot @ link.com_local + pos
        link_com_world[link_name] = com_w
        total_mass += link.mass
        weighted_com += link.mass * com_w

    com_world = weighted_com / total_mass if total_mass > 0.0 else base_pos.copy()

    # Combined 3x3 inertia tensor at total CoM using Parallel Axis Theorem
    inertia_total = np.zeros((3, 3), dtype=np.float64)
    identity3 = np.eye(3, dtype=np.float64)
    for link_name, t_world in link_transforms.items():
        link = model.links[link_name]
        rot = t_world[:3, :3]
        inertia_rot = rot @ link.inertia_local_3x3 @ rot.T
        r = link_com_world[link_name] - com_world
        parallel_axis = link.mass * (float(np.dot(r, r)) * identity3 - np.outer(r, r))
        inertia_total += inertia_rot + parallel_axis

    inertia_total = 0.5 * (inertia_total + inertia_total.T)
    principal_inertia = np.linalg.eigvalsh(inertia_total).astype(np.float64)

    # Bounding-box workspace & max reach from base
    bbox_min = np.full(3, np.inf, dtype=np.float64)
    bbox_max = np.full(3, -np.inf, dtype=np.float64)
    max_reach_m = 0.0
    runtime_warnings: list[str] = []

    for link_name, t_world in link_transforms.items():
        link_pos = t_world[:3, 3]
        bbox_min = np.minimum(bbox_min, link_pos)
        bbox_max = np.maximum(bbox_max, link_pos)
        max_reach_m = max(max_reach_m, float(np.linalg.norm(link_pos - base_pos)))

        link = model.links[link_name]
        geoms = link.visuals or link.collisions
        for geom in geoms:
            t_geom = t_world @ se3_from_xyz_rpy(geom.origin_xyz, geom.origin_rpy)
            g_min, g_max, g_reach = _geometry_bounds_and_reach(
                geom,
                t_geom=t_geom,
                base_pos=base_pos,
                runtime_warnings=runtime_warnings,
            )
            bbox_min = np.minimum(bbox_min, g_min)
            bbox_max = np.maximum(bbox_max, g_max)
            max_reach_m = max(max_reach_m, g_reach)

    if not np.all(np.isfinite(bbox_min)):
        bbox_min = base_pos.copy()
        bbox_max = base_pos.copy()

    gravity_loads = _compute_gravity_loads(
        model=model,
        traversed_joints=traversed_joints,
        tree_children=tree_children,
        joint_origin_transforms=joint_origin_transforms,
        link_com_world=link_com_world,
        coordinates=coordinates,
    )

    sensor_poses: dict[str, SensorPose] = {}
    for sensor in model.sensors:
        if sensor.parent_link not in link_transforms:
            continue
        t_world = link_transforms[sensor.parent_link] @ se3_from_xyz_rpy(
            sensor.origin_xyz, sensor.origin_rpy
        )
        key = (
            sensor.name
            if sensor.name not in sensor_poses
            else f"{sensor.parent_link}:{sensor.name}"
        )
        sensor_poses[key] = SensorPose(
            name=sensor.name,
            kind=sensor.kind,
            parent_link=sensor.parent_link,
            mount_xyz=sensor.origin_xyz.copy(),
            mount_rpy=sensor.origin_rpy.copy(),
            world_transform=t_world,
            world_xyz=t_world[:3, 3].copy(),
            world_rpy=rotation_matrix_to_rpy(t_world[:3, :3]),
        )

    return KinematicsSummary(
        link_transforms=link_transforms,
        link_com_world=link_com_world,
        total_mass_kg=float(total_mass),
        com_world_m=com_world,
        inertia_total_3x3=inertia_total,
        principal_inertia=principal_inertia,
        bbox_min_m=bbox_min,
        bbox_max_m=bbox_max,
        reach_m=float(max_reach_m),
        reach_mm=float(max_reach_m * 1000.0),
        dof_count=dof_count,
        gravity_loads=gravity_loads,
        sensor_poses=sensor_poses,
        unreachable_links=unreachable_links,
        cycle_joints=cycle_joints,
        runtime_warnings=runtime_warnings,
    )


def collect_subtree(
    link_name: str,
    tree_children: dict[str, list[str]],
    cache: dict[str, list[str]],
) -> list[str]:
    """Return memoized link subtree rooted at ``link_name`` in preorder."""
    if link_name in cache:
        return cache[link_name]
    nodes = [link_name]
    for child_name in tree_children.get(link_name, ()):
        nodes.extend(collect_subtree(child_name, tree_children, cache))
    cache[link_name] = nodes
    return nodes


def _compute_gravity_loads(
    *,
    model: RobotModel,
    traversed_joints: list[Joint],
    tree_children: dict[str, list[str]],
    joint_origin_transforms: dict[str, NDArray[np.float64]],
    link_com_world: dict[str, NDArray[np.float64]],
    coordinates: JointCoordinateMap,
) -> dict[str, JointGravityLoad]:
    descendant_cache: dict[str, list[str]] = {}
    loads: dict[str, JointGravityLoad] = {}
    for joint in traversed_joints:
        if joint.joint_type not in (JointType.REVOLUTE, JointType.CONTINUOUS, JointType.PRISMATIC):
            continue
        axis_norm = float(np.linalg.norm(joint.axis))
        if axis_norm < 1e-12:
            continue

        t_joint = joint_origin_transforms[joint.name]
        p_j = t_joint[:3, 3]
        axis_world = t_joint[:3, :3] @ (joint.axis / axis_norm)

        desc = collect_subtree(joint.child, tree_children, descendant_cache)
        downstream_mass = sum(model.links[ln].mass for ln in desc)

        if joint.joint_type == JointType.PRISMATIC:
            unit = "N"
            tau = sum(
                float(np.dot(model.links[ln].mass * GRAVITY_VECTOR, axis_world)) for ln in desc
            )
        else:
            unit = "Nm"
            tau = sum(
                float(
                    np.dot(
                        np.cross(link_com_world[ln] - p_j, model.links[ln].mass * GRAVITY_VECTOR),
                        axis_world,
                    )
                )
                for ln in desc
            )

        util = (
            (abs(tau) / joint.effort * 100.0)
            if (joint.effort is not None and joint.effort > 0.0)
            else None
        )
        loads[joint.name] = JointGravityLoad(
            joint_name=joint.name,
            joint_type=joint.joint_type,
            torque_nm=float(tau),
            unit=unit,
            downstream_mass_kg=float(downstream_mass),
            effort_limit=joint.effort,
            utilization_pct=float(util) if util is not None else None,
        )

    physical_loads = loads.copy()
    for name, load in physical_loads.items():
        joint = model.joints[name]
        if joint.mimic_joint is not None:
            # Retain the physical-joint load for API compatibility, but it has
            # no independent actuator or effort-limit utilization.
            loads[name] = replace(load, effort_limit=None, utilization_pct=None)

    for name, load in physical_loads.items():
        root = coordinates.roots[name]
        if root == name or root not in loads:
            continue
        master = loads[root]
        loads[root] = replace(
            master,
            torque_nm=master.torque_nm + coordinates.multipliers[name] * load.torque_nm,
        )

    for name, load in list(loads.items()):
        if model.joints[name].mimic_joint is not None:
            continue
        utilization = (
            abs(load.torque_nm) / load.effort_limit * 100.0
            if load.effort_limit is not None and load.effort_limit > 0.0
            else None
        )
        loads[name] = replace(load, utilization_pct=utilization)

    return loads


def _geometry_bounds_and_reach(
    geom: Geometry,
    *,
    t_geom: NDArray[np.float64],
    base_pos: NDArray[np.float64],
    runtime_warnings: list[str],
) -> tuple[NDArray[np.float64], NDArray[np.float64], float]:
    rot = t_geom[:3, :3]
    center = t_geom[:3, 3]

    if geom.kind == GeometryKind.BOX and geom.size is not None:
        hx, hy, hz = geom.size[0] * 0.5, geom.size[1] * 0.5, geom.size[2] * 0.5
        corners_local = np.array(
            [
                [sx * hx, sy * hy, sz * hz]
                for sx in (-1.0, 1.0)
                for sy in (-1.0, 1.0)
                for sz in (-1.0, 1.0)
            ],
            dtype=np.float64,
        )
        corners_world = (rot @ corners_local.T).T + center
        g_min = corners_world.min(axis=0)
        g_max = corners_world.max(axis=0)
        dists = np.linalg.norm(corners_world - base_pos, axis=1)
        return g_min, g_max, float(dists.max())

    if geom.kind == GeometryKind.SPHERE and geom.radius is not None:
        r = abs(geom.radius)
        g_min = center - r
        g_max = center + r
        reach = float(np.linalg.norm(center - base_pos)) + r
        return g_min, g_max, reach

    if geom.kind == GeometryKind.CYLINDER and geom.radius is not None and geom.length is not None:
        r = abs(geom.radius)
        half_l = abs(geom.length) * 0.5
        # Analytical AABB of rotated cylinder along local Z
        half_extents = np.array(
            [half_l * abs(rot[k, 2]) + r * math.hypot(rot[k, 0], rot[k, 1]) for k in range(3)],
            dtype=np.float64,
        )
        g_min = center - half_extents
        g_max = center + half_extents
        # Exact farthest point on cylinder from base_pos in geom local frame
        base_local = rot.T @ (base_pos - center)
        rho = math.hypot(float(base_local[0]), float(base_local[1]))
        reach = math.hypot(rho + r, abs(float(base_local[2])) + half_l)
        return g_min, g_max, reach

    if geom.kind == GeometryKind.CAPSULE and geom.radius is not None and geom.length is not None:
        r = abs(geom.radius)
        half_l = abs(geom.length) * 0.5
        half_extents = np.array(
            [half_l * abs(rot[k, 2]) + r for k in range(3)],
            dtype=np.float64,
        )
        g_min = center - half_extents
        g_max = center + half_extents
        z_dir = rot[:, 2]
        p_pos = center + half_l * z_dir
        p_neg = center - half_l * z_dir
        reach = max(
            float(np.linalg.norm(p_pos - base_pos)) + r,
            float(np.linalg.norm(p_neg - base_pos)) + r,
        )
        return g_min, g_max, reach

    if geom.kind == GeometryKind.MESH and (
        (geom.mesh_exists and geom.mesh_path is not None) or geom.mesh_vertices is not None
    ):
        try:
            mesh = geometry_to_trimesh(geom)
            if mesh is not None and len(mesh.vertices) > 0:
                verts_world = (rot @ mesh.vertices.T).T + center
                g_min = verts_world.min(axis=0)
                g_max = verts_world.max(axis=0)
                dists = np.linalg.norm(verts_world - base_pos, axis=1)
                return g_min, g_max, float(dists.max())
        except Exception as exc:
            runtime_warnings.append(f"Failed to load mesh '{geom.mesh_path}' with trimesh: {exc}")

    reach = float(np.linalg.norm(center - base_pos))
    return center.copy(), center.copy(), reach
