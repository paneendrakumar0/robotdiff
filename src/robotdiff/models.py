"""Unified Intermediate Representation (IR) dataclasses for robot descriptions."""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import ArrayLike, NDArray


class _StrEnum(str, Enum):
    """Python 3.10+ compatible string enum matching StrEnum formatting."""

    def __str__(self) -> str:
        return str(self.value)

    def __format__(self, format_spec: str) -> str:
        return format(str(self.value), format_spec)


class SourceFormat(_StrEnum):
    """Supported robot description source formats."""

    URDF = "urdf"
    XACRO = "xacro"
    MJCF = "mjcf"
    SDF = "sdf"
    USD = "usd"


class GeometryKind(_StrEnum):
    """Supported geometry primitives and mesh types."""

    BOX = "box"
    CYLINDER = "cylinder"
    SPHERE = "sphere"
    CAPSULE = "capsule"
    MESH = "mesh"


class JointType(_StrEnum):
    """Normalized kinematic joint types across URDF, MJCF, SDF, and OpenUSD."""

    REVOLUTE = "revolute"
    CONTINUOUS = "continuous"
    PRISMATIC = "prismatic"
    FIXED = "fixed"
    FLOATING = "floating"
    PLANAR = "planar"
    BALL = "ball"
    UNIVERSAL = "universal"


_JOINT_DOF_MAP: dict[JointType, int] = {
    JointType.FIXED: 0,
    JointType.REVOLUTE: 1,
    JointType.CONTINUOUS: 1,
    JointType.PRISMATIC: 1,
    JointType.UNIVERSAL: 2,
    JointType.PLANAR: 3,
    JointType.BALL: 3,
    JointType.FLOATING: 6,
}


def _to_vec3(value: ArrayLike, name: str) -> NDArray[np.float64]:
    arr = np.asarray(value, dtype=np.float64)
    if arr.shape != (3,):
        raise ValueError(f"{name} must have shape (3,), got {arr.shape}")
    return arr.copy()


def _to_mat3(value: ArrayLike, name: str) -> NDArray[np.float64]:
    arr = np.asarray(value, dtype=np.float64)
    if arr.shape != (3, 3):
        raise ValueError(f"{name} must have shape (3, 3), got {arr.shape}")
    return arr.copy()


def _to_tuple3(value: Any, name: str) -> tuple[float, float, float]:
    arr = _to_vec3(value, name)
    return (float(arr[0]), float(arr[1]), float(arr[2]))


def _opt_array_equal(a: NDArray[Any] | None, b: NDArray[Any] | None) -> bool:
    if a is None and b is None:
        return True
    if a is None or b is None:
        return False
    return bool(np.array_equal(a, b))


@dataclass(slots=True)
class ParseWarning:
    """Non-fatal issue discovered while parsing a robot description."""

    message: str
    line: int | None = None
    link_name: str | None = None
    code: str = "warning"


@dataclass(slots=True)
class Geometry:
    """Unified representation for visual and collision geometries."""

    kind: GeometryKind | str
    size: tuple[float, float, float] | None = None
    radius: float | None = None
    length: float | None = None
    mesh_path: str | None = None
    scale: tuple[float, float, float] = (1.0, 1.0, 1.0)
    origin_xyz: NDArray[np.float64] = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    origin_rpy: NDArray[np.float64] = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    name: str | None = None
    mesh_exists: bool | None = None
    mesh_raw_uri: str | None = None
    material_rgba: tuple[float, float, float, float] | None = None
    mesh_vertices: NDArray[np.float64] | None = None
    mesh_faces: NDArray[np.int64] | None = None
    source_line: int | None = None

    def __post_init__(self) -> None:
        self.kind = GeometryKind(self.kind)
        if self.size is not None:
            self.size = _to_tuple3(self.size, "size")
        if self.radius is not None:
            self.radius = float(self.radius)
        if self.length is not None:
            self.length = float(self.length)
        self.scale = _to_tuple3(self.scale, "scale")
        self.origin_xyz = _to_vec3(self.origin_xyz, "origin_xyz")
        self.origin_rpy = _to_vec3(self.origin_rpy, "origin_rpy")
        if self.material_rgba is not None:
            rgba = np.asarray(self.material_rgba, dtype=np.float64)
            if rgba.shape != (4,):
                raise ValueError(f"material_rgba must have shape (4,), got {rgba.shape}")
            self.material_rgba = (
                float(rgba[0]),
                float(rgba[1]),
                float(rgba[2]),
                float(rgba[3]),
            )
        if self.mesh_vertices is not None:
            verts = np.asarray(self.mesh_vertices, dtype=np.float64)
            if verts.ndim != 2 or verts.shape[1] != 3:
                raise ValueError(f"mesh_vertices must have shape (N, 3), got {verts.shape}")
            self.mesh_vertices = verts.copy()
        if self.mesh_faces is not None:
            faces = np.asarray(self.mesh_faces, dtype=np.int64)
            if faces.ndim != 2 or faces.shape[1] != 3:
                raise ValueError(f"mesh_faces must have shape (M, 3), got {faces.shape}")
            self.mesh_faces = faces.copy()

    def __eq__(self, other: object) -> bool:
        if not isinstance(other, Geometry):
            return NotImplemented
        return (
            self.kind == other.kind
            and self.size == other.size
            and self.radius == other.radius
            and self.length == other.length
            and self.mesh_path == other.mesh_path
            and self.scale == other.scale
            and np.array_equal(self.origin_xyz, other.origin_xyz)
            and np.array_equal(self.origin_rpy, other.origin_rpy)
            and self.name == other.name
            and self.mesh_exists == other.mesh_exists
            and self.mesh_raw_uri == other.mesh_raw_uri
            and self.material_rgba == other.material_rgba
            and _opt_array_equal(self.mesh_vertices, other.mesh_vertices)
            and _opt_array_equal(self.mesh_faces, other.mesh_faces)
        )


@dataclass(slots=True)
class Link:
    """Unified rigid-body link representation."""

    name: str
    mass: float = 0.0
    com_local: NDArray[np.float64] = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    inertia_local_3x3: NDArray[np.float64] = field(
        default_factory=lambda: np.zeros((3, 3), dtype=np.float64)
    )
    visuals: list[Geometry] = field(default_factory=list)
    collisions: list[Geometry] = field(default_factory=list)
    has_inertial: bool = False
    source_line: int | None = None

    def __post_init__(self) -> None:
        self.mass = float(self.mass)
        self.com_local = _to_vec3(self.com_local, "com_local")
        self.inertia_local_3x3 = _to_mat3(self.inertia_local_3x3, "inertia_local_3x3")

    def __eq__(self, other: object) -> bool:
        if not isinstance(other, Link):
            return NotImplemented
        return (
            self.name == other.name
            and self.mass == other.mass
            and np.array_equal(self.com_local, other.com_local)
            and np.array_equal(self.inertia_local_3x3, other.inertia_local_3x3)
            and self.visuals == other.visuals
            and self.collisions == other.collisions
            and self.has_inertial == other.has_inertial
        )


@dataclass(slots=True)
class Joint:
    """Unified kinematic joint connecting a parent link to a child link."""

    name: str
    joint_type: JointType | str
    parent: str
    child: str
    origin_xyz: NDArray[np.float64] = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    origin_rpy: NDArray[np.float64] = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    axis: NDArray[np.float64] = field(
        default_factory=lambda: np.array([1.0, 0.0, 0.0], dtype=np.float64)
    )
    lower: float | None = None
    upper: float | None = None
    effort: float | None = None
    velocity: float | None = None
    damping: float | None = None
    friction: float | None = None
    default_q: float = 0.0
    mimic_joint: str | None = None
    mimic_multiplier: float = 1.0
    mimic_offset: float = 0.0
    child_origin_xyz: NDArray[np.float64] = field(
        default_factory=lambda: np.zeros(3, dtype=np.float64)
    )
    child_origin_rpy: NDArray[np.float64] = field(
        default_factory=lambda: np.zeros(3, dtype=np.float64)
    )
    source_line: int | None = None

    def __post_init__(self) -> None:
        self.joint_type = JointType(self.joint_type)
        self.origin_xyz = _to_vec3(self.origin_xyz, "origin_xyz")
        self.origin_rpy = _to_vec3(self.origin_rpy, "origin_rpy")
        self.axis = _to_vec3(self.axis, "axis")
        self.lower = float(self.lower) if self.lower is not None else None
        self.upper = float(self.upper) if self.upper is not None else None
        self.effort = float(self.effort) if self.effort is not None else None
        self.velocity = float(self.velocity) if self.velocity is not None else None
        self.damping = float(self.damping) if self.damping is not None else None
        self.friction = float(self.friction) if self.friction is not None else None
        self.default_q = float(self.default_q)
        self.mimic_multiplier = float(self.mimic_multiplier)
        self.mimic_offset = float(self.mimic_offset)
        self.child_origin_xyz = _to_vec3(self.child_origin_xyz, "child_origin_xyz")
        self.child_origin_rpy = _to_vec3(self.child_origin_rpy, "child_origin_rpy")

    @property
    def dof(self) -> int:
        """Return independent degrees of freedom contributed by this joint."""
        if self.mimic_joint is not None:
            return 0
        return _JOINT_DOF_MAP[JointType(self.joint_type)]

    @property
    def is_moving(self) -> bool:
        """Return True if this joint permits relative motion between parent and child."""
        return self.joint_type != JointType.FIXED

    def __eq__(self, other: object) -> bool:
        if not isinstance(other, Joint):
            return NotImplemented
        return (
            self.name == other.name
            and self.joint_type == other.joint_type
            and self.parent == other.parent
            and self.child == other.child
            and np.array_equal(self.origin_xyz, other.origin_xyz)
            and np.array_equal(self.origin_rpy, other.origin_rpy)
            and np.array_equal(self.axis, other.axis)
            and self.lower == other.lower
            and self.upper == other.upper
            and self.effort == other.effort
            and self.velocity == other.velocity
            and self.damping == other.damping
            and self.friction == other.friction
            and self.default_q == other.default_q
            and self.mimic_joint == other.mimic_joint
            and self.mimic_multiplier == other.mimic_multiplier
            and self.mimic_offset == other.mimic_offset
            and np.array_equal(self.child_origin_xyz, other.child_origin_xyz)
            and np.array_equal(self.child_origin_rpy, other.child_origin_rpy)
        )


@dataclass(slots=True)
class SensorMount:
    """Sensor, camera, or reference site attached to a robot link."""

    name: str
    kind: str
    parent_link: str
    origin_xyz: NDArray[np.float64] = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    origin_rpy: NDArray[np.float64] = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    source_line: int | None = None

    def __post_init__(self) -> None:
        self.kind = str(self.kind).strip().lower() or "sensor"
        self.origin_xyz = _to_vec3(self.origin_xyz, "origin_xyz")
        self.origin_rpy = _to_vec3(self.origin_rpy, "origin_rpy")

    def __eq__(self, other: object) -> bool:
        if not isinstance(other, SensorMount):
            return NotImplemented
        return (
            self.name == other.name
            and self.kind == other.kind
            and self.parent_link == other.parent_link
            and np.array_equal(self.origin_xyz, other.origin_xyz)
            and np.array_equal(self.origin_rpy, other.origin_rpy)
        )


@dataclass(slots=True)
class ControlJointConfig:
    """Joint-level control configuration inside a <ros2_control> block."""

    name: str
    command_interfaces: list[str] = field(default_factory=list)
    state_interfaces: list[str] = field(default_factory=list)
    initial_values: dict[str, float] = field(default_factory=dict)
    mimic_joint: str | None = None
    mimic_multiplier: float = 1.0
    mimic_offset: float = 0.0
    params: dict[str, str] = field(default_factory=dict)
    interface_params: dict[str, dict[str, str]] = field(default_factory=dict)
    source_line: int | None = None

    def __post_init__(self) -> None:
        self.mimic_multiplier = float(self.mimic_multiplier)
        self.mimic_offset = float(self.mimic_offset)
        self.initial_values = {k: float(v) for k, v in self.initial_values.items()}

    def __eq__(self, other: object) -> bool:
        if not isinstance(other, ControlJointConfig):
            return NotImplemented
        return (
            self.name == other.name
            and self.command_interfaces == other.command_interfaces
            and self.state_interfaces == other.state_interfaces
            and self.initial_values == other.initial_values
            and self.mimic_joint == other.mimic_joint
            and self.mimic_multiplier == other.mimic_multiplier
            and self.mimic_offset == other.mimic_offset
            and self.params == other.params
            and self.interface_params == other.interface_params
        )


@dataclass(slots=True)
class ControlSensorConfig:
    """Sensor interface entry declared inside a <ros2_control> block."""

    name: str
    state_interfaces: list[str] = field(default_factory=list)
    params: dict[str, str] = field(default_factory=dict)
    source_line: int | None = None

    def __eq__(self, other: object) -> bool:
        if not isinstance(other, ControlSensorConfig):
            return NotImplemented
        return (
            self.name == other.name
            and self.state_interfaces == other.state_interfaces
            and self.params == other.params
        )


@dataclass(slots=True)
class Ros2ControlSystem:
    """Parsed <ros2_control> hardware interface block."""

    name: str
    control_type: str = "system"
    hardware_plugin: str | None = None
    hardware_params: dict[str, str] = field(default_factory=dict)
    joints: dict[str, ControlJointConfig] = field(default_factory=dict)
    sensors: dict[str, ControlSensorConfig] = field(default_factory=dict)
    source_line: int | None = None

    def __post_init__(self) -> None:
        self.control_type = str(self.control_type).strip().lower() or "system"

    def __eq__(self, other: object) -> bool:
        if not isinstance(other, Ros2ControlSystem):
            return NotImplemented
        return (
            self.name == other.name
            and self.control_type == other.control_type
            and self.hardware_plugin == other.hardware_plugin
            and self.hardware_params == other.hardware_params
            and self.joints == other.joints
            and self.sensors == other.sensors
        )


@dataclass(slots=True)
class TransmissionJoint:
    """Joint entry inside a ROS 1 <transmission> block."""

    name: str
    hardware_interfaces: list[str] = field(default_factory=list)
    role: str | None = None
    source_line: int | None = None

    def __eq__(self, other: object) -> bool:
        if not isinstance(other, TransmissionJoint):
            return NotImplemented
        return (
            self.name == other.name
            and self.hardware_interfaces == other.hardware_interfaces
            and self.role == other.role
        )


@dataclass(slots=True)
class TransmissionActuator:
    """Actuator entry inside a ROS 1 <transmission> block."""

    name: str
    hardware_interfaces: list[str] = field(default_factory=list)
    mechanical_reduction: float | None = None
    role: str | None = None
    source_line: int | None = None

    def __post_init__(self) -> None:
        if self.mechanical_reduction is not None:
            self.mechanical_reduction = float(self.mechanical_reduction)

    def __eq__(self, other: object) -> bool:
        if not isinstance(other, TransmissionActuator):
            return NotImplemented
        return (
            self.name == other.name
            and self.hardware_interfaces == other.hardware_interfaces
            and self.mechanical_reduction == other.mechanical_reduction
            and self.role == other.role
        )


@dataclass(slots=True)
class Transmission:
    """Parsed ROS 1 <transmission> block (Noetic / Gazebo Classic)."""

    name: str
    transmission_type: str | None = None
    joints: list[TransmissionJoint] = field(default_factory=list)
    actuators: list[TransmissionActuator] = field(default_factory=list)
    source_line: int | None = None

    @property
    def joint_names(self) -> list[str]:
        return [j.name for j in self.joints]

    @property
    def hardware_interfaces(self) -> list[str]:
        seen: list[str] = []
        for entry in (*self.joints, *self.actuators):
            for iface in entry.hardware_interfaces:
                if iface not in seen:
                    seen.append(iface)
        return seen

    @property
    def actuator_names(self) -> list[str]:
        return [a.name for a in self.actuators]

    @property
    def mechanical_reduction(self) -> float | None:
        for actuator in self.actuators:
            if actuator.mechanical_reduction is not None:
                return actuator.mechanical_reduction
        return None

    def __eq__(self, other: object) -> bool:
        if not isinstance(other, Transmission):
            return NotImplemented
        return (
            self.name == other.name
            and self.transmission_type == other.transmission_type
            and self.joints == other.joints
            and self.actuators == other.actuators
        )


@dataclass(slots=True)
class RobotModel:
    """Unified intermediate representation of a parsed robot model."""

    name: str
    source_format: SourceFormat | str
    links: dict[str, Link] = field(default_factory=dict)
    joints: dict[str, Joint] = field(default_factory=dict)
    root_link: str | None = None
    source_path: Path | None = None
    warnings: list[ParseWarning] = field(default_factory=list)
    sensors: list[SensorMount] = field(default_factory=list)
    ros2_controls: list[Ros2ControlSystem] = field(default_factory=list)
    transmissions: list[Transmission] = field(default_factory=list)

    def __post_init__(self) -> None:
        self.source_format = SourceFormat(self.source_format)
        if self.source_path is not None:
            self.source_path = Path(self.source_path)
