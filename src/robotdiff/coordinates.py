"""Independent-coordinate mapping for supported one-degree-of-freedom mimic joints."""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass

from robotdiff.exceptions import RobotDiffError
from robotdiff.models import JointType, RobotModel

_ROTARY = frozenset((JointType.REVOLUTE, JointType.CONTINUOUS))
_LINEAR = frozenset((JointType.PRISMATIC,))


@dataclass(slots=True)
class JointCoordinateMap:
    """For each physical 1-DOF joint, q = multiplier * q[root] + offset."""

    roots: dict[str, str]
    multipliers: dict[str, float]
    offsets: dict[str, float]
    positions: dict[str, float]


def build_joint_coordinate_map(
    model: RobotModel, joint_positions: Mapping[str, float] | None = None
) -> JointCoordinateMap:
    """Resolve mimic chains and reject unsupported or inconsistent dependencies."""
    supplied = joint_positions or {}
    roots: dict[str, str] = {}
    multipliers: dict[str, float] = {}
    offsets: dict[str, float] = {}
    visiting: set[str] = set()

    def resolve(name: str) -> tuple[str, float, float]:
        if name in roots:
            return roots[name], multipliers[name], offsets[name]
        if name in visiting:
            raise RobotDiffError(f"Cyclic mimic joint relationship involving '{name}'")
        joint = model.joints[name]
        if joint.joint_type not in _ROTARY | _LINEAR:
            if joint.mimic_joint is not None:
                raise RobotDiffError(f"Joint '{name}' cannot mimic with type '{joint.joint_type}'")
            return name, 1.0, 0.0
        visiting.add(name)
        if joint.mimic_joint is None:
            root, multiplier, offset = name, 1.0, 0.0
        else:
            master = model.joints.get(joint.mimic_joint)
            if master is None:
                raise RobotDiffError(
                    f"Mimic joint '{name}' refers to missing master '{joint.mimic_joint}'"
                )
            if (joint.joint_type in _ROTARY) != (master.joint_type in _ROTARY) or (
                joint.joint_type in _LINEAR
            ) != (master.joint_type in _LINEAR):
                raise RobotDiffError(
                    f"Mimic joint '{name}' and master '{master.name}' have incompatible types"
                )
            root, master_multiplier, master_offset = resolve(master.name)
            multiplier = joint.mimic_multiplier * master_multiplier
            offset = joint.mimic_multiplier * master_offset + joint.mimic_offset
        visiting.remove(name)
        roots[name], multipliers[name], offsets[name] = root, multiplier, offset
        return root, multiplier, offset

    for name in model.joints:
        resolve(name)

    positions: dict[str, float] = {}
    for name, joint in model.joints.items():
        if joint.mimic_joint is None:
            q = float(supplied[name]) if name in supplied else joint.default_q
            if not math.isfinite(q):
                raise RobotDiffError(f"Joint '{name}' position must be finite")
            positions[name] = q
    for name, joint in model.joints.items():
        if joint.mimic_joint is None:
            continue
        q = multipliers[name] * positions[roots[name]] + offsets[name]
        if not math.isfinite(q):
            raise RobotDiffError(f"Mimic joint '{name}' resolved to a non-finite position")
        if name in supplied and not math.isclose(float(supplied[name]), q, abs_tol=1e-9):
            raise RobotDiffError(
                f"Mimic joint '{name}' override conflicts with master '{roots[name]}'"
            )
        positions[name] = q

    return JointCoordinateMap(roots, multipliers, offsets, positions)
