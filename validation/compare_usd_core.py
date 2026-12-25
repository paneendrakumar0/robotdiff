"""Check pinned articulated OpenUSD assets against OpenUSD's pxr stage API.

Run: uv run --with usd-core python validation/compare_usd_core.py
Run the expanded benchmark first to populate its ignored model cache.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
from pxr import Usd, UsdGeom, UsdPhysics

from robotdiff.kinematics import compute_kinematics
from robotdiff.parsers.loader import load_robot

ROOT = Path(__file__).resolve().parent.parent
COMMIT = "c0ce39013f72dfbd832d0560cb398c13c6376ee4"
ASSETS = (
    ROOT / "validation/.model-cache" / f"newton-physics_newton-{COMMIT}"
    / "newton/examples/assets"
)
MODELS = ("cartpole.usda", "boxes_fourbar.usda")
AXES = {"X": np.array([1.0, 0.0, 0.0]), "Y": np.array([0.0, 1.0, 0.0]),
        "Z": np.array([0.0, 0.0, 1.0])}


def _target_name(joint: UsdPhysics.Joint, which: int) -> str:
    targets = joint.GetBody0Rel().GetTargets() if which == 0 else joint.GetBody1Rel().GetTargets()
    return str(targets[0].name) if targets else "world"


def compare(name: str) -> dict[str, object]:
    path = ASSETS / name
    stage = Usd.Stage.Open(str(path))
    if stage is None:
        raise ValueError(f"OpenUSD could not open {path}")
    robot = load_robot(path)
    rigid_bodies = [p for p in stage.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)]
    physics_joints = [p for p in stage.Traverse() if p.GetTypeName().endswith("Joint")]
    if not rigid_bodies or not physics_joints:
        raise ValueError("Stage has no rigid bodies or physics joints")
    meters_per_unit = float(UsdGeom.GetStageMetersPerUnit(stage))
    mass_errors = []
    inertia_errors = []
    missing_mass = []
    missing_inertia = []
    for prim in rigid_bodies:
        link = robot.links[prim.GetName()]
        mass_attr = prim.GetAttribute("physics:mass")
        if mass_attr and mass_attr.HasAuthoredValueOpinion():
            mass_errors.append(abs(link.mass - float(mass_attr.Get())))
        else:
            missing_mass.append(prim.GetName())
        inertia_attr = prim.GetAttribute("physics:diagonalInertia")
        if inertia_attr and inertia_attr.HasAuthoredValueOpinion():
            expected = np.asarray(inertia_attr.Get(), dtype=float) * meters_per_unit**2
            inertia_errors.append(float(np.max(np.abs(np.diag(link.inertia_local_3x3) - expected))))
        else:
            missing_inertia.append(prim.GetName())
    joint_edges_match = True
    axis_errors = []
    limit_errors = []
    for prim in physics_joints:
        reference = UsdPhysics.Joint(prim)
        joint = robot.joints[prim.GetName()]
        joint_edges_match &= (
            joint.parent == _target_name(reference, 0)
            and joint.child == _target_name(reference, 1)
        )
        axis_attr = prim.GetAttribute("physics:axis")
        if axis_attr and axis_attr.HasAuthoredValueOpinion():
            axis_errors.append(float(np.max(np.abs(joint.axis - AXES[str(axis_attr.Get())]))))
        for side in ("lower", "upper"):
            attr = prim.GetAttribute(f"physics:{side}Limit")
            if attr and attr.HasAuthoredValueOpinion():
                value = float(attr.Get())
                if "Revolute" in prim.GetTypeName():
                    value = math.radians(value)
                elif "Prismatic" in prim.GetTypeName():
                    value *= meters_per_unit
                measured = getattr(joint, side)
                if measured is None:
                    raise ValueError(f"Joint {joint.name} omitted authored {side} limit")
                limit_errors.append(abs(measured - value))
    warning_codes = {warning.code for warning in robot.warnings}
    expected_missing_warnings = (
        (not missing_mass or "usd_mass_unspecified" in warning_codes)
        and (not missing_inertia or "usd_inertia_unspecified" in warning_codes)
    )
    static_fk_error_m = None
    if name == "cartpole.usda":
        cache = UsdGeom.XformCache()
        kin = compute_kinematics(robot)
        static_fk_error_m = max(
            float(np.linalg.norm(
                kin.link_transforms[prim.GetName()][:3, 3]
                - np.asarray(cache.GetLocalToWorldTransform(prim).ExtractTranslation())
            ))
            for prim in rigid_bodies
        )
    is_closed_loop = name == "boxes_fourbar.usda"
    has_loop_warning = "unsupported_closed_loop_articulation" in warning_codes
    passed = (
        joint_edges_match
        and max(mass_errors, default=0.0) <= 1e-8
        and max(inertia_errors, default=0.0) <= 1e-8
        and max(axis_errors, default=0.0) <= 1e-8
        and max(limit_errors, default=0.0) <= 1e-8
        and expected_missing_warnings
        and (static_fk_error_m is None or static_fk_error_m <= 1e-6)
        and has_loop_warning == is_closed_loop
    )
    return {
        "model": name,
        "repository": "https://github.com/newton-physics/newton",
        "commit": COMMIT,
        "reference": "OpenUSD usd-core",
        "reference_version": list(Usd.GetVersion()),
        "rigid_body_count": len(rigid_bodies),
        "joint_count": len(physics_joints),
        "joint_edges_match": bool(joint_edges_match),
        "max_explicit_mass_error_kg": max(mass_errors, default=0.0),
        "max_explicit_inertia_diagonal_error_kg_m2": max(inertia_errors, default=0.0),
        "max_joint_axis_error": max(axis_errors, default=0.0),
        "max_joint_limit_error": max(limit_errors, default=0.0),
        "static_fk_max_position_error_m": static_fk_error_m,
        "missing_explicit_mass_links": missing_mass,
        "missing_explicit_inertia_links": missing_inertia,
        "warning_codes": sorted(warning_codes),
        "closed_loop_unsupported": has_loop_warning,
        "mesh_resolution": "not applicable: these two assets use inline primitives",
        "passed": bool(passed),
    }


if __name__ == "__main__":
    rows = []
    for model_name in MODELS:
        try:
            row = compare(model_name)
        except Exception as exc:
            row = {"model": model_name, "passed": False, "error": f"{type(exc).__name__}: {exc}"}
        rows.append(row)
        print(f"{model_name}: {'PASS' if row['passed'] else 'FAIL'}", flush=True)
    output = Path(__file__).with_name("numerical_usd_results.json")
    output.write_text(json.dumps(rows, indent=2) + "\n", encoding="utf-8")
    if not all(row["passed"] for row in rows):
        raise SystemExit(1)
