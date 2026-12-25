"""Compare local URDF primitive collision and clearance with Coal 3.x.

Run: uv run --with pin python validation/compare_coal.py
Pinocchio supplies URDF collision geometry placements; Coal computes contacts
and distances. The product's pair-exclusion convention is shared explicitly.
"""

from __future__ import annotations

import json
from pathlib import Path

import coal
import numpy as np
import pinocchio as pin

from robotdiff.collision import _adjacent_and_fixed_cluster_pairs, check_self_collisions
from robotdiff.parsers.loader import load_robot

ROOT = Path(__file__).resolve().parent.parent
MODEL_PATH = ROOT / "examples/six_dof_arm/v1.urdf"
CLEARANCE_TOLERANCE_M = 1e-4


def compare() -> dict[str, object]:
    robot = load_robot(MODEL_PATH)
    model = pin.buildModelFromUrdf(str(MODEL_PATH), pin.JointModelFreeFlyer())
    data = model.createData()
    geometry = pin.buildGeomFromUrdf(model, str(MODEL_PATH), pin.GeometryType.COLLISION)
    geometry_data = pin.GeometryData(geometry)
    if geometry.ngeoms != len(robot.links):
        raise ValueError("Expected one primitive collision geometry per robot link")
    ignored = _adjacent_and_fixed_cluster_pairs(robot)
    rng = np.random.default_rng(20261223)
    rows = []
    for _ in range(100):
        q = pin.neutral(model)
        positions = {}
        for name, joint in robot.joints.items():
            if joint.lower is None or joint.upper is None:
                raise ValueError(f"No finite limits for joint '{name}'")
            middle = (joint.lower + joint.upper) / 2
            half_width = (joint.upper - joint.lower) * 0.4
            value = float(rng.uniform(middle - half_width, middle + half_width))
            q[model.idx_qs[model.getJointId(name)]] = value
            positions[name] = value
        pin.updateGeometryPlacements(model, data, geometry, geometry_data, q)
        reference_pairs = set()
        reference_clearance = float("inf")
        checked = 0
        for i, geom_a in enumerate(geometry.geometryObjects):
            for j in range(i + 1, geometry.ngeoms):
                geom_b = geometry.geometryObjects[j]
                link_a, link_b = geom_a.name.removesuffix("_0"), geom_b.name.removesuffix("_0")
                pair = tuple(sorted((link_a, link_b)))
                if pair in ignored:
                    continue
                checked += 1
                transform_a, transform_b = geometry_data.oMg[i], geometry_data.oMg[j]
                collision = coal.CollisionResult()
                coal.collide(
                    geom_a.geometry, transform_a, geom_b.geometry, transform_b,
                    coal.CollisionRequest(), collision,
                )
                if collision.isCollision():
                    reference_pairs.add(pair)
                    reference_clearance = 0.0
                else:
                    distance = coal.distance(
                        geom_a.geometry, transform_a, geom_b.geometry, transform_b,
                        coal.DistanceRequest(), coal.DistanceResult(),
                    )
                    reference_clearance = min(reference_clearance, float(distance))
        measured = check_self_collisions(robot, joint_positions=positions)
        measured_pairs = {pair.pair_key for pair in measured.colliding_pairs}
        if measured.min_clearance_m is None:
            raise ValueError("RobotDiff did not return a minimum clearance")
        rows.append(
            {
                "checked_pairs_reference": checked,
                "checked_pairs_robotdiff": measured.checked_pairs_count,
                "reference_collision_pairs": [list(pair) for pair in sorted(reference_pairs)],
                "robotdiff_collision_pairs": [list(pair) for pair in sorted(measured_pairs)],
                "collision_pair_match": reference_pairs == measured_pairs,
                "reference_clearance_m": reference_clearance,
                "robotdiff_clearance_m": measured.min_clearance_m,
                "clearance_abs_error_m": abs(reference_clearance - measured.min_clearance_m),
            }
        )
    errors = np.array([row["clearance_abs_error_m"] for row in rows])
    mismatches = [i for i, row in enumerate(rows) if not row["collision_pair_match"]]
    pair_count_mismatches = [
        i for i, row in enumerate(rows)
        if row["checked_pairs_reference"] != row["checked_pairs_robotdiff"]
    ]
    return {
        "model": str(MODEL_PATH.relative_to(ROOT)),
        "reference": "Coal",
        "reference_version": coal.__version__,
        "seed": 20261223,
        "configuration_count": len(rows),
        "geometry": "one URDF cylinder or box collision primitive per link",
        "pair_exclusions": "adjacent links and fixed joint clusters, shared convention",
        "clearance_tolerance_m": CLEARANCE_TOLERANCE_M,
        "clearance_error_summary_m": {
            "maximum": float(np.max(errors)),
            "mean": float(np.mean(errors)),
            "rms": float(np.sqrt(np.mean(np.square(errors)))),
        },
        "collision_pair_mismatch_indices": mismatches,
        "checked_pair_count_mismatch_indices": pair_count_mismatches,
        "rows": rows,
        "passed": not mismatches and not pair_count_mismatches
        and float(np.max(errors)) <= CLEARANCE_TOLERANCE_M,
    }


if __name__ == "__main__":
    result = compare()
    output = Path(__file__).with_name("numerical_collision_results.json")
    output.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(f"Coal collision comparison: {'PASS' if result['passed'] else 'FAIL'}")
    if not result["passed"]:
        raise SystemExit(1)
