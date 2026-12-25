"""Compare seeded RobotDiff workspace estimates with Pinocchio poses.

Run: uv run --with pin python validation/compare_workspace_pinocchio.py
The comparison reproduces RobotDiff's sample order, then computes FK and
gravity independently in Pinocchio for the identical configurations.
"""

from __future__ import annotations

import json
import math
from collections import deque
from pathlib import Path

import numpy as np
import pinocchio as pin
from scipy.spatial import ConvexHull

from robotdiff.analysis import _bfs_tree, find_default_ee_link, sweep_workspace
from robotdiff.models import JointType
from robotdiff.parsers.loader import load_robot

ROOT = Path(__file__).resolve().parent.parent
UNITREE_COMMIT = "743b282fe037feace1e4a4b7e3439fbbdb16c4b6"
UNITREE_ROOT = (
    ROOT / "validation/.model-cache" / f"unitreerobotics_unitree_ros-{UNITREE_COMMIT}"
)
MODELS = (
    ROOT / "examples/six_dof_arm/v1.urdf",
    UNITREE_ROOT / "robots/go2_description/urdf/go2_description.urdf",
    UNITREE_ROOT / "robots/g1_description/g1_23dof.urdf",
)
SAMPLES = 100
SEED = 42
TOLERANCES = {
    "bbox_max_element_error_m": 1e-8,
    "bbox_min_element_error_m": 1e-8,
    "bbox_volume_error_m3": 1e-8,
    "hull_volume_error_m3": 1e-8,
    "max_reach_error_mm": 1e-5,
    "sampled_gravity_peak_max_error": 1e-8,
}


def _sampled_joints(robot) -> list:
    parents, children = _bfs_tree(robot)
    queue = deque([robot.root_link])
    traversed = []
    while queue:
        parent = queue.popleft()
        for child in children.get(parent, ()):
            traversed.append(parents[child][1])
            queue.append(child)
    return [
        joint for joint in traversed
        if joint.joint_type in (JointType.REVOLUTE, JointType.CONTINUOUS, JointType.PRISMATIC)
        and joint.mimic_joint is None
    ]


def compare(path: Path) -> dict[str, object]:
    robot = load_robot(path)
    ee = find_default_ee_link(robot, min_actuated_dofs=1)
    if ee is None:
        raise ValueError("No actuated end link")
    measured = sweep_workspace(robot, samples=SAMPLES, seed=SEED, ee_link=ee)
    pin_model = pin.buildModelFromUrdf(str(path), pin.JointModelFreeFlyer())
    pin_model.gravity.linear[:] = [0.0, 0.0, -9.80665]
    pin_data = pin_model.createData()
    joints = _sampled_joints(robot)
    if not joints or any(j.lower is None or j.upper is None for j in joints):
        raise ValueError("Expected sampled joints with finite bounds")
    lower = np.array([j.lower for j in joints], dtype=float)
    upper = np.array([j.upper for j in joints], dtype=float)
    samples = np.random.default_rng(SEED).uniform(lower, upper, size=(SAMPLES, len(joints)))
    points = np.zeros((SAMPLES, 3))
    max_reach_mm = 0.0
    peaks = {j.name: 0.0 for j in joints}
    for index, row in enumerate(samples):
        q = pin.neutral(pin_model)
        for joint, value in zip(joints, row, strict=True):
            jid = pin_model.getJointId(joint.name)
            if jid == 0 or pin_model.joints[jid].nq != 1:
                raise ValueError(f"Cannot map joint '{joint.name}' to Pinocchio")
            q[pin_model.idx_qs[jid]] = value
        pin.framesForwardKinematics(pin_model, pin_data, q)
        points[index] = pin_data.oMf[pin_model.getFrameId(ee)].translation
        max_reach_mm = max(
            max_reach_mm,
            *(1000.0 * np.linalg.norm(pin_data.oMf[pin_model.getFrameId(name)].translation)
              for name in robot.links),
        )
        gravity = pin.computeGeneralizedGravity(pin_model, pin_data, q)
        for joint in joints:
            jid = pin_model.getJointId(joint.name)
            peaks[joint.name] = max(peaks[joint.name], abs(float(gravity[pin_model.idx_vs[jid]])))
    bbox_min = points.min(axis=0)
    bbox_max = points.max(axis=0)
    bbox_volume = math.prod(bbox_max - bbox_min)
    hull_volume = float(ConvexHull(points).volume)
    common_peaks = set(peaks) & set(measured.joint_peaks)
    if not common_peaks:
        raise ValueError("No sampled gravity peaks to compare")
    errors = {
        "bbox_max_element_error_m": float(np.max(np.abs(bbox_max - measured.bbox_max_m))),
        "bbox_min_element_error_m": float(np.max(np.abs(bbox_min - measured.bbox_min_m))),
        "bbox_volume_error_m3": abs(bbox_volume - measured.bbox_volume_m3),
        "hull_volume_error_m3": abs(hull_volume - measured.hull_volume_m3),
        "max_reach_error_mm": abs(max_reach_mm - measured.max_reach_mm),
        "sampled_gravity_peak_max_error": max(
            abs(peaks[name] - measured.joint_peaks[name].peak_abs_torque)
            for name in common_peaks
        ),
    }
    return {
        "model": str(path.relative_to(ROOT)),
        "reference": "Pinocchio",
        "seed": SEED,
        "configuration_count": SAMPLES,
        "end_link": ee,
        "matched_gravity_joint_count": len(common_peaks),
        "tolerances": TOLERANCES,
        "errors": errors,
        "passed": all(errors[key] <= limit for key, limit in TOLERANCES.items()),
    }


if __name__ == "__main__":
    results = []
    for path in MODELS:
        try:
            result = compare(path)
        except Exception as exc:
            result = {"model": str(path), "passed": False, "error": f"{type(exc).__name__}: {exc}"}
        results.append(result)
        print(f"{path.name}: {'PASS' if result['passed'] else 'FAIL'}", flush=True)
    output = Path(__file__).with_name("numerical_workspace_results.json")
    output.write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8")
    if not all(item["passed"] for item in results):
        raise SystemExit(1)
