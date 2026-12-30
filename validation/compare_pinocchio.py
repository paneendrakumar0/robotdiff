"""Independent Pinocchio comparison for local and pinned Unitree URDF robots.

Run: uv run --with pin python validation/compare_pinocchio.py
Run the expanded model benchmark first to populate its ignored model cache.
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pinocchio as pin

from robotdiff.analysis import compute_jacobian, find_default_ee_link
from robotdiff.kinematics import compute_kinematics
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
TOLERANCES = {
    "joint_limit_max_error": 1e-12,
    "mass_error_kg": 1e-8,
    "com_error_m": 1e-8,
    "fk_position_max_error_m": 1e-8,
    "fk_rotation_max_element_error": 1e-8,
    "jacobian_max_element_error": 1e-8,
    "gravity_load_max_error_nm": 1e-8,
}


def compare(path: Path) -> dict[str, object]:
    robot = load_robot(path)
    # The free root preserves the URDF root link's inertia in Pinocchio.
    # Its pose is held neutral; only declared URDF joints are sampled.
    model = pin.buildModelFromUrdf(str(path), pin.JointModelFreeFlyer())
    model.gravity.linear[:] = [0.0, 0.0, -9.80665]
    data = model.createData()
    rng = np.random.default_rng(20261223)
    ee = find_default_ee_link(robot)
    if ee is None:
        raise ValueError("No actuated end link found")
    actuated = [
        (name, joint) for name, joint in robot.joints.items()
        if joint.joint_type in (JointType.REVOLUTE, JointType.PRISMATIC)
    ]
    if len(actuated) != model.njoints - 2:
        raise ValueError("Actuated joint counts differ from Pinocchio")
    limit_errors = []
    for name, joint in actuated:
        jid = model.getJointId(name)
        if jid == 0 or model.joints[jid].nq != 1:
            raise ValueError(f"Cannot map one-DOF joint '{name}' to Pinocchio")
        if joint.lower is None or joint.upper is None:
            raise ValueError(f"No finite limits for joint '{name}'")
        limit_errors.extend(
            (
                abs(joint.lower - model.lowerPositionLimit[model.idx_qs[jid]]),
                abs(joint.upper - model.upperPositionLimit[model.idx_qs[jid]]),
            )
        )
    limit_error = float(max(limit_errors))
    rows = []
    for _ in range(100):
        q = pin.neutral(model)
        positions = {}
        for name, joint in robot.joints.items():
            if joint.joint_type not in (JointType.REVOLUTE, JointType.PRISMATIC):
                continue
            if joint.lower is None or joint.upper is None:
                raise ValueError(f"No finite limits for joint '{name}'")
            middle = (joint.lower + joint.upper) / 2
            half_width = (joint.upper - joint.lower) * 0.4
            value = float(rng.uniform(middle - half_width, middle + half_width))
            jid = model.getJointId(name)
            if jid == 0 or model.joints[jid].nq != 1:
                raise ValueError(f"Cannot map one-DOF joint '{name}' to Pinocchio")
            q[model.idx_qs[jid]] = value
            positions[name] = value
        pin.computeJointJacobians(model, data, q)
        pin.framesForwardKinematics(model, data, q)
        pin_com = pin.centerOfMass(model, data, q)
        pin_gravity = pin.computeGeneralizedGravity(model, data, q)
        kin = compute_kinematics(robot, joint_positions=positions)
        position_errors = []
        rotation_errors = []
        for name, transform in kin.link_transforms.items():
            fid = model.getFrameId(name)
            if fid >= model.nframes:
                raise ValueError(f"URDF link '{name}' absent from Pinocchio frames")
            reference = data.oMf[fid]
            position_errors.append(np.linalg.norm(transform[:3, 3] - reference.translation))
            rotation_errors.append(np.max(np.abs(transform[:3, :3] - reference.rotation)))
        jac = compute_jacobian(robot, ee_link=ee, joint_positions=positions, kinematics=kin)
        if jac is None:
            raise ValueError(f"No RobotDiff Jacobian for '{ee}'")
        pin_jac = pin.getFrameJacobian(
            model, data, model.getFrameId(ee), pin.ReferenceFrame.LOCAL_WORLD_ALIGNED
        )
        columns = [model.idx_vs[model.getJointId(name)] for name in jac.active_joints]
        gravity_errors = []
        for name, load in kin.gravity_loads.items():
            jid = model.getJointId(name)
            gravity_errors.append(abs(load.torque_nm + pin_gravity[model.idx_vs[jid]]))
        if not gravity_errors:
            raise ValueError("No gravity loads were compared")
        rows.append(
            {
                "joint_limit_max_error": limit_error,
                "mass_error_kg": abs(kin.total_mass_kg - pin.computeTotalMass(model)),
                "com_error_m": float(np.linalg.norm(kin.com_world_m - pin_com)),
                "fk_position_max_error_m": float(max(position_errors)),
                "fk_rotation_max_element_error": float(max(rotation_errors)),
                "jacobian_max_element_error": float(
                    np.max(np.abs(jac.jacobian - pin_jac[:, columns]))
                ),
                "gravity_load_max_error_nm": float(max(gravity_errors)),
            }
        )
    summary = {}
    for key in TOLERANCES:
        values = np.array([row[key] for row in rows], dtype=float)
        summary[key] = {
            "maximum": float(np.max(values)),
            "mean": float(np.mean(values)),
            "rms": float(np.sqrt(np.mean(np.square(values)))),
        }
    return {
        "model": str(path.relative_to(ROOT)),
        "reference": "Pinocchio",
        "reference_version": pin.__version__,
        "unitree_commit": UNITREE_COMMIT if path.is_relative_to(UNITREE_ROOT) else None,
        "seed": 20261223,
        "configuration_count": len(rows),
        "link_count": len(robot.links),
        "actuated_joint_count": len(actuated),
        "root_pose": "neutral, held fixed",
        "tolerances": TOLERANCES,
        "summary": summary,
        "passed": all(summary[k]["maximum"] <= v for k, v in TOLERANCES.items()),
    }


if __name__ == "__main__":
    results = []
    for model_path in MODELS:
        try:
            result = compare(model_path)
        except Exception as exc:
            result = {
                "model": str(model_path),
                "passed": False,
                "error": f"{type(exc).__name__}: {exc}",
            }
        results.append(result)
        print(f"{model_path.name}: {'PASS' if result['passed'] else 'FAIL'}", flush=True)
    output = Path(__file__).with_name("numerical_pinocchio_results.json")
    output.write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8")
    if not all(item["passed"] for item in results):
        raise SystemExit(1)
