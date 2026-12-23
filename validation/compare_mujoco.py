"""Independent MuJoCo comparison for the equivalent six-DOF MJCF example.

Run: uv run --with mujoco python validation/compare_mujoco.py
"""

from __future__ import annotations

import json
from pathlib import Path

import mujoco
import numpy as np

from robotdiff.analysis import compute_jacobian
from robotdiff.kinematics import compute_kinematics
from robotdiff.parsers.loader import load_robot

MODEL_PATH = Path(__file__).resolve().parents[1] / "examples/six_dof_arm/v1.xml"
GRAVITY = -9.80665


def compare() -> dict[str, object]:
    robot = load_robot(MODEL_PATH)
    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    model.opt.gravity[:] = [0.0, 0.0, GRAVITY]
    data = mujoco.MjData(model)
    rows = []
    rng = np.random.default_rng(20261223)
    for _ in range(100):
        positions = {
            name: float(rng.uniform(joint.lower * 0.8, joint.upper * 0.8))
            for name, joint in robot.joints.items()
        }
        for name, value in positions.items():
            jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
            data.qpos[model.jnt_qposadr[jid]] = value
        mujoco.mj_forward(model, data)
        kin = compute_kinematics(robot, joint_positions=positions)
        position_errors = []
        rotation_errors = []
        for name, transform in kin.link_transforms.items():
            bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name)
            position_errors.append(np.linalg.norm(transform[:3, 3] - data.xpos[bid]))
            rotation_errors.append(
                np.max(np.abs(transform[:3, :3] - data.xmat[bid].reshape(3, 3)))
            )
        jac = compute_jacobian(
            robot, ee_link="ee_gripper_link", joint_positions=positions, kinematics=kin
        )
        assert jac is not None
        linear = np.zeros((3, model.nv))
        angular = np.zeros((3, model.nv))
        ee_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "ee_gripper_link")
        mujoco.mj_jacBody(model, data, linear, angular, ee_id)
        jac_error = np.max(np.abs(jac.jacobian - np.vstack((linear, angular))))

        inertia = np.zeros((3, 3))
        for bid in range(1, model.nbody):
            rotation = data.ximat[bid].reshape(3, 3)
            offset = data.xipos[bid] - data.subtree_com[0]
            inertia += rotation @ np.diag(model.body_inertia[bid]) @ rotation.T
            inertia += model.body_mass[bid] * (
                np.dot(offset, offset) * np.eye(3) - np.outer(offset, offset)
            )
        torque_errors = []
        for name, load in kin.gravity_loads.items():
            jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
            # RobotDiff reports gravitational load; MuJoCo bias is compensation torque.
            torque_errors.append(abs(load.torque_nm + data.qfrc_bias[model.jnt_dofadr[jid]]))
        rows.append(
            {
                "pose": positions,
                "mass_error_kg": abs(kin.total_mass_kg - float(model.body_mass.sum())),
                "com_error_m": float(np.linalg.norm(kin.com_world_m - data.subtree_com[0])),
                "fk_position_max_error_m": float(max(position_errors)),
                "fk_rotation_max_element_error": float(max(rotation_errors)),
                "jacobian_max_element_error": float(jac_error),
                "inertia_max_element_error_kg_m2": float(
                    np.max(np.abs(kin.inertia_total_3x3 - inertia))
                ),
                "gravity_torque_max_error_nm": float(max(torque_errors)),
            }
        )
    tolerances = {
        "mass_error_kg": 1e-9,
        "com_error_m": 1e-9,
        "fk_position_max_error_m": 1e-9,
        "fk_rotation_max_element_error": 1e-9,
        "jacobian_max_element_error": 1e-9,
        "inertia_max_element_error_kg_m2": 1e-9,
        "gravity_torque_max_error_nm": 1e-9,
    }
    passed = all(row[key] <= tolerance for row in rows for key, tolerance in tolerances.items())
    summary = {}
    for key in tolerances:
        values = np.array([row[key] for row in rows], dtype=float)
        summary[key] = {
            "maximum": float(np.max(values)),
            "mean": float(np.mean(values)),
            "rms": float(np.sqrt(np.mean(np.square(values)))),
        }
    return {
        "model": str(MODEL_PATH),
        "reference": "MuJoCo",
        "configuration_seed": 20261223,
        "configuration_count": len(rows),
        "configuration_sampling": "uniform within 80% of each joint's declared range",
        "tolerances": tolerances,
        "summary": summary,
        "poses": rows,
        "passed": passed,
    }


if __name__ == "__main__":
    result = compare()
    output = Path(__file__).with_name("numerical_results.json")
    output.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(f"MuJoCo comparison: {'PASS' if result['passed'] else 'FAIL'}; details in {output}")
    if not result["passed"]:
        raise SystemExit(1)
