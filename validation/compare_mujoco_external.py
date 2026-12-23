"""Compare pinned external MJCF robots with MuJoCo at 100 seeded poses each.

Run: uv run --with mujoco python validation/compare_mujoco_external.py
Upstream models are read from the benchmark's ignored sparse checkout cache.
"""

from __future__ import annotations

import json
from pathlib import Path

import mujoco
import numpy as np

from robotdiff.analysis import compute_jacobian
from robotdiff.kinematics import compute_kinematics
from robotdiff.models import JointType
from robotdiff.parsers.loader import load_robot

COMMIT = "c78175e250ba36b0c131b8886bdce64eb77bb22a"
ROOT = (
    Path(__file__).resolve().parent
    / ".model-cache"
    / f"google-deepmind_mujoco_menagerie-{COMMIT}"
)
MODELS = (
    "dynamixel_2r/dynamixel_2r.xml",
    "fanuc_crx5ia/crx5ia.xml",
    "franka_emika_panda/panda.xml",
    "agilex_piper/piper.xml",
    "anybotics_anymal_b/anymal_b.xml",
)
TOLERANCES = {
    "mass_error_kg": 1e-8,
    "com_error_m": 1e-8,
    "fk_position_max_error_m": 1e-8,
    "fk_rotation_max_element_error": 1e-8,
    "jacobian_max_element_error": 1e-8,
    "inertia_max_element_error_kg_m2": 1e-8,
    "gravity_load_max_error": 1e-8,
}
ACTUATED = {JointType.REVOLUTE, JointType.CONTINUOUS, JointType.PRISMATIC}


def _sample(robot, rng: np.random.Generator) -> dict[str, float]:
    result = {}
    for name, joint in robot.joints.items():
        if joint.joint_type not in ACTUATED:
            continue
        if joint.lower is not None and joint.upper is not None:
            middle = (joint.lower + joint.upper) / 2
            half_width = (joint.upper - joint.lower) * 0.4
            result[name] = float(rng.uniform(middle - half_width, middle + half_width))
        elif joint.joint_type == JointType.PRISMATIC:
            result[name] = float(rng.uniform(-0.1, 0.1))
        else:
            result[name] = float(rng.uniform(-np.pi / 2, np.pi / 2))
    return result


def _reference_inertia(model: mujoco.MjModel, data: mujoco.MjData) -> np.ndarray:
    matrix = np.zeros((3, 3))
    for bid in range(1, model.nbody):
        rotation = data.ximat[bid].reshape(3, 3)
        offset = data.xipos[bid] - data.subtree_com[0]
        matrix += rotation @ np.diag(model.body_inertia[bid]) @ rotation.T
        matrix += model.body_mass[bid] * (
            np.dot(offset, offset) * np.eye(3) - np.outer(offset, offset)
        )
    return matrix


def compare_model(relative_path: str) -> dict[str, object]:
    path = ROOT / relative_path
    robot = load_robot(path)
    model = mujoco.MjModel.from_xml_path(str(path))
    model.opt.gravity[:] = [0.0, 0.0, -9.80665]
    data = mujoco.MjData(model)
    rng = np.random.default_rng(20261223)
    rows = []
    actuated_names = [n for n, j in robot.joints.items() if j.joint_type in ACTUATED]
    for _ in range(100):
        positions = _sample(robot, rng)
        for name, value in positions.items():
            jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
            if jid < 0:
                raise ValueError(f"RobotDiff joint '{name}' absent from MuJoCo model")
            data.qpos[model.jnt_qposadr[jid]] = value
        mujoco.mj_forward(model, data)
        kin = compute_kinematics(robot, joint_positions=positions)
        position_errors = []
        rotation_errors = []
        for name, transform in kin.link_transforms.items():
            bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name)
            if bid < 0:
                raise ValueError(f"RobotDiff link '{name}' absent from MuJoCo model")
            position_errors.append(np.linalg.norm(transform[:3, 3] - data.xpos[bid]))
            rotation_errors.append(
                np.max(np.abs(transform[:3, :3] - data.xmat[bid].reshape(3, 3)))
            )
        # Use the last body as an end effector; compare only RobotDiff's active
        # chain columns, since MuJoCo also includes other branches and free-base DOFs.
        ee = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, model.nbody - 1)
        jac = compute_jacobian(robot, ee_link=ee, joint_positions=positions, kinematics=kin)
        if jac is None:
            raise ValueError(f"No Jacobian for end-effector '{ee}'")
        linear = np.zeros((3, model.nv))
        angular = np.zeros((3, model.nv))
        mujoco.mj_jacBody(model, data, linear, angular, model.nbody - 1)
        columns = [
            model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)]
            for name in jac.active_joints
        ]
        reference_jac = np.vstack((linear[:, columns], angular[:, columns]))
        gravity_errors = []
        for name in actuated_names:
            load = kin.gravity_loads.get(name)
            if load is None:
                continue
            jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
            gravity_errors.append(abs(load.torque_nm + data.qfrc_bias[model.jnt_dofadr[jid]]))
        rows.append(
            {
                "mass_error_kg": abs(kin.total_mass_kg - float(model.body_mass.sum())),
                "com_error_m": float(np.linalg.norm(kin.com_world_m - data.subtree_com[0])),
                "fk_position_max_error_m": float(max(position_errors)),
                "fk_rotation_max_element_error": float(max(rotation_errors)),
                "jacobian_max_element_error": float(
                    np.max(np.abs(jac.jacobian - reference_jac))
                ),
                "inertia_max_element_error_kg_m2": float(
                    np.max(np.abs(kin.inertia_total_3x3 - _reference_inertia(model, data)))
                ),
                "gravity_load_max_error": float(max(gravity_errors, default=0.0)),
            }
        )
    summary = {}
    for key in TOLERANCES:
        values = np.array([row[key] for row in rows])
        summary[key] = {
            "maximum": float(np.max(values)),
            "mean": float(np.mean(values)),
            "rms": float(np.sqrt(np.mean(np.square(values)))),
        }
    return {
        "model": relative_path,
        "repository": "https://github.com/google-deepmind/mujoco_menagerie",
        "commit": COMMIT,
        "reference": "MuJoCo",
        "seed": 20261223,
        "configuration_count": len(rows),
        "floating_base_configuration": "MuJoCo default pose, held fixed",
        "tolerances": TOLERANCES,
        "summary": summary,
        "passed": all(summary[k]["maximum"] <= v for k, v in TOLERANCES.items()),
    }


if __name__ == "__main__":
    results = []
    for name in MODELS:
        try:
            result = compare_model(name)
        except Exception as exc:
            result = {"model": name, "passed": False, "error": f"{type(exc).__name__}: {exc}"}
        results.append(result)
        print(f"{name}: {'PASS' if result['passed'] else 'FAIL'}", flush=True)
    output = Path(__file__).with_name("numerical_external_results.json")
    output.write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8")
    if not all(item["passed"] for item in results):
        raise SystemExit(1)
