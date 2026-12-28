"""Independently compare primitive MJCF geometry-derived inertias with MuJoCo.

Run with ``uv run --with mujoco python scripts/check_mjcf_density.py``.
"""

from __future__ import annotations

import json
from pathlib import Path

import mujoco
import numpy as np

from robotdiff.parsers.mjcf_parser import parse_mjcf_string

CASES = {
    "box": '<geom type="box" size="0.1 0.2 0.3" density="750" pos="0.1 0 0"/>',
    "sphere": '<geom type="sphere" size="0.12" density="1250" pos="0 0.2 0"/>',
    "cylinder": (
        '<geom type="cylinder" size="0.08 0.25" density="900" '
        'pos="0 0 0.15" euler="0.2 0.3 0.1"/>'
    ),
}


def main() -> None:
    results = []
    for name, geom in CASES.items():
        xml = (
            '<mujoco><compiler angle="radian"/><worldbody>'
            f'<body name="{name}" pos="0 0 0.5">'
            f'<joint name="{name}_hinge" type="hinge" axis="0 1 0"/>{geom}'
            '</body></worldbody></mujoco>'
        )
        reference = mujoco.MjModel.from_xml_string(xml)
        actual = parse_mjcf_string(xml).links[name]
        body_id = mujoco.mj_name2id(reference, mujoco.mjtObj.mjOBJ_BODY, name)
        rot_flat = np.zeros(9, dtype=np.float64)
        mujoco.mju_quat2Mat(rot_flat, reference.body_iquat[body_id])
        rot = rot_flat.reshape(3, 3)
        expected_inertia = rot @ np.diag(reference.body_inertia[body_id]) @ rot.T
        results.append(
            {
                "geometry": name,
                "mass_error_kg": abs(float(actual.mass - reference.body_mass[body_id])),
                "com_error_m": float(
                    np.linalg.norm(actual.com_local - reference.body_ipos[body_id])
                ),
                "inertia_error_kg_m2": float(
                    np.max(np.abs(actual.inertia_local_3x3 - expected_inertia))
                ),
            }
        )
    payload = {
        "schema_version": "1.0",
        "reference": "MuJoCo",
        "reference_version": mujoco.__version__,
        "cases": results,
        "tolerance": 1e-8,
        "passed": all(
            max(row[k] for k in ("mass_error_kg", "com_error_m", "inertia_error_kg_m2"))
            < 1e-8
            for row in results
        ),
    }
    target = Path("validation/zoo_mjcf_density_reference.json")
    target.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(payload, indent=2))
    if not payload["passed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
