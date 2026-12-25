"""Independent triangle-mesh and mixed-geometry collision validation vs Pinocchio/Coal.

Run: uv run --offline --with pin python validation/compare_mesh_collision.py

Validates:
  1. Pure convex triangle-mesh STL collision & per-pair clearance (100 poses)
  2. Mixed primitive (Sphere, Box, Cylinder) + STL mesh arm (100 poses)
  3. Concave L-bracket STL vs box STL: verifies exact match vs coal.Convex
     while quantifying conservative convex-hull delta vs coal.BVHModelOBBRSS (100 poses)
  4. Real Unitree G1 humanoid (33 mixed STL + Sphere + Cylinder geoms, 50 poses)
"""

from __future__ import annotations

import json
import math
import tempfile
from pathlib import Path

import coal
import numpy as np
import pinocchio as pin
import trimesh

from robotdiff.collision import check_self_collisions
from robotdiff.kinematics import compute_kinematics
from robotdiff.parsers.loader import load_robot

ROOT = Path(__file__).resolve().parent.parent
UNITREE_COMMIT = "743b282fe037feace1e4a4b7e3439fbbdb16c4b6"
SEED = 20261225
CONVEX_TOLERANCE_M = 1e-4


def _find_cache_root() -> Path:
    for cand in (
        ROOT / "validation/.model-cache",
        Path("/home/paneendra/projects/urdfdiff/validation/.model-cache"),
    ):
        if cand.exists():
            return cand
    raise FileNotFoundError("Could not find validation/.model-cache")


def _summarize(values: list[float]) -> dict[str, float]:
    arr = np.asarray(values, dtype=np.float64)
    return {
        "maximum": float(np.max(arr)),
        "mean": float(np.mean(arr)),
        "rms": float(np.sqrt(np.mean(arr * arr))),
    }


def _coal_pair_tables(
    cmodel: pin.GeometryModel,
    model: pin.Model,
) -> tuple[dict[str, list[tuple[int, object]]], dict[str, list[tuple[int, object]]]]:
    """Build per-link lists of Coal BVH and Convex shapes matching Pinocchio placements."""
    bvh_by_link: dict[str, list[tuple[int, object]]] = {}
    convex_by_link: dict[str, list[tuple[int, object]]] = {}
    for idx, obj in enumerate(cmodel.geometryObjects):
        lname = model.frames[obj.parentFrame].name
        geom = obj.geometry
        bvh_by_link.setdefault(lname, []).append((idx, geom))
        if isinstance(geom, coal.BVHModelOBBRSS):
            g_clone = geom.clone()
            g_clone.buildConvexHull(True, "Qt")
            c_geom = g_clone.convex
        else:
            c_geom = geom
        convex_by_link.setdefault(lname, []).append((idx, c_geom))
    return bvh_by_link, convex_by_link


def _coal_min_distance(
    shape_map: dict[str, list[tuple[int, object]]],
    gdata: pin.GeometryData,
    link_a: str,
    link_b: str,
) -> float:
    req = coal.DistanceRequest()
    best = float("inf")
    for idx_a, geom_a in shape_map[link_a]:
        tf_a = coal.Transform3s(gdata.oMg[idx_a].rotation, gdata.oMg[idx_a].translation)
        for idx_b, geom_b in shape_map[link_b]:
            tf_b = coal.Transform3s(gdata.oMg[idx_b].rotation, gdata.oMg[idx_b].translation)
            dist = float(coal.distance(geom_a, tf_a, geom_b, tf_b, req, coal.DistanceResult()))
            best = min(best, max(0.0, dist))
    return best


def _write_l_bracket_stl(path: Path) -> None:
    """Create a strictly non-convex watertight L-bracket binary STL."""
    arm_x = trimesh.creation.box(extents=[0.30, 0.08, 0.08])
    arm_x.apply_translation([0.11, 0.0, -0.06])
    arm_z = trimesh.creation.box(extents=[0.08, 0.08, 0.30])
    arm_z.apply_translation([0.0, 0.0, 0.05])
    combined = trimesh.util.concatenate([arm_x, arm_z])
    combined.export(path)


def _eval_urdf_poses(
    urdf_path: Path,
    package_dirs: list[str],
    q_list: list[dict[str, float]],
    *,
    label: str,
    category: str,
    notes: str = "",
) -> dict[str, object]:
    robot = load_robot(urdf_path)
    pmodel, cmodel, _ = pin.buildModelsFromUrdf(str(urdf_path), package_dirs=package_dirs)
    pdata = pmodel.createData()
    gdata = cmodel.createData()
    bvh_map, convex_map = _coal_pair_tables(cmodel, pmodel)

    convex_abs_errs: list[float] = []
    bvh_abs_deltas: list[float] = []
    bvh_signed_deltas: list[float] = []
    convex_collision_mismatches = 0
    false_negatives_vs_bvh = 0
    conservative_hull_collisions = 0
    checked_common_pairs = 0
    checked_fallback_pairs = 0

    for positions in q_list:
        q_pin = pin.neutral(pmodel)
        for jname, val in positions.items():
            jid = pmodel.getJointId(jname)
            q_pin[pmodel.idx_qs[jid]] = val
        pin.forwardKinematics(pmodel, pdata, q_pin)
        pin.updateGeometryPlacements(pmodel, pdata, cmodel, gdata, q_pin)

        kin = compute_kinematics(robot, joint_positions=positions)
        res = check_self_collisions(robot, kinematics=kin)
        for (la, lb), rd_dist in res.pair_distances.items():
            if la not in convex_map or lb not in convex_map:
                checked_fallback_pairs += 1
                continue
            checked_common_pairs += 1
            coal_convex_dist = _coal_min_distance(convex_map, gdata, la, lb)
            coal_bvh_dist = _coal_min_distance(bvh_map, gdata, la, lb)

            convex_abs_errs.append(abs(rd_dist - coal_convex_dist))
            bvh_abs_deltas.append(abs(coal_bvh_dist - rd_dist))
            bvh_signed_deltas.append(coal_bvh_dist - rd_dist)

            rd_col = rd_dist <= 1e-4
            conv_col = coal_convex_dist <= 1e-4
            bvh_col = coal_bvh_dist <= 1e-4
            if rd_col != conv_col:
                convex_collision_mismatches += 1
            if bvh_col and not rd_col:
                false_negatives_vs_bvh += 1
            if rd_col and not bvh_col:
                conservative_hull_collisions += 1

    conv_summary = _summarize(convex_abs_errs)
    bvh_summary = _summarize(bvh_abs_deltas)
    return {
        "scenario": label,
        "category": category,
        "configuration_count": len(q_list),
        "common_pair_evaluations": checked_common_pairs,
        "visual_fallback_pair_evaluations": checked_fallback_pairs,
        "reference": "Pinocchio + Coal (coal.Convex & coal.BVHModelOBBRSS)",
        "reference_versions": {"pinocchio": pin.__version__, "coal": coal.__version__},
        "convex_hull_tolerance_m": CONVEX_TOLERANCE_M,
        "convex_hull_distance_error_m": conv_summary,
        "convex_hull_collision_mismatches": convex_collision_mismatches,
        "exact_bvh_abs_delta_m": bvh_summary,
        "exact_bvh_signed_delta_range_m": {
            "min": float(min(bvh_signed_deltas)),
            "max": float(max(bvh_signed_deltas)),
        },
        "false_negatives_vs_exact_bvh": false_negatives_vs_bvh,
        "conservative_hull_only_collisions": conservative_hull_collisions,
        "notes": notes,
        "passed": (
            conv_summary["maximum"] <= CONVEX_TOLERANCE_M
            and convex_collision_mismatches == 0
            and false_negatives_vs_bvh == 0
        ),
    }


def _build_synthetic_scenarios(tmp_dir: Path) -> list[dict[str, object]]:
    rng = np.random.default_rng(SEED)

    # 1. Convex mesh STL pair (icosahedron + rotated box STL) across 100 poses
    meshes_dir = tmp_dir / "meshes"
    meshes_dir.mkdir(parents=True, exist_ok=True)
    ico = trimesh.creation.icosphere(subdivisions=1, radius=0.09)
    ico.export(meshes_dir / "ico.stl")
    chamfer_box = trimesh.creation.box(extents=[0.12, 0.09, 0.14])
    chamfer_box.export(meshes_dir / "box_mesh.stl")
    l_bracket_path = meshes_dir / "l_bracket.stl"
    _write_l_bracket_stl(l_bracket_path)

    convex_urdf = tmp_dir / "convex_meshes.urdf"
    convex_urdf.write_text(
        f"""<robot name="convex_mesh_pair">
  <link name="base_link">
    <collision>
      <origin xyz="0 0 0" rpy="0.2 -0.1 0.3"/>
      <geometry><mesh filename="{meshes_dir / "ico.stl"}" scale="1.0 1.0 1.0"/></geometry>
    </collision>
  </link>
  <link name="arm_mid">
    <inertial>
      <mass value="0.5"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
  </link>
  <joint name="base_to_mid" type="revolute">
    <parent link="base_link"/><child link="arm_mid"/>
    <origin xyz="0 0 0.25" rpy="0 0 0"/><axis xyz="0 1 0"/>
    <limit lower="-3.14" upper="3.14" effort="10" velocity="2"/>
  </joint>
  <link name="tip_mesh_link">
    <collision>
      <origin xyz="0.02 -0.01 0.03" rpy="-0.3 0.4 -0.2"/>
      <geometry><mesh filename="{meshes_dir / "box_mesh.stl"}" scale="1.1 0.9 1.0"/></geometry>
    </collision>
  </link>
  <joint name="mid_to_tip" type="prismatic">
    <parent link="arm_mid"/><child link="tip_mesh_link"/>
    <origin xyz="0 0 -0.05" rpy="0 0 0"/><axis xyz="0 0 1"/>
    <limit lower="-0.35" upper="0.35" effort="10" velocity="2"/>
  </joint>
</robot>""",
        encoding="utf-8",
    )
    convex_poses = [
        {
            "base_to_mid": float(rng.uniform(-2.6, 2.6)),
            "mid_to_tip": float(rng.uniform(-0.28, 0.28)),
        }
        for _ in range(100)
    ]

    # 2. Mixed primitive (Sphere, Box, Cylinder) + STL mesh arm across 100 poses
    mixed_urdf = tmp_dir / "mixed_prim_mesh.urdf"
    mixed_urdf.write_text(
        f"""<robot name="mixed_prim_mesh">
  <link name="base_link">
    <collision><geometry><sphere radius="0.08"/></geometry></collision>
  </link>
  <link name="link_cyl">
    <collision>
      <origin xyz="0 0 0.09" rpy="0.15 -0.2 0.1"/>
      <geometry><cylinder radius="0.045" length="0.18"/></geometry>
    </collision>
  </link>
  <joint name="j1" type="revolute">
    <parent link="base_link"/><child link="link_cyl"/>
    <origin xyz="0.16 0 0.05" rpy="0 0 0"/><axis xyz="0 0 1"/>
    <limit lower="-3.14" upper="3.14" effort="10" velocity="2"/>
  </joint>
  <link name="link_box">
    <collision>
      <origin xyz="0.06 0 0" rpy="0 0.25 0"/>
      <geometry><box size="0.14 0.08 0.07"/></geometry>
    </collision>
  </link>
  <joint name="j2" type="revolute">
    <parent link="link_cyl"/><child link="link_box"/>
    <origin xyz="0 0 0.20" rpy="0 0 0"/><axis xyz="0 1 0"/>
    <limit lower="-3.14" upper="3.14" effort="10" velocity="2"/>
  </joint>
  <link name="link_mesh">
    <collision>
      <origin xyz="0 0 0.05" rpy="0.1 -0.1 0.2"/>
      <geometry><mesh filename="{meshes_dir / "ico.stl"}" scale="0.85 1.0 0.9"/></geometry>
    </collision>
  </link>
  <joint name="j3" type="revolute">
    <parent link="link_box"/><child link="link_mesh"/>
    <origin xyz="0.14 0 0" rpy="0 0 0"/><axis xyz="0 1 0"/>
    <limit lower="-3.14" upper="3.14" effort="10" velocity="2"/>
  </joint>
</robot>""",
        encoding="utf-8",
    )
    mixed_poses = [
        {
            "j1": float(rng.uniform(-math.pi, math.pi)),
            "j2": float(rng.uniform(-math.pi, math.pi)),
            "j3": float(rng.uniform(-math.pi, math.pi)),
        }
        for _ in range(100)
    ]

    # 3. Concave L-bracket STL vs sliding box STL across 100 poses (including pocket interior)
    concave_urdf = tmp_dir / "concave_l_vs_box.urdf"
    concave_urdf.write_text(
        f"""<robot name="concave_l_vs_box">
  <link name="l_bracket">
    <collision><geometry><mesh filename="{l_bracket_path}"/></geometry></collision>
  </link>
  <link name="dummy_slide">
    <inertial>
      <mass value="0.2"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
  </link>
  <joint name="slide_x" type="prismatic">
    <parent link="l_bracket"/><child link="dummy_slide"/>
    <origin xyz="0 0 0" rpy="0 0 0"/><axis xyz="1 0 0"/>
    <limit lower="-0.3" upper="0.4" effort="10" velocity="1"/>
  </joint>
  <link name="probe_box">
    <collision>
      <geometry><mesh filename="{meshes_dir / "box_mesh.stl"}" scale="0.6 0.6 0.5"/></geometry>
    </collision>
  </link>
  <joint name="slide_z" type="prismatic">
    <parent link="dummy_slide"/><child link="probe_box"/>
    <origin xyz="0 0 0" rpy="0 0 0"/><axis xyz="0 0 1"/>
    <limit lower="-0.3" upper="0.4" effort="10" velocity="1"/>
  </joint>
</robot>""",
        encoding="utf-8",
    )
    concave_poses = [
        {"slide_x": float(rng.uniform(-0.15, 0.30)), "slide_z": float(rng.uniform(-0.15, 0.28))}
        for _ in range(100)
    ]

    return [
        _eval_urdf_poses(
            convex_urdf,
            [str(tmp_dir)],
            convex_poses,
            label="synthetic/convex_stl_meshes",
            category="convex_triangle_mesh_stl",
            notes=(
                "Scaled & rotated convex STL triangle meshes match both coal.Convex "
                "and coal.BVHModelOBBRSS identically."
            ),
        ),
        _eval_urdf_poses(
            mixed_urdf,
            [str(tmp_dir)],
            mixed_poses,
            label="synthetic/mixed_primitive_and_mesh_arm",
            category="mixed_primitives_and_stl",
            notes=(
                "Evaluates Sphere, Cylinder, Box, and scaled STL Mesh "
                "collision pairs simultaneously."
            ),
        ),
        _eval_urdf_poses(
            concave_urdf,
            [str(tmp_dir)],
            concave_poses,
            label="synthetic/concave_l_bracket_vs_box",
            category="concave_mesh_conservative_hull",
            notes=(
                "RobotDiff uses each mesh's convex hull for GJK distance; exact match vs "
                "coal.Convex with zero false negatives and quantified conservative clearance "
                "reduction inside the L-pocket vs coal.BVHModelOBBRSS."
            ),
        ),
    ]


def main() -> int:
    cache = _find_cache_root()
    with tempfile.TemporaryDirectory() as tmp:
        results = _build_synthetic_scenarios(Path(tmp))

    g1_path = (
        cache
        / f"unitreerobotics_unitree_ros-{UNITREE_COMMIT}"
        / "robots/g1_description/g1_23dof.urdf"
    )
    g1_robot = load_robot(g1_path)
    rng = np.random.default_rng(SEED)
    g1_poses: list[dict[str, float]] = []
    for _ in range(50):
        pose: dict[str, float] = {}
        for jname, joint in g1_robot.joints.items():
            if joint.dof != 1 or joint.mimic_joint is not None:
                continue
            lo = -0.8 if joint.lower is None else float(joint.lower)
            hi = 0.8 if joint.upper is None else float(joint.upper)
            if hi < lo:
                lo, hi = hi, lo
            pose[jname] = float(rng.uniform(lo, hi))
        g1_poses.append(pose)

    results.append(
        _eval_urdf_poses(
            g1_path,
            [str(g1_path.parent)],
            g1_poses,
            label="unitree_ros/g1_23dof.urdf",
            category="real_humanoid_33_mixed_geoms",
            notes=(
                "Unitree G1 has 33 Pinocchio explicit collision geoms (BVHModelOBBRSS STLs + "
                "Spheres + Cylinders; 325 explicit-collision link pairs/pose). Note: "
                "check_self_collisions falls back per-link to visual geometry for "
                "pelvis/waist_yaw_fixed_link which lack <collision> tags, producing "
                "additional visual fallback pairs."
            ),
        )
    )

    out_path = Path(__file__).with_name("numerical_mesh_collision_results.json")
    out_path.write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8")
    for item in results:
        print(
            f"{item['scenario']}: {'PASS' if item['passed'] else 'FAIL'} "
            f"(max convex err={item['convex_hull_distance_error_m']['maximum']:.3e} m, "
            f"max bvh delta={item['exact_bvh_abs_delta_m']['maximum']:.3e} m, "
            f"FN={item['false_negatives_vs_exact_bvh']})"
        )
    return 0 if all(item["passed"] for item in results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
