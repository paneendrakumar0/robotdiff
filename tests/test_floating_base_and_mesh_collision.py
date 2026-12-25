"""Unit tests for moving floating-base kinematics/Jacobians and mesh collision distances."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest
import trimesh
from scipy.spatial.transform import Rotation

from robotdiff.analysis import compute_jacobian
from robotdiff.collision import check_self_collisions
from robotdiff.kinematics import compute_kinematics, se3_from_xyz_rpy
from robotdiff.parsers.loader import load_robot

FIXTURES = Path(__file__).resolve().parent / "fixtures"


def test_moving_floating_base_kinematics_inertia_and_gravity_transform() -> None:
    model = load_robot(FIXTURES / "arm_v1.urdf")
    moving_names = [j.name for j in model.joints.values() if j.is_moving]
    pose = {name: 0.35 if i % 2 == 0 else -0.45 for i, name in enumerate(moving_names)}

    kin_id = compute_kinematics(model, joint_positions=pose)
    r_base = Rotation.from_euler("xyz", [0.4, -0.3, 0.7]).as_matrix()
    p_base = np.array([1.2, -0.5, 0.8], dtype=np.float64)
    t_base = np.eye(4, dtype=np.float64)
    t_base[:3, :3] = r_base
    t_base[:3, 3] = p_base

    kin_mv = compute_kinematics(model, joint_positions=pose, base_transform=t_base)

    # Link transforms & CoM transform rigidly with t_base; total mass & reach stay invariant.
    assert kin_mv.total_mass_kg == pytest.approx(kin_id.total_mass_kg, abs=1e-12)
    assert kin_mv.reach_mm == pytest.approx(kin_id.reach_mm, abs=1e-9)
    assert np.allclose(kin_mv.com_world_m, r_base @ kin_id.com_world_m + p_base, atol=1e-12)
    for lname, mat in kin_id.link_transforms.items():
        assert np.allclose(kin_mv.link_transforms[lname], t_base @ mat, atol=1e-12)

    # World-frame composite 3x3 inertia tensor transforms as R_base * I_0 * R_base^T.
    expected_inertia = r_base @ kin_id.inertia_total_3x3 @ r_base.T
    assert np.allclose(kin_mv.inertia_total_3x3, expected_inertia, atol=1e-12)
    assert np.allclose(
        np.linalg.eigvalsh(kin_mv.inertia_total_3x3),
        np.linalg.eigvalsh(kin_id.inertia_total_3x3),
        atol=1e-12,
    )

    # Tilting the base shifts joint axes relative to world gravity [0, 0, -g], changing torques.
    assert any(
        abs(kin_mv.gravity_loads[jname].torque_nm - kin_id.gravity_loads[jname].torque_nm) > 1e-3
        for jname in kin_id.gravity_loads
    )

    with pytest.raises(ValueError, match="finite 4x4"):
        compute_kinematics(model, base_transform=np.full((4, 4), math.nan))


def test_floating_base_jacobian_frames_and_columns() -> None:
    model = load_robot(FIXTURES / "arm_v1.urdf")
    moving_names = [j.name for j in model.joints.values() if j.is_moving]
    pose = {name: 0.2 if i % 2 == 0 else -0.3 for i, name in enumerate(moving_names)}
    t_base = se3_from_xyz_rpy([0.3, -0.2, 0.5], [0.25, -0.35, 0.6])
    kin = compute_kinematics(model, joint_positions=pose, base_transform=t_base)

    jac_fixed = compute_jacobian(model, joint_positions=pose, kinematics=kin)
    jac_world = compute_jacobian(
        model,
        joint_positions=pose,
        kinematics=kin,
        include_floating_base=True,
        base_velocity_frame="world",
    )
    jac_body = compute_jacobian(
        model,
        joint_positions=pose,
        kinematics=kin,
        include_floating_base=True,
        base_velocity_frame="body",
    )
    jac_mixed = compute_jacobian(
        model,
        joint_positions=pose,
        kinematics=kin,
        include_floating_base=True,
        base_velocity_frame="mixed",
    )
    assert jac_fixed is not None
    assert jac_world is not None and jac_body is not None and jac_mixed is not None
    assert jac_world.jacobian.shape == (6, 6 + jac_fixed.jacobian.shape[1])
    assert jac_world.active_joints[:6] == [
        "floating_base_tx",
        "floating_base_ty",
        "floating_base_tz",
        "floating_base_rx",
        "floating_base_ry",
        "floating_base_rz",
    ]
    assert np.allclose(jac_world.jacobian[:, 6:], jac_fixed.jacobian, atol=1e-12)
    assert np.allclose(jac_world.jacobian[:3, :3], np.eye(3), atol=1e-12)
    assert np.allclose(jac_body.jacobian[:3, :3], t_base[:3, :3], atol=1e-12)
    assert np.allclose(jac_mixed.jacobian[:3, :3], np.eye(3), atol=1e-12)
    assert np.allclose(jac_mixed.jacobian[3:, 3:6], t_base[:3, :3], atol=1e-12)

    with pytest.raises(ValueError, match="Unsupported base_velocity_frame"):
        compute_jacobian(
            model,
            kinematics=kin,
            include_floating_base=True,
            base_velocity_frame="invalid",  # type: ignore[arg-type]
        )


def test_mixed_primitive_and_stl_mesh_collision_pair_distances(tmp_path: Path) -> None:
    box_stl = tmp_path / "box.stl"
    sphere_stl = tmp_path / "sphere.stl"
    trimesh.creation.box(extents=(0.2, 0.2, 0.2)).export(box_stl)
    trimesh.creation.icosphere(subdivisions=2, radius=0.1).export(sphere_stl)

    urdf_path = tmp_path / "mixed.urdf"
    urdf_path.write_text(
        f"""<?xml version="1.0"?>
<robot name="mixed_mesh_arm">
  <link name="base_link">
    <inertial><mass value="1.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial>
    <collision><geometry><mesh filename="{box_stl.name}"/></geometry></collision>
  </link>
  <joint name="j1" type="prismatic">
    <parent link="base_link"/>
    <child link="mid_link"/>
    <origin xyz="0.5 0 0"/>
    <axis xyz="1 0 0"/>
    <limit lower="-1.0" upper="1.0" effort="10" velocity="1"/>
  </joint>
  <link name="mid_link">
    <inertial><mass value="1.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial>
    <collision><geometry><sphere radius="0.1"/></geometry></collision>
  </link>
  <joint name="j2" type="prismatic">
    <parent link="mid_link"/>
    <child link="tip_link"/>
    <origin xyz="0.5 0 0"/>
    <axis xyz="1 0 0"/>
    <limit lower="-2.0" upper="2.0" effort="10" velocity="1"/>
  </joint>
  <link name="tip_link">
    <inertial><mass value="1.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial>
    <collision><geometry><mesh filename="{sphere_stl.name}"/></geometry></collision>
  </link>
</robot>
""",
        encoding="utf-8",
    )
    model = load_robot(urdf_path)
    # Separated: base [-0.1, 0.1] and tip centered at 1.0 with radius 0.1 -> ~0.8 m gap
    res_sep = check_self_collisions(model, joint_positions={"j1": 0.0, "j2": 0.0})
    assert res_sep.checked_pairs_count == 1
    assert not res_sep.colliding_pairs
    assert res_sep.pair_distances[("base_link", "tip_link")] == pytest.approx(0.8, abs=5e-3)
    assert res_sep.min_clearance_m == pytest.approx(0.8, abs=5e-3)

    # Moved back onto base_link -> collision detected
    res_col = check_self_collisions(model, joint_positions={"j1": 0.0, "j2": -0.95})
    assert len(res_col.colliding_pairs) == 1
    assert res_col.colliding_pairs[0].pair_key == ("base_link", "tip_link")
    assert res_col.pair_distances[("base_link", "tip_link")] == 0.0
    assert res_col.min_clearance_m == 0.0
