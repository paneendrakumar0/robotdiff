"""Unit tests for forward kinematics, CoM, Parallel Axis Theorem inertia, and reach."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import trimesh

from robotdiff.kinematics import compute_kinematics
from robotdiff.models import (
    Geometry,
    GeometryKind,
    Joint,
    JointType,
    Link,
    RobotModel,
    SourceFormat,
)
from robotdiff.parsers import load_robot

FIXTURES = Path(__file__).parent / "fixtures"


def test_arm_v1_exact_com_fk_and_reach() -> None:
    model = load_robot(FIXTURES / "arm_v1.urdf")
    kin = compute_kinematics(model)

    assert math.isclose(kin.total_mass_kg, 9.6, rel_tol=1e-12)
    assert kin.dof_count == 3
    assert kin.unreachable_links == []

    # Exact world CoM: (0.11875, 0.0, 0.24375)
    assert np.allclose(kin.com_world_m, [0.11875, 0.0, 0.24375], atol=1e-12)

    # Exact link origin transforms
    assert np.allclose(kin.link_transforms["base_link"][:3, 3], [0.0, 0.0, 0.0], atol=1e-12)
    assert np.allclose(kin.link_transforms["link1"][:3, 3], [0.0, 0.0, 0.10], atol=1e-12)
    assert np.allclose(kin.link_transforms["link2"][:3, 3], [0.0, 0.0, 0.40], atol=1e-12)
    assert np.allclose(kin.link_transforms["link3"][:3, 3], [0.40, 0.0, 0.40], atol=1e-12)

    # Farthest corner of link3 box: (0.70, +-0.02, 0.42)
    expected_reach_m = math.sqrt(0.70**2 + 0.02**2 + 0.42**2)
    assert math.isclose(kin.reach_m, expected_reach_m, rel_tol=1e-12)
    assert math.isclose(kin.reach_mm, expected_reach_m * 1000.0, rel_tol=1e-12)
    assert np.allclose(kin.bbox_min_m, [-0.10, -0.10, 0.0], atol=1e-12)
    assert np.allclose(kin.bbox_max_m, [0.70, 0.10, 0.43], atol=1e-12)


def test_parallel_axis_theorem_exact_two_body_verification() -> None:
    # Construct two identical 2kg boxes rotated differently and displaced symmetrically from origin.
    # Box 1 at (+1, +2, 0) with local inertia diag(0.1, 0.2, 0.3), rotated 90 deg around Z
    # -> rotated inertia in world = diag(0.2, 0.1, 0.3)
    # Box 2 at (-1, -2, 0) with local inertia diag(0.4, 0.5, 0.6), no rotation.
    # Total mass = 4.0 kg, total CoM = (0, 0, 0).
    # Parallel axis term for each 2kg mass at +-(1, 2, 0):
    #   r^2 = 5 -> m * r^2 = 10.0
    #   diag = [10 - 2*1^2, 10 - 2*2^2, 10 - 0] = [8.0, 2.0, 10.0]
    #   off-diag xy = -2 * (1 * 2) = -4.0 per body -> -8.0 total!
    # Summed inertia:
    #   Ixx = (0.2 + 0.4) + 2*8.0 = 16.6
    #   Iyy = (0.1 + 0.5) + 2*2.0 = 4.6
    #   Izz = (0.3 + 0.6) + 2*10.0 = 20.9
    #   Ixy = -8.0, Ixz = 0.0, Iyz = 0.0
    model = RobotModel(
        name="pat_test",
        source_format=SourceFormat.URDF,
        root_link="b1",
        links={
            "b1": Link(
                name="b1",
                mass=2.0,
                com_local=np.array([1.0, 2.0, 0.0]),
                inertia_local_3x3=np.diag([0.1, 0.2, 0.3]),
                has_inertial=True,
            ),
            "b2": Link(
                name="b2",
                mass=2.0,
                com_local=np.array([0.0, 0.0, 0.0]),
                inertia_local_3x3=np.diag([0.4, 0.5, 0.6]),
                has_inertial=True,
            ),
        },
        joints={
            "j_fixed": Joint(
                name="j_fixed",
                joint_type=JointType.FIXED,
                parent="b1",
                child="b2",
                origin_xyz=np.array([-1.0, -2.0, 0.0]),
                origin_rpy=np.array([0.0, 0.0, -math.pi / 2.0]),
            ),
        },
    )

    # Wait: rotate b1 instead via a parent joint, or test direct rotated child b2:
    # Let's make b1 unrotated at origin with CoM (1,2,0) and b2 rotated +90 deg Z at (-1,-2,0)
    model_rot = RobotModel(
        name="pat_test_rot",
        source_format=SourceFormat.URDF,
        root_link="b1",
        links={
            "b1": Link(
                name="b1",
                mass=2.0,
                com_local=np.array([1.0, 2.0, 0.0]),
                inertia_local_3x3=np.diag([0.4, 0.5, 0.6]),
                has_inertial=True,
            ),
            "b2": Link(
                name="b2",
                mass=2.0,
                com_local=np.array([0.0, 0.0, 0.0]),
                inertia_local_3x3=np.diag([0.1, 0.2, 0.3]),
                has_inertial=True,
            ),
        },
        joints={
            "j_fixed": Joint(
                name="j_fixed",
                joint_type=JointType.FIXED,
                parent="b1",
                child="b2",
                origin_xyz=np.array([-1.0, -2.0, 0.0]),
                origin_rpy=np.array([0.0, 0.0, math.pi / 2.0]),
            ),
        },
    )

    kin = compute_kinematics(model_rot)
    assert math.isclose(kin.total_mass_kg, 4.0)
    assert np.allclose(kin.com_world_m, [0.0, 0.0, 0.0], atol=1e-12)

    expected = np.array(
        [
            [16.6, -8.0, 0.0],
            [-8.0, 4.6, 0.0],
            [0.0, 0.0, 20.9],
        ],
        dtype=np.float64,
    )
    assert np.allclose(kin.inertia_total_3x3, expected, atol=1e-12)
    assert np.allclose(kin.principal_inertia, np.linalg.eigvalsh(expected), atol=1e-12)
    assert model.links["b1"].mass == 2.0  # ensure first model valid too


def test_fk_with_nonzero_joint_positions() -> None:
    model = load_robot(FIXTURES / "arm_v1.urdf")
    kin_rot = compute_kinematics(
        model,
        joint_positions={"shoulder_joint": math.pi / 2.0},
    )
    # After +90 deg yaw around Z, +X links point along +Y!
    assert np.allclose(kin_rot.link_transforms["link3"][:3, 3], [0.0, 0.40, 0.40], atol=1e-12)
    assert np.allclose(kin_rot.com_world_m, [0.0, 0.11875, 0.24375], atol=1e-12)


def test_trimesh_mesh_reach_and_bounds(tmp_path: Path) -> None:
    mesh_file = tmp_path / "box.stl"
    # Box spanning [-0.5, 0.5] in X, Y, Z; scaled by (2, 1, 1) -> [-1, 1] in X
    trimesh.creation.box(extents=(1.0, 1.0, 1.0)).export(mesh_file)
    model = RobotModel(
        name="mesh_bot",
        source_format=SourceFormat.URDF,
        root_link="base",
        links={
            "base": Link(
                name="base",
                mass=1.0,
                visuals=[
                    Geometry(
                        kind=GeometryKind.MESH,
                        mesh_path=str(mesh_file),
                        mesh_exists=True,
                        scale=(2.0, 1.0, 1.0),
                        origin_xyz=np.array([1.0, 0.0, 0.0]),
                    )
                ],
            )
        },
    )
    kin = compute_kinematics(model)
    # Farthest corner is (2.0, +-0.5, +-0.5)
    expected_reach = math.sqrt(2.0**2 + 0.5**2 + 0.5**2)
    assert math.isclose(kin.reach_m, expected_reach, rel_tol=1e-7)
    assert np.allclose(kin.bbox_min_m, [0.0, -0.5, -0.5], atol=1e-7)
    assert np.allclose(kin.bbox_max_m, [2.0, 0.5, 0.5], atol=1e-7)


def test_geometry_to_trimesh_cache_copy_and_invalidation(tmp_path: Path) -> None:
    from robotdiff.kinematics import _load_cached_mesh, geometry_to_trimesh

    _load_cached_mesh.cache_clear()
    mesh_file = tmp_path / "cached_box.stl"
    trimesh.creation.box(extents=(1.0, 1.0, 1.0)).export(mesh_file)
    geom = Geometry(
        kind=GeometryKind.MESH,
        mesh_path=str(mesh_file),
        mesh_exists=True,
        scale=(1.0, 1.0, 1.0),
    )

    first = geometry_to_trimesh(geom)
    assert first is not None
    assert _load_cached_mesh.cache_info().misses == 1
    first_bounds = first.bounds.copy()
    first.vertices += 100.0  # Mutating returned mesh must not corrupt cached vertices.

    second = geometry_to_trimesh(geom)
    assert second is not None
    assert _load_cached_mesh.cache_info().hits == 1
    assert np.allclose(second.bounds, first_bounds, atol=1e-9)

    trimesh.creation.cylinder(radius=1.0, height=2.0).export(mesh_file)
    updated = geometry_to_trimesh(geom)
    assert updated is not None
    assert _load_cached_mesh.cache_info().misses == 2
    assert np.allclose(updated.extents, [2.0, 2.0, 2.0], atol=1e-2)

