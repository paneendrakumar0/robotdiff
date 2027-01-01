# Phase 3 Independent Numerical Validation Report (100+ Robots)

> **Historical evidence:** These independent reference results were measured at
> commit `695634ed087c`, before the v1.5.1 candidate. The 124/111 counts are
> not candidate-specific validation results.

- **Generated UTC:** `2026-12-30T03:25:09.357846+00:00`
- **Git commit:** `695634ed087c56f1ca6b9fa46bd53843e529d761`
- **Permissively licensed corpus:** Yes (`auto_download_allowed=True` only)
- **Sampling:** `100` deterministic poses per robot (`seed=20261228`, interior 80% of finite joint limits; continuous ±pi/2; prismatic unbounded ±0.1 m; static 0-DOF robots evaluated at default pose)
- **Unique physical robots targeted:** `130`
- **Unique physical robots evaluated:** `124`
- **Unique physical robots passing ALL applicable reference quantities:** `111`
- **Unique physical robots with moving floating-base SE(3) pass:** `57`
- **Unique physical robots passing Coal collision/clearance:** `109`
- **Total representations evaluated:** `165/172`

## Independent Reference Engine Totals

| Reference Engine | Total Checks | Passed (All Applicable) | Failed | Not Applicable |
|---|---:|---:|---:|---:|
| Coal | 152 | 143 | 9 | 13 |
| MuJoCo | 60 | 59 | 1 | 0 |
| Pinocchio | 105 | 102 | 3 | 0 |

## Category Coverage (Unique Physical Robots)

| Category | Targeted | Evaluated | All Applicable Checks Passed |
|---|---:|---:|---:|
| `drone` | 9 | 9 | 9 |
| `educational` | 6 | 4 | 4 |
| `humanoid` | 20 | 20 | 17 |
| `industrial_manipulator` | 21 | 18 | 18 |
| `legged_wheeled` | 3 | 3 | 3 |
| `manipulator` | 21 | 21 | 20 |
| `mobile_manipulator` | 9 | 9 | 7 |
| `mobile_robot` | 8 | 8 | 5 |
| `quadruped` | 16 | 15 | 14 |
| `robotic_hand` | 9 | 9 | 6 |
| `simulation_benchmark` | 8 | 8 | 8 |

## Per-Quantity Summary Across Engines

| Engine | Quantity | Passed | Failed | Not Applicable | Worst Max Error |
|---|---|---:|---:|---:|---:|
| Coal | `bvh_vs_convex_hull_delta` | 152 | 0 | 0 | 2.381e-02 |
| Coal | `clearance` | 152 | 0 | 0 | 5.555e-05 |
| Coal | `collision_detection` | 143 | 9 | 0 | - |
| MuJoCo | `com` | 59 | 1 | 0 | 8.303e-07 |
| MuJoCo | `fk_orientation` | 60 | 0 | 0 | 2.537e-15 |
| MuJoCo | `fk_translation` | 60 | 0 | 0 | 1.474e-15 |
| MuJoCo | `gravity_loads` | 57 | 1 | 2 | 2.199e-04 |
| MuJoCo | `inertia_3x3` | 59 | 1 | 0 | 5.422e-06 |
| MuJoCo | `jacobian_6xn` | 58 | 0 | 2 | 4.108e-15 |
| MuJoCo | `joint_axes` | 58 | 0 | 2 | 3.203e-15 |
| MuJoCo | `joint_limits` | 56 | 0 | 4 | 0.000e+00 |
| MuJoCo | `total_mass` | 59 | 1 | 0 | 9.412e-05 |
| MuJoCo | `workspace_sampled` | 58 | 0 | 2 | 8.882e-16 |
| MuJoCo | `floating_base_se3` | 15 | 0 | 45 | - |
| Pinocchio | `com` | 105 | 0 | 0 | 1.000e-15 |
| Pinocchio | `fk_orientation` | 102 | 0 | 3 | 1.320e-15 |
| Pinocchio | `fk_translation` | 102 | 0 | 3 | 1.260e-15 |
| Pinocchio | `gravity_loads` | 100 | 0 | 5 | 7.649e-14 |
| Pinocchio | `inertia_3x3` | 102 | 3 | 0 | 3.349e-08 |
| Pinocchio | `jacobian_6xn` | 87 | 0 | 18 | 2.776e-15 |
| Pinocchio | `joint_axes` | 100 | 0 | 5 | 6.637e-15 |
| Pinocchio | `joint_limits` | 95 | 0 | 10 | 0.000e+00 |
| Pinocchio | `total_mass` | 105 | 0 | 0 | 1.705e-13 |
| Pinocchio | `workspace_sampled` | 102 | 0 | 3 | 1.110e-15 |
| Pinocchio | `floating_base_se3` | 49 | 3 | 53 | - |

## Discrepancies and Worker Failures

- `unitree_g1@urdf` (Coal): collision or clearance tolerance
- `pal_talos@mjcf` (Coal): collision or clearance tolerance
- `pal_talos@urdf` (worker): PrefetchError: RobotDiffError: Git submodule entry 'cmake' is disallowed in Model Zoo downloads
- `aist_jvrc1@mjcf` (Coal): collision or clearance tolerance
- `odyri_solo_8@xacro` (worker): PrefetchError: RobotDiffError: Symbolic link entry 'src/robot_properties_solo/quadruped12wrapper.py' is disallowed in Model Zoo downloads
- `agility_cassie@urdf` (Coal): collision or clearance tolerance
- `shadow_dexterous_hand@mjcf` (Coal): collision or clearance tolerance
- `wonik_allegro_hand@mjcf` (Coal): collision or clearance tolerance
- `shadow_dexee@mjcf` (Coal): collision or clearance tolerance
- `pal_tiago@urdf` (Coal): collision or clearance tolerance
- `google_robot@mjcf` (MuJoCo): total_mass, com, inertia_3x3, gravity_loads
- `robotis_turtlebot3_burger@urdf` (Pinocchio): inertia_3x3, floating_base_se3
- `robotis_turtlebot3_waffle@urdf` (Pinocchio): inertia_3x3, floating_base_se3
- `robotis_turtlebot3_waffle_pi@urdf` (Pinocchio): inertia_3x3, floating_base_se3
- `elephant_ultraarm_p1@urdf` (worker): PrefetchError: RobotDiffError: Git operation timed out after 120s
- `elephant_myarm_m@urdf` (worker): PrefetchError: RobotDiffError: Git operation timed out after 120s
- `robotis_omy_3m@urdf` (Coal): collision or clearance tolerance
- `doosan_a0509@urdf` (worker): PrefetchError: RobotDiffError: Model checkout (373491089 bytes) exceeds max_model_bytes (262144000)
- `doosan_a0912@urdf` (worker): PrefetchError: RobotDiffError: Model checkout (373491089 bytes) exceeds max_model_bytes (262144000)
- `doosan_e0509@urdf` (worker): PrefetchError: RobotDiffError: Model checkout (373491089 bytes) exceeds max_model_bytes (262144000)

## Tolerance and Convention Notes

- **Kinematics, Inertia, Jacobians, Gravity, Limits, Workspace (`1e-8`):** URDF/Xacro is loaded into Pinocchio with `JointModelFreeFlyer` at identity so fixed-to-world base links remain in Pinocchio's total mass, CoM, and CCRBA 3x3 inertia (fixed-base `pin.buildModelFromUrdf` fuses root links into `inertias[0]`). Orientation error uses an `atan2` SO(3) geodesic formula to eliminate `arccos(1 - eps)` precision loss near zero.
- **Floating-Base SE(3):** Sampled 100 random 3D translations in `[-1.5, 1.5]` m and uniform SO(3) rotations per eligible floating-base model against Pinocchio `JointModelFreeFlyer` and MuJoCo `<freejoint>` (`mj_rne(flg_acc=0)` gravity bias).
- **Coal (`3.0.3`):** Compares unshrunk Coal Box/Sphere/Cylinder/Capsule/Convex shapes against RobotDiff `check_self_collisions` (`link.collisions or link.visuals`, `1e-5` m primitive shrink margin, clamped `>= 0` clearance). Derived tolerance `2.0e-4` m accounts for `2e-5` m shrink shift plus RobotDiff's `v^2 - dot(v, w) <= 1e-8 * max(v^2, 1.0)` GJK convergence band (~`1.4e-4` m near contact); 152/152 clearance checks passed (worst `5.55e-5` m), while 9/152 models had 1–3 grazing convex-hull collision boundary differences outside `2e-4` m.
