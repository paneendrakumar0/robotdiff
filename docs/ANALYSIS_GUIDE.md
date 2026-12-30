# Physical, Kinematic, Collision, and Workspace Analysis Guide

RobotDiff normalizes URDF, Xacro, MJCF, SDF, and OpenUSD descriptions into a single [`RobotModel`](../src/robotdiff/models.py) IR and computes deterministic physical, kinematic, dynamic, and geometric regression metrics without requiring ROS.

---

## 1. Structural & Physical Diffs (`diff_models`, `audit_model`)

- **Topology & Schema Matching:** Compares link sets, joint trees, joint types (`FIXED`, `REVOLUTE`, `CONTINUOUS`, `PRISMATIC`, `FLOATING`, `BALL`, `PLANAR`, `UNIVERSAL`), joint limits, axis directions, actuator effort/velocity caps, `<ros2_control>` interfaces, ROS 1 `<transmission>` blocks, and mounted sensors.
- **Mass, CoM & Composite Inertia:** Aggregates link masses and transforms each link's local $3\times 3$ inertia tensor about its CoM into the world frame via the **Parallel Axis Theorem**:
  - Total mass (`mass_old_kg`, `mass_new_kg`, `mass_delta_kg`, `mass_delta_pct`).
  - World-frame composite Center of Mass (`com_old_m`, `com_new_m`, `com_shift_mm`).
  - Composite $3\times 3$ inertia tensor around total CoM (`inertia_total`) and principal moments (`principal_inertia`).
- **Diagnostics & Severity:** Flags negative/zero inertia, degenerate mass matrices, missing/stale MoveIt SRDF references (`validate_srdf` / `diff_srdf`), and unmodeled constructs (e.g. `unsupported_mjcf_equality_constraints`).
- **Engineering Impact Layer (`format_engineering_impact`):** Optional JSON summary (`--impact-output`) quantifying CoM shifts, reach changes, torque deltas, and policy threshold breaches.

---

## 2. Kinematics & Static Gravity Dynamics (`kinematics.py`)

- **Recursive $SE(3)$ Forward Kinematics:** Traverses the kinematic tree (supporting fixed roots and 6-DoF floating bases via `--base-transform` / `<freejoint>`) using axis-angle rotvecs for revolute/continuous joints and translation vectors for prismatic joints, plus post-motion child pivot frames (`child_origin_xyz`/`rpy` for OpenUSD and MJCF joint pivots).
- **World $6\times n$ Geometric Jacobian (`compute_jacobian`):** Computes linear and angular velocity Jacobian columns at an end-effector link (`--ee-link` or `find_default_ee_link`), returning **Yoshikawa manipulability**, minimum/maximum singular values, and **condition number**.
- **Static Gravity Compensation Loads:** Evaluates generalized static gravity torques/forces $\boldsymbol{\tau}_g(\mathbf{q}) = \sum_i \mathbf{J}_{v,i}^{\top} (-m_i \mathbf{g})$ with world gravity $\mathbf{g} = [0, 0, -9.80665]\,\text{m/s}^2$. Compare against joint effort limits to detect overload risks before simulation or hardware tests.

---

## 3. Analytical GJK Self-Collision & Clearance (`collision.py`)

- **Non-Adjacent Link Pairs:** Excludes directly adjacent parent-child links, fixed-joint rigid clusters, and user-configured `checks.ignore_links` / `checks.ignore_collision_pairs` in `.robotdiff.yml`.
- **Geometry Support:** Evaluates exact primitives (`Box`, `Sphere`, `Cylinder`, `Capsule`) and convex hulls of `<collision>` meshes (falling back to `<visual>` meshes per link when `<collision>` is omitted, matching standard fallback behavior).
- **Outputs:** Reports Boolean colliding link pairs (`colliding_pairs`) and pairwise minimum Euclidean separation (`min_clearance_m`) computed via analytical GJK (`1e-5 m` shrink tolerance). Concave triangle meshes use conservative convex hulls (verified `0` false negatives vs Coal `BVHModelOBBRSS`; see [`validation/NUMERICAL_REPORT.md`](../validation/NUMERICAL_REPORT.md)).

---

## 4. Seeded Workspace & Torque Sweep (`sweep_workspace`, `--sweep N`)

- Uniformly samples $N$ deterministic configurations (`seed = 42` by default) within finite active joint bounds.
- Estimates sampled maximum reach (`max_reach_mm`), Cartesian bounding box (`bbox_min_m`, `bbox_max_m`, `bbox_volume_m3`), 3D `ConvexHull` reachable workspace volume (`hull_volume_m3`), and peak sampled static gravity torques per joint.
- **Note:** Sweep metrics are deterministic numerical samples, not mathematical proofs of global extrema.

---

## 5. Automated Policy Enforcement (`.robotdiff.yml`)

Use [`--config`](../.robotdiff.example.yml) in CLI, MCP, pre-commit, or CI to gate PRs on `budgets` (`max_mass_delta_kg`, `max_mass_delta_pct`, `max_com_shift_mm`, `max_reach_delta_mm`, `max_gravity_torque_utilization_pct`), `checks.fail_on_new_self_collision`, and named `poses`.
