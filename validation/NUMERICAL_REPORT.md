# Numerical Validation Summary Report

> **Historical evidence:** The 124-robot reference run cites commit
> `695634ed087c`; the cross-format run cites `594a154381b4`. Both predate the
> v1.5.1 candidate. Their counts remain reproducible historical observations.

Updated: 2026-12-30. Combines all Core PR #3 numerical reference suites with the Model Zoo **124-robot multi-engine validation** ([`zoo_numerical_100_results.json`](zoo_numerical_100_results.json), [`NUMERICAL_REPORT_100.md`](NUMERICAL_REPORT_100.md)) and post-Phase-5 cross-format benchmarks ([`zoo_cross_format_results.json`](zoo_cross_format_results.json)).

Core machine-readable evidence files:
[`numerical_results.json`](numerical_results.json),
[`numerical_external_results.json`](numerical_external_results.json),
[`numerical_pinocchio_results.json`](numerical_pinocchio_results.json),
[`numerical_collision_results.json`](numerical_collision_results.json),
[`numerical_workspace_results.json`](numerical_workspace_results.json),
[`numerical_usd_results.json`](numerical_usd_results.json),
[`numerical_floating_base_results.json`](numerical_floating_base_results.json), and
[`numerical_mesh_collision_results.json`](numerical_mesh_collision_results.json).

---

## 1. Core Independent Reference Baselines

### MuJoCo Analytical & Menagerie Fixed-Base
- **`numerical_results.json` (`six_dof_arm` MJCF vs MuJoCo, `100` poses, tol `1e-9`):** Passed (`0.0 kg` mass, `1.520e-16 m` CoM, `3.682e-16 m` FK pos, `1.082e-15` FK rot, `1.221e-15` Jacobian, `1.776e-15 kg*m^2` inertia, `2.842e-14 N*m` gravity torque, $\mathbf{g} = [0, 0, -9.80665]$).
- **`numerical_external_results.json` (5 Menagerie models, `100` poses each, tol `1e-8`):** `dynamixel_2r`, `fanuc_crx5ia`, `franka_emika_panda`, `agilex_piper`, and `anybotics_anymal_b` all passed.

### Pinocchio (`4.1.0`) URDF & Workspace (`six_dof_arm`, `go2`, `g1_23dof`, `100` poses)
- `numerical_pinocchio_results.json`: Passed `1e-8` across 41 actuated joints, link transforms, composite inertia/CoM, world Jacobian, and gravity loads (`<= 3.56e-14` N·m; neutral free-flyer root preserves root inertia).
- `numerical_workspace_results.json`: Hull volume (`<= 4.45e-16` m^3) and sampled gravity peaks (`<= 7.11e-15`) match Pinocchio over identical deterministic samples (sampled estimates, not global extrema proofs).

### OpenUSD `26.11` (`numerical_usd_results.json`)
- Newton `cartpole.usda` (`100` poses, tol `1e-5` IEEE-754 float32): `<= 4.02e-9 m` FK, `<= 1.11e-15` Jacobian, `<= 1.34e-9` m CoM/inertia, `<= 3.11e-15` gravity vs `pxr.UsdPhysics`; closed-loop `fourbar` emits `unsupported_closed_loop_articulation`.
- `examples/six_dof_arm/v1.usda` (`100` poses): matches `pxr.UsdPhysics` within `<= 3.23e-8 m` FK, `<= 2.18e-6 N*m` gravity and companion `v1.urdf` in Pinocchio within `<= 1.85e-11 N*m`.

### Moving Floating-Base $SE(3)$ & Mesh Collision (`numerical_floating_base_results.json`, `numerical_mesh_collision_results.json`)
- `5` robots (`v1.urdf`, `go2`, `g1_23dof` vs Pinocchio `4.1.0`; `anymal_b`, `spot` vs MuJoCo `4.2.0`, `100` random $SE(3)$ poses, seed `20261225`, tol `1e-8`): all `<= 3.20e-14`.
- Mesh/primitive GJK vs **Coal `3.0.3`**: synthetic convex STLs (`1.11e-16 m`), mixed primitive+STL (`2.72e-5 m`), concave L-bracket vs `coal.Convex` (`2.78e-17 m`), and `unitree_ros/g1_23dof.urdf` (`50` poses, `16,250` explicit pairs, `<= 5.15e-5 m` vs `coal.Convex`, `0` false negatives vs `coal.BVHModelOBBRSS`; conservative hull delta up to `0.102 m` / `0.047 m`).

---

## 2. Phase 3 Expanded 124-Robot Multi-Engine Validation ([`zoo_numerical_100_results.json`](zoo_numerical_100_results.json))

Configuration: `100` deterministic valid poses per robot (`seed = 20261228`), moving 6-DoF floating-base $SE(3)$ enabled for mobile/legged/humanoid robots across MuJoCo `4.2.0`, Pinocchio `4.1.0`, and Coal `3.0.3` (documented details in [`NUMERICAL_REPORT_100.md`](NUMERICAL_REPORT_100.md)):

| Aggregate Metric | Count |
|---|---:|
| Unique physical robots targeted / evaluated | **130** / **124** (`165 / 172` reps; `5` blocked by security/budget preflight, `2` timed out at `120 s`) |
| Robots passing **every applicable check** / at least one engine | **111** / **124** |
| Robots passing moving **floating-base SE(3)** / **Coal (`3.0.3`)** | **57** / **109** |

- **MuJoCo `4.2.0` (`60` checks):** `fk_translation` `60/60` (`1.474e-15 m`), `fk_orientation` `60/60` (`2.537e-15 rad`), `jacobian_6xn` `58/58` (`4.108e-15`), `joint_axes` `58/58` (`3.203e-15`), `joint_limits` `56/56` (`0.0`), `workspace_sampled` `58/58` (`8.882e-16 m`), `floating_base_se3` `15/15`, and `total_mass` / `com` / `inertia_3x3` / `gravity_loads` `59/60` (`google_robot@mjcf` alone showed `9.412e-5 kg` from an upstream single nonplanar OBJ quad). Note Phase 4 (`zoo_mjcf_mesh_mass_recheck.json`, `ZOO_PHASE4_TRIAGE.md`) also resolved `flexiv_rizon4@mjcf`, `franka_fr3@mjcf`, and `flybody@mjcf` mesh/capsule inertia (`mass_delta <= 1.78e-15 kg` vs MuJoCo `4.2.0`).
- **Pinocchio `4.1.0` (`105` checks):** `total_mass` `105/105` (`1.705e-13 kg`), `com` `105/105` (`1.000e-15 m`), `fk_translation` `102/102` (`1.260e-15 m`), `fk_orientation` `102/102` (`1.320e-15 rad`), `gravity_loads` `100/100` (`7.649e-14`), `jacobian_6xn` `87/87` (`2.776e-15`), `joint_axes` `100/100` (`6.637e-15`), `joint_limits` `95/95` (`0.0`), `workspace_sampled` `102/102` (`1.110e-15 m`), `inertia_3x3` `102/105`, and `floating_base_se3` `49/52` (`3` `robotis_turtlebot3_*@urdf` upstream `${namespace}` strings giving `3.349e-8`).
- **Coal `3.0.3` (`152` checks, `13` `not_applicable`):** `clearance` **`152 / 152`** within `2.0e-4 m` (`median = 4.009e-7 m`, `worst = 5.555e-5 m`); `collision_detection` **`143 / 152`** (`9` grazing convex-hull boundary pairs within `<= 5.56e-5 m`).

---

## 3. Post-Phase-5 Cross-Format & Spot Benchmarks (`zoo_cross_format_results.json`)

Evaluated `git_commit`: `594a154381b4ebe8f8f4d05d7f0cba98b60ae171` (`2026-12-30T09:36:33Z`):

- **Multi-Format Pairs Compared:** **116 / 116** (`0` errors)
- **MuJoCo (`4.2.0`) Spot Checks (`25` poses, `1e-8`):** **15 / 15 passed** (improved from `10 / 15` before Phase 4 MJCF mesh/capsule/joint-pivot fixes)
- **Pinocchio (`4.1.0`) Spot Checks (`25` poses, `1e-8`):** **15 / 15 passed**
