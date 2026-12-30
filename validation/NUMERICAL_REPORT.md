# Numerical Validation Summary Report

RobotDiff maintains two complementary tiers of independent numerical verification across **MuJoCo (`4.2.0`)**, **Pinocchio (`4.1.0`)**, and **Coal (`3.0.3`)**. Full per-robot matrices, reference conventions, and tolerance justifications appear in the linked JSON artifacts and [`NUMERICAL_REPORT_100.md`](NUMERICAL_REPORT_100.md).

---

## 1. Historical Pre-Zoo Core Baselines (`v1.4.0` / `v1.5.0rc1`)

1. **Analytical 6-DoF Pair ([`numerical_results.json`](numerical_results.json)):**
   - **Scope:** Equivalent `examples/six_dof_arm` MJCF vs MuJoCo across `100` seeded valid configurations.
   - **Tolerance:** `1e-9` across all metrics.
   - **Result:** **Passed.** Observed maximum errors were `0.0 kg` (mass), `1.520e-16 m` (CoM), `3.682e-16 m` (FK translation), `1.082e-15` (FK rotation element), `1.221e-15` (Jacobian), `1.776e-15 kg*m^2` (inertia), and `2.842e-14 N*m` (gravity compensation, $\mathbf{g} = [0, 0, -9.80665]$).
2. **External 5-Model Menagerie Check ([`numerical_external_results.json`](numerical_external_results.json)):**
   - **Scope:** `dynamixel_2r`, `fanuc_crx5ia`, `franka_emika_panda`, `agilex_piper`, `anybotics_anymal_b` across `100` seeded poses each.
   - **Tolerance:** `1e-8`.
   - **Result:** **5 / 5 passed** on fixed-base/default-root checks.

---

## 2. Phase 3 Expanded 124-Robot Multi-Engine Validation

Machine-readable evidence: [`zoo_numerical_100_results.json`](zoo_numerical_100_results.json)
Detailed report: [`NUMERICAL_REPORT_100.md`](NUMERICAL_REPORT_100.md)
Configuration: `100` deterministic valid joint poses per robot (`seed = 20261228`); moving 6-DoF floating-base `SE(3)` transforms (`translation + RPY`) enabled for mobile/legged/humanoid robots.

| Aggregate Metric | Count |
|---|---:|
| Unique physical robots targeted | **130** (all 11 categories) |
| Unique physical robots evaluated | **124** (across `165 / 172` runnable representations; `5` blocked by security/budget preflight, `2` timed out at `120 s`) |
| Robots passing **every applicable check** | **111** |
| Robots passing at least one reference engine | **124** |
| Robots passing moving **floating-base SE(3)** | **57** |
| Robots passing **Coal (`3.0.3`)** clearance + collision | **109** |

### Per-Engine Accuracy Highlights

- **MuJoCo `4.2.0` (`60` checks):**
  - `fk_translation`: **60 / 60** (max error `1.474e-15 m`)
  - `fk_orientation`: **60 / 60** (max error `2.537e-15 rad`)
  - `jacobian_6xn`: **58 / 58** (max error `4.108e-15`)
  - `joint_axes`: **58 / 58** (max error `3.203e-15`)
  - `joint_limits`: **56 / 56** (`0.0`), `workspace_sampled`: **58 / 58** (`8.882e-16 m`), `floating_base_se3`: **15 / 15**
  - `total_mass` / `com` / `inertia_3x3` / `gravity_loads`: **59 / 60** (`google_robot@mjcf` alone showed `9.412e-5 kg` from an upstream single nonplanar OBJ quad).
- **Pinocchio `4.1.0` (`105` checks):**
  - `total_mass`: **105 / 105** (`1.705e-13 kg`), `com`: **105 / 105** (`1.000e-15 m`), `fk_translation`: **102 / 102** (`1.260e-15 m`), `fk_orientation`: **102 / 102** (`1.320e-15 rad`), `gravity_loads`: **100 / 100** (`7.649e-14`), `jacobian_6xn`: **87 / 87** (`2.776e-15`), `joint_axes`: **100 / 100** (`6.637e-15`), `joint_limits`: **95 / 95** (`0.0`), `workspace_sampled`: **102 / 102** (`1.110e-15 m`).
  - `inertia_3x3`: **102 / 105**, `floating_base_se3`: **49 / 52** (`robotis_turtlebot3_{burger,waffle,waffle_pi}@urdf` contain upstream unexpanded `${namespace}` strings giving `3.349e-8` rotated inertia difference).
- **Coal `3.0.3` (`152` checks, `13` `not_applicable`):**
  - `clearance`: **152 / 152 passed** within `2.0e-4 m` (`median max error = 4.009e-7 m`, `worst max error = 5.555e-5 m`).
  - `collision_detection`: **143 / 152 passed**; `9` models differed on `1–3 / 100` grazing convex-hull boundary poses within `<= 5.56e-5 m`.

---

## 3. Post-Phase-5 Cross-Format & Spot Checks (`zoo_cross_format_results.json`)

Evaluated `git_commit`: `594a154381b4ebe8f8f4d05d7f0cba98b60ae171` (`2026-12-30T09:36:33Z`):

- **Multi-Format Pairs Compared:** **116 / 116** (`0` errors)
- **MuJoCo (`4.2.0`) Spot Checks (`25` poses, `1e-8`):** **15 / 15 passed** (up from pre-Phase-4 `10 / 15` prior to MJCF mesh/capsule/joint-pivot fixes)
- **Pinocchio (`4.1.0`) Spot Checks (`25` poses, `1e-8`):** **15 / 15 passed**
