# Validation Demonstrations

This guide provides reproducible, end-to-end demonstrations of RobotDiff using both bundled repository examples and **permissively licensed** physical robots from the RobotDiff Model Zoo.

---

## 1. Offline Bundled Example (`examples/six_dof_arm`)

Compare two versions of the bundled 6-DoF manipulator under a non-trivial joint configuration and a `.robotdiff.yml` policy file:

```bash
# Standalone audit with workspace sampling
robotdiff audit examples/six_dof_arm/v1.urdf \
  --pose "j2_shoulder_lift=0.6,j3_elbow=-0.4" \
  --sweep 100

# Diff v1 -> v2 with policy check, SARIF output, and 2x2 quad PNG render
robotdiff diff examples/six_dof_arm/v1.urdf examples/six_dof_arm/v2.urdf \
  --config .robotdiff.example.yml \
  --pose "j2_shoulder_lift=0.6,j3_elbow=-0.4" \
  --sweep 100 \
  --format markdown \
  --sarif-output /tmp/six_dof_arm.sarif \
  --render /tmp/six_dof_arm_quad.png \
  --views quad
```

---

## 2. Permissively Licensed Model Zoo Cross-Format Demos

All demonstrations below use real robots whose upstream descriptions and meshes carry explicit permissive open-source licenses (`Apache-2.0` or `BSD-3-Clause`, `redistribution_allowed: true`), fetched into a bounded transient cache and analyzed offline.

### Fetch Permissive Multi-Format Targets into Cache

```bash
export ZOO_CACHE=/tmp/robotdiff-demo-cache

robotdiff models fetch franka_emika_panda --all-formats --cache-dir "$ZOO_CACHE"
robotdiff models fetch franka_fr3 --all-formats --cache-dir "$ZOO_CACHE"
robotdiff models fetch flexiv_rizon4 --all-formats --cache-dir "$ZOO_CACHE"
robotdiff models fetch anybotics_anymal_b --all-formats --cache-dir "$ZOO_CACHE"
```

### Demo A — Franka Emika Panda (`Apache-2.0`): URDF/Xacro vs MJCF + Equality Constraint Guard

```bash
robotdiff diff \
  zoo:franka_emika_panda@urdf \
  zoo:franka_emika_panda@mjcf \
  --cache-dir "$ZOO_CACHE" \
  --offline \
  --sweep 100 \
  --format json
```

Measured output summary (`franka_emika_panda`, commit `2971c42`):
- `mass_old_kg`: `17.451901` kg vs `mass_new_kg`: `17.451901` kg (`mass_delta_kg = 0.0` kg)
- `com_shift_mm`: `1.46e-8` mm
- `reach_old_mm`: `1036.74` mm vs `reach_new_mm`: `1116.64` mm (`reach_delta_mm = +79.90` mm)
- Diagnostics: flags `unsupported_mjcf_equality_constraints` at MJCF line `259` because MuJoCo Menagerie's Panda gripper finger constraint exceeds RobotDiff's tree-based kinematics scope (so `franka_emika_panda@mjcf` stays classified `unsupported`).

### Demo B — Franka FR3 (`Apache-2.0`): Official Xacro vs MuJoCo Menagerie MJCF

```bash
robotdiff diff \
  zoo:franka_fr3@xacro \
  zoo:franka_fr3@mjcf \
  --cache-dir "$ZOO_CACHE" \
  --offline \
  --sweep 100 \
  --format json
```

Measured output summary (`franka_fr3`, both `passed`):
- `mass_old_kg`: `18.604001` kg vs `mass_new_kg`: `18.315485` kg (`mass_delta_kg = -0.288516` kg, `-1.55%`)
- `com_shift_mm`: `27.40` mm
- `reach_old_mm`: `1037.91` mm vs `reach_new_mm`: `1116.90` mm (`reach_delta_mm = +78.99` mm)
- Surfacing upstream inertial and geometry differences between `franka_description` Xacro and Menagerie MJCF without ROS installed.

### Demo C — Flexiv Rizon4 (`Apache-2.0`): Xacro vs Mesh-Derived MJCF Density

```bash
robotdiff diff \
  zoo:flexiv_rizon4@xacro \
  zoo:flexiv_rizon4@mjcf \
  --cache-dir "$ZOO_CACHE" \
  --offline \
  --sweep 100 \
  --format json
```

Measured output summary (`flexiv_rizon4`, both `passed`):
- `mass_old_kg`: `20.740000` kg vs `mass_new_kg`: `18.169882` kg (`mass_delta_kg = -2.570118` kg, `-12.39%`)
- `com_shift_mm`: `60.09` mm
- `reach_old_mm`: `1311.99` mm vs `reach_new_mm`: `1311.99` mm (`0.0` mm)
- RobotDiff's MJCF mesh inertia pipeline matches MuJoCo `4.2.0` (`mass_delta = 1.78e-15` kg in Phase 4 recheck), confirming the `-2.57` kg delta reflects genuine upstream parameter divergence between Flexiv URDF and Menagerie's uniform-density MJCF.

### Demo D — ANYbotics ANYmal B (`BSD-3-Clause`): Quadruped Xacro vs MJCF

```bash
robotdiff diff \
  zoo:anybotics_anymal_b@urdf \
  zoo:anybotics_anymal_b@mjcf \
  --cache-dir "$ZOO_CACHE" \
  --offline \
  --sweep 100 \
  --format json
```

Measured output summary (`anybotics_anymal_b`, both `passed`):
- `mass_old_kg`: `30.421396` kg vs `mass_new_kg`: `33.330552` kg (`mass_delta_kg = +2.909156` kg, `+9.56%`)
- `com_shift_mm`: `578.42` mm (reflecting the standing default body height `+0.544` m in Menagerie MJCF vs origin CoM `-0.034` m in URDF/Xacro)
- `reach_old_mm`: `775.89` mm vs `reach_new_mm`: `899.51` mm (`reach_delta_mm = +123.62` mm)

---

## 3. Clean Up Demo Cache

```bash
robotdiff models cache clear --cache-dir "$ZOO_CACHE"
```
