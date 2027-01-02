# RobotDiff v1.5.0 validation evidence

> **Historical evidence:** This report predates the v1.5.1 maintenance candidate.
> Its outcomes have not been rerun on the v1.5.1 candidate and must not be
> presented as candidate-specific compatibility or numerical results.

Updated: 2026-12-27. This is a measured engineering report, not a release certificate.
The original 100-entry pinned [`manifest.json`](manifest.json) is preserved. The
[`results.json`](results.json) file contains all 100 worker outcomes;
[`normalized.json`](normalized.json) classifies each entry and retains its raw
measurement. Upstream files were not edited.

## Reproduce

```bash
uv sync --locked
uv run python scripts/benchmark_models.py validation/manifest.json validation/results.json
python3 scripts/normalize_benchmark.py validation/manifest.json validation/results.json validation/normalized.json
uv run python scripts/benchmark_models.py validation/manifest.json validation/results_final.json
python3 scripts/normalize_benchmark.py validation/manifest.json validation/results_final.json validation/normalized_final.json
uv run python scripts/benchmark_models.py validation/manifest_extra.json validation/results_extra.json
python3 scripts/normalize_benchmark.py validation/manifest_extra.json validation/results_extra.json validation/normalized_extra.json
uv run python scripts/benchmark_models.py validation/manifest_extra.json validation/results_extra_recheck.json
python3 scripts/normalize_benchmark.py validation/manifest_extra.json validation/results_extra_recheck.json validation/normalized_extra_recheck.json
uv run --with mujoco python validation/compare_mujoco.py
uv run --with mujoco python validation/compare_mujoco_external.py
uv run --with pin python validation/compare_pinocchio.py
uv run --with pin python validation/compare_coal.py
uv run --with pin python validation/compare_workspace_pinocchio.py
uv run --with usd-core python validation/compare_usd_core.py
uv run --with mujoco --with pin python validation/compare_floating_base.py
uv run --with pin python validation/compare_mesh_collision.py
uv run ruff check .
uv run pytest -q
uv build
```

The benchmark checks out the pinned Git commit with sparse Git paths and caches
it under `validation/.model-cache/`. Each worker runs in a subprocess with a
120-second timeout. The manifest records the repository, commit, path, category,
and upstream reported license identifier. `NOASSERTION` entries remain unbundled
outside the package (see [third-party license audit](THIRD_PARTY_LICENSES.md)).
After the XML size/depth safeguards were added, the 100 entries were rerun in
[`results_recheck.json`](results_recheck.json). The corresponding
[`normalized_recheck.json`](normalized_recheck.json) has identical status
counts to the original run: 36 PASS, 43 expected non-standalone, one missing
dependency, 18 unsupported, and two failures.
After the OpenUSD fixes, a second 100-entry rerun in
[`results_final.json`](results_final.json) and
[`normalized_final.json`](normalized_final.json) retained those exact counts.

## Coverage

| Format | PASS | Expected non-standalone | Missing dependency | Unsupported | FAIL | Total |
|---|---:|---:|---:|---:|---:|---:|
| URDF | 3 | 0 | 0 | 0 | 0 | 3 |
| Xacro | 2 | 17 | 1 | 0 | 0 | 20 |
| MJCF | 28 | 12 | 0 | 0 | 0 | 40 |
| SDF | 3 | 8 | 0 | 17 | 2 | 30 |
| OpenUSD | 0 | 6 | 0 | 1 | 0 | 7 |
| **Total** | **36** | **43** | **1** | **18** | **2** | **100** |

All 100 entries have a recorded result. Excluding 43 non-standalone inputs and
one caller-argument-dependent Xacro leaves 56 tested eligible inputs, of which
36 parsed, audited, and rendered (64.3%). This is a corpus-specific rate, not
an estimate of overall format compatibility. The 33 identified standalone
URDF/Xacro/MJCF robots passed; the three additional passes are single-model SDF
simulation inputs. There was no eligible articulated OpenUSD robot in this
manifest, so OpenUSD robot compatibility remains unmeasured.

The 17 Xacro macro libraries, 12 MJCF actuator/asset fragments, eight SDF
plugin/world fragments, and six generic USDA stages are classified as expected
non-standalone inputs. They do not count as parser failures or robot successes.

## Exact failures and root causes

- `ur_description/urdf/ur.xacro` requires a caller-supplied `robot_model` Xacro
  argument. The original baseline remains `MISSING_DEPENDENCY`; the expanded
  benchmark supplies the arguments and parses the model.
- `agilex_piper/piper.xml` and `arx_l5/arx_l5.xml` exposed inherited MJCF
  capsule types overriding explicit mesh attributes. `anybotics_anymal_b.xml`
  exposed inherited quaternion overriding explicit Euler orientation. MuJoCo
  accepted all three; RobotDiff now parses and renders them. Regression tests
  cover both default precedence rules.
- `ur10.xacro` and `ur10e.xacro` exposed a macro parameter tokenizer defect,
  missing `xacro.load_yaml`, `!degrees`, dictionary lookup, and parent-scope
  properties. The built-in fallback now expands and renders both. The upstream
  Xacro CLI still requires ROS package lookup; RobotDiff reports its fallback.
- The pinned Kinova Gen3 Lite standalone URDF refers to uppercase meshes such
  as `package://kortex_description/gen3_lite/meshes/ARM.STL`. The same pinned
  repository contains lowercase assets such as
  `kortex_description/arms/gen3_lite/6dof/meshes/arm_link.STL` instead. Adding
  a ROS package root cannot resolve these 12 mismatched URI paths. The original
  URDF remains unchanged and its geometry is classified as partial; the
  repository's `gen3_lite_macro.xacro` uses the existing asset paths but is a
  macro library, not a standalone replacement model.
- A separately pinned official `ros2_kortex` Gen3 Lite URDF was checked without
  editing either source. Its package map and mesh directories resolved every
  mesh URI: 15 links, 14 joints, parse and render success, zero missing-mesh
  warnings, 1.064 s worker time, and 187,940 KiB peak RSS. The audit still
  reports a zero-mass end-effector link and one self-collision. Repository-level
  BSD terms do not establish each mesh license; assets remain unbundled. See
  [`results_extra_with_official_kinova.json`](results_extra_with_official_kinova.json).
- 17 SDF worlds contain multiple model/include entries. RobotDiff analyzes only
  the first resolvable model and now emits `unsupported_multi_model_world`.
  These entries are `UNSUPPORTED` for full-world analysis despite parsing and
  rendering one model.
- `examples/plugin/custom_sensor_system/odometer.sdf` and
  `examples/plugin/priority_printer_plugin/priority_printer_plugin.sdf` contain
  undeclared `gz:` XML namespace prefixes. The strict XML parser rejects them.
  Status: `FAIL` for these exact upstream files; no model was silently accepted.
- `extras/exec/examples/irExample/assets/shot.usda` uses general USD composition
  syntax beyond RobotDiff's ASCII USD subset. Status: `UNSUPPORTED`.

Per-entry error strings, warnings, timings, memory, and numerical outputs are in
`normalized_final.json`. The initial run's median worker time was 0.191 s;
the unbounded rendering baseline peaked at 1,256,940 KiB on Apptronik Apollo,
which scene/mesh triangle budgets (`48,000` / `6,000`) reduced to 258,172 KiB.

## Independent numerical comparison

- [`numerical_results.json`](numerical_results.json) & [`numerical_external_results.json`](numerical_external_results.json):
  One local and five pinned MuJoCo Menagerie MJCF models at 100 seeded fixed-base
  poses matched MuJoCo within `1e-9` / `1e-8` (max gravity error `6.40e-14`).
- [`numerical_pinocchio_results.json`](numerical_pinocchio_results.json) & [`numerical_workspace_results.json`](numerical_workspace_results.json):
  Local arm, Unitree Go2, and Unitree G1 matched Pinocchio 4.1.0 across 100 poses
  for FK, Jacobian, gravity (`<= 3.56e-14` N·m), joint limits (`41` joints), and
  100-pose sampled workspace (`<= 4.45e-16` m³ hull volume).
- [`numerical_floating_base_results.json`](numerical_floating_base_results.json):
  Five models across 100 randomized $SE(3)$ floating-base plus joint poses
  (`v1.urdf`, Go2, G1 vs Pinocchio `body` twist; ANYmal B, Spot vs MuJoCo `mixed`
  twist) all passed within `3.20e-14` across FK, 6+N Jacobians, 3D composite
  inertia, and gravity loads.
- [`numerical_collision_results.json`](numerical_collision_results.json) & [`numerical_mesh_collision_results.json`](numerical_mesh_collision_results.json):
  Matched Coal 3.0.3 primitive arm (`<= 0.032` mm), convex STLs (`1.11e-16` m),
  mixed primitives+STLs (`2.72e-5` m), concave L-bracket vs `coal.Convex`
  (`2.78e-17` m), and Unitree G1 (`50` poses × `325` explicit-collision pairs,
  `<= 5.15e-5` m) with zero false negatives vs exact BVH.
- [`numerical_usd_results.json`](numerical_usd_results.json): Static `cartpole.usda`
  / `boxes_fourbar.usda` plus 100 articulated poses each on `cartpole.usda` and
  `six_dof_arm/v1.usda` passed against `pxr.UsdPhysics` (`<= 2.18e-6` N·m float32)
  and Pinocchio (`<= 1.85e-11` on `v1.urdf` vs `v1.usda`). See [full numerical report](NUMERICAL_REPORT.md).

## Security, resource limits, and licensing

- [Security report](SECURITY_REPORT.md): XML depth/element/URI/path/STL-header
  bounds, Xacro expression/recursion/include confinement, OpenUSD finite/size/token
  limits, hardened MCP framing/validation, `git_refs.py` path containment,
  rendering triangle budgets, and `tests/test_security_and_action.py`.
- [Third-party licenses](THIRD_PARTY_LICENSES.md): MIT package + 26 permissive
  transitive runtime dependencies (`0` copyleft deps); external benchmark assets
  stay unbundled.
- `tests/` runs 135 deterministic unit/security/Hypothesis tests and `ruff check .` clean locally, including pinned ROS package mapping in benchmark workers.

## Installation and integrations

Hosted CI run [51358471484](https://github.com/paneendrakumar0/robotdiff/actions/runs/51358471484)
and draft PR #3 ([run 51755921993](https://github.com/paneendrakumar0/robotdiff/actions/runs/51755921993),
[run 51758233209](https://github.com/paneendrakumar0/robotdiff/actions/runs/51758233209))
validated Ubuntu 3.10–3.13, Windows 3.12, and `macos-15-intel` 3.12. Draft PR #2
([GITHUB_INTEGRATION.md](GITHUB_INTEGRATION.md)) verified failure gates, SARIF,
sticky PR comments, inline PNG, and report artifact on same-repo PRs; cross-account
external fork PR hardening (`Contents: read`, skipped asset pushes/PR comments,
artifact generation, and fail-closed `use_xacro_cli=False` `xacro.load_yaml`
rejection) was verified live in closed unmerged PR #8 (`52784924246`, `52785969972`)
alongside `tests/test_security_and_action.py`.

## Related validation reports

See [`COMPATIBILITY.md`](COMPATIBILITY.md), [`SECURITY_REPORT.md`](SECURITY_REPORT.md),
[`NUMERICAL_REPORT.md`](NUMERICAL_REPORT.md), and [`ZOO_REPORT.md`](ZOO_REPORT.md)
for the integrated corpus matrix, threat-model verification, and license review.
