# RobotDiff v1.5.0 validation evidence

Updated: 2026-12-25. This is a measured engineering report, not a release certificate.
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
uv run ruff check .
uv run pytest -q
uv build
```

The benchmark checks out the pinned Git commit with sparse Git paths and caches
it under `validation/.model-cache/`. Each worker runs in a subprocess with a
120-second timeout. The manifest records the repository, commit, path, category,
and upstream reported license identifier. `NOASSERTION` requires per-model
license review before redistribution. The benchmark redistributes no models.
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
maximum measured Linux peak
RSS was 1,255,148 KiB. These numbers include varying file complexity and do not
constitute a representative performance guarantee.

## Independent numerical comparison

[`numerical_results.json`](numerical_results.json) records an independent
MuJoCo 3.x comparison on the equivalent six-DOF MJCF example at 100 seeded
valid poses.
With matching gravity `[0, 0, -9.80665]`, RobotDiff gravitational load equals
the negative of MuJoCo's bias compensation torque. Mass, CoM, all body FK
positions/rotations, end-effector geometric Jacobian, total inertia about CoM,
and all gravity torques passed a `1e-9` absolute tolerance. Maximum observed
errors were below `3e-14` in the corresponding units; maximum, mean, and RMS
values are recorded for every measured quantity.

[`numerical_external_results.json`](numerical_external_results.json) adds five
pinned MuJoCo Menagerie robots at 100 deterministic configurations each,
including prismatic joints and a branched floating-base quadruped whose base
remained at its default pose. All measured mass, CoM, FK, rotation, one
end-effector Jacobian, composite inertia, and gravity-load quantities passed
the recorded `1e-8` absolute tolerance. Moving-base poses and mesh collision
geometry remain outstanding.
Pinocchio 4.1.0 independently matched the local URDF arm, Unitree Go2, and
Unitree G1 at 100 seeded valid poses each for mass, CoM, FK position/rotation,
one end-link Jacobian, and static gravity loads after gravity and root-frame
conventions were aligned. The [full numerical report](NUMERICAL_REPORT.md)
records the initial convention mismatch and remaining gaps.
Coal independently matched collision-pair sets for the local primitive-only
URDF arm at 100 seeded poses, with maximum minimum-clearance difference of
0.032 mm. This does not establish mesh collision correctness or broad robot
coverage.
Pinocchio also matched RobotDiff's sampled bounding box, convex-hull volume,
reach, and gravity peaks on identical 100-pose sweeps for the local arm,
Unitree Go2, and Unitree G1. The results remain sampled estimates.
`--sweep` reports sampled workspace and torque estimates; its values are not
guaranteed global maxima or complete reachability proofs.

## Fuzzing and robustness

Hypothesis runs 40 bounded malformed-input examples per format across URDF,
Xacro, SDF, MJCF, and USDA, plus 30 invalid-numeric cases per XML-based format.
A cyclic Xacro include has a deterministic regression test. The current cases
terminate without uncaught parser exceptions. Extreme nesting, very large files,
resource exhaustion, and broader unsupported-construct fuzzing remain open.
The benchmark has a 120-second worker timeout and 240-second Git timeout.
An optional POSIX virtual-address limit can be set with
`ROBOTDIFF_BENCHMARK_MEMORY_MIB`; it is not an RSS ceiling. The measured
rendering peak above remains a resource-planning concern.

## Installation and integrations

A built wheel installed and completed a CLI audit in a fresh Python 3.11
virtual environment. Local tests and Ruff pass. Hosted CI run [51349647714](https://github.com/paneendrakumar0/robotdiff/actions/runs/51349647714)
for commit `4a9e183` passed Ubuntu 3.10/3.11/3.12/3.13 and Windows 3.12.
The `macos-latest` job was cancelled before runner acquisition after 15 minutes;
GitHub reported macOS arm64 runner capacity constraints. CI now targets the
documented `macos-15-intel` label. The replacement [CI run 51358471484](https://github.com/paneendrakumar0/robotdiff/actions/runs/51358471484)
passed all six jobs: Ubuntu 3.10/3.11/3.12/3.13, Windows 3.12, and macOS 3.12. The real
`pre-commit try-repo` audit hook passed. The installed wheel produced SARIF
and completed a hook audit; local MCP and SARIF lifecycle tests passed. The
draft [demonstration PR #2](GITHUB_INTEGRATION.md) verified the Action failure
gate, SARIF upload, a code-scanning alert, sticky comment update, inline image,
and report artifact. Actual fork PR behavior remains untested.
[Draft validation PR #3](https://github.com/paneendrakumar0/robotdiff/pull/3)
ran the complete six-job hosted CI matrix successfully on commit `8105cb1`:
[workflow run 51755921993](https://github.com/paneendrakumar0/robotdiff/actions/runs/51755921993).
The latest validation commit `4bf2012` also passed all six jobs in
[workflow run 51758233209](https://github.com/paneendrakumar0/robotdiff/actions/runs/51758233209).

## Expanded pinned model set

The separate [`manifest_extra.json`](manifest_extra.json) contains seven more
pinned inputs, preserving the 100-entry baseline. All seven parsed and
rendered in the [`results_extra_recheck.json`](results_extra_recheck.json)
rerun. [Classification](normalized_extra_recheck.json) marks six as PASS and
the Newton four-bar as UNSUPPORTED for closed-loop kinematics. The set includes
Newton cartpole and four-bar OpenUSD assets, Unitree Go2 and G1, Kinova Gen3
Lite and Gen3, and the top-level Universal Robots UR10 Xacro. The two OpenUSD
assets have 5/4 and 4/4 links/joints, respectively. The original extra results
predate the closed-loop warning and remain preserved for traceability.
OpenUSD 26.11 independently confirmed cartpole's authored rigid-body positions,
joint graph, axes, limits, and explicit mass/inertia fields. The fixed rail has
no authored mass or inertia; RobotDiff now warns that its zero values are
placeholders, so cartpole's total mass/inertia are **not** fully verified.
The four-bar graph was independently confirmed as a closed loop; RobotDiff's
tree-based FK is unsupported for it.
The UR10 expanded through RobotDiff's fallback after the upstream Xacro CLI
could not resolve a ROS package. Gen3 Lite reports 12 unresolved mesh paths;
its geometry compatibility is partial despite successful parsing/rendering.
Unitree Go2 and G1 passed the Pinocchio comparison. The two Kinova models and
UR10 still lack independent numerical comparisons; four-bar dynamics are
unsupported.

## Local release candidate

A separate local worktree built `1.5.0rc1` wheel and source distribution.
Both passed metadata checks and fresh Python 3.11 installation and CLI audit.
The installed wheel completed MCP initialization and hook audit; the real
pre-commit engine passed `try-repo`. The candidate suite passed 118 tests and
Ruff after fixing a hard-coded version mismatch found by the first RC run.
See the [release checklist](RELEASE_CHECKLIST.md) for artifact hashes and
remaining gates. No upload, release tag, or floating-tag change occurred.

## Release decision

**NOT READY for v1.5.0.** Test an actual fork PR safely, review `NOASSERTION`
licenses, resolve or classify model geometry gaps, and broaden independent
numerical and resource-limit validation. No
release tag or package publication is authorized or performed.
