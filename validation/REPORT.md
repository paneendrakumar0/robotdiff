# RobotDiff v1.5.0 validation evidence

Date: 2026-12-23. This is a measured engineering report, not a release certificate.
The original 100-entry pinned [`manifest.json`](manifest.json) is preserved. The
[`results.json`](results.json) file contains all 100 worker outcomes;
[`normalized.json`](normalized.json) classifies each entry and retains its raw
measurement. Upstream files were not edited.

## Reproduce

```bash
uv sync --locked
uv run python scripts/benchmark_models.py validation/manifest.json validation/results.json
python3 scripts/normalize_benchmark.py validation/manifest.json validation/results.json validation/normalized.json
uv run --with mujoco python validation/compare_mujoco.py
uv run ruff check .
uv run pytest -q
uv build
```

The benchmark checks out the pinned Git commit with sparse Git paths and caches
it under `validation/.model-cache/`. Each worker runs in a subprocess with a
120-second timeout. The manifest records the repository, commit, path, category,
and upstream reported license identifier. `NOASSERTION` requires per-model
license review before redistribution. The benchmark redistributes no models.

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
  argument. RobotDiff's CLI does not currently expose Xacro arguments. Status:
  `MISSING_DEPENDENCY`.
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
`normalized.json`. Median worker time was 0.191 s; maximum measured Linux peak
RSS was 1,255,148 KiB. These numbers include varying file complexity and do not
constitute a representative performance guarantee.

## Independent numerical comparison

[`numerical_results.json`](numerical_results.json) records an independent
MuJoCo 3.x comparison on the equivalent six-DOF MJCF example at three poses.
With matching gravity `[0, 0, -9.80665]`, RobotDiff gravitational load equals
the negative of MuJoCo's bias compensation torque. Mass, CoM, all body FK
positions/rotations, end-effector geometric Jacobian, total inertia about CoM,
and all gravity torques passed a `1e-9` absolute tolerance. Maximum observed
errors were below `8e-15` in the corresponding units.

This establishes agreement for the compared model and poses. Pinocchio
comparison, other joint types, collision geometry against an independent
library, and independent workspace-volume verification remain outstanding.
`--sweep` reports sampled workspace and torque estimates; its values are not
guaranteed global maxima or complete reachability proofs.

## Fuzzing and robustness

Hypothesis runs 40 bounded malformed-input examples per format across URDF,
Xacro, SDF, MJCF, and USDA, plus 30 invalid-numeric cases per XML-based format.
A cyclic Xacro include has a deterministic regression test. The current cases
terminate without uncaught parser exceptions. Extreme nesting, very large files,
resource exhaustion, and broader unsupported-construct fuzzing remain open.
The benchmark has a 120-second worker timeout and 240-second Git timeout; it
does not enforce a per-worker memory ceiling. The maximum observed RSS above
makes that an important remaining robustness task.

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
demo PR confirms an Action run and sticky comment. SARIF upload and inline
annotations have not been verified on a PR for these commits.

## Release decision

**NOT READY for v1.5.0.** Verify Action and
SARIF behavior on a PR, test MCP and pre-commit from installed artifacts, add an
articulated OpenUSD robot to the corpus, review `NOASSERTION` licenses, and
broaden independent numerical and resource-limit validation. No release tag or
package publication is authorized or performed.
