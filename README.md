# robotdiff

`git diff` for robots — physical impact, kinematics, self-collision checks, and 3D ghost overlays on every PR.

[![CI](https://github.com/paneendrakumar0/robotdiff/actions/workflows/ci.yml/badge.svg)](https://github.com/paneendrakumar0/robotdiff/actions/workflows/ci.yml)
[![Python 3.11+](https://img.shields.io/badge/python-3.11%2B-blue.svg)](https://www.python.org/downloads/)
[![License: MIT](https://img.shields.io/badge/license-MIT-green.svg)](LICENSE)
[![Release](https://img.shields.io/github/v/release/paneendrakumar0/robotdiff)](https://github.com/paneendrakumar0/robotdiff/releases)

![robotdiff 3D ghost diff](docs/demo_diff.png)

> See the bot live in action on [Demo PR #1: Extend forearm link and payload mass](https://github.com/paneendrakumar0/robotdiff/pull/1).

## Quickstart

Run in 5 seconds without cloning or installing ROS (`zero-ROS`):

```bash
uvx --from git+https://github.com/paneendrakumar0/robotdiff.git robotdiff old.urdf new.urdf --render diff.png
```

Compare directly against git commits or branches, render a 4-view quad sheet, or export a standalone interactive 3D HTML viewer:

```bash
# Compare a local file against HEAD~1 (resolves relative meshes/xacro includes from git)
robotdiff HEAD~1:examples/six_dof_arm/v1.urdf examples/six_dof_arm/v2.urdf --render diff.png

# Evaluate a specific joint pose with quad-view PNG + interactive Three.js HTML viewer
robotdiff examples/six_dof_arm/v1.urdf examples/six_dof_arm/v2.urdf \
  --pose "j2_shoulder_lift=0.6,j3_elbow=-0.4" \
  --views quad --render docs/demo_quad.png \
  --render-html diff.html
```

Or install locally via PyPI / git:

```bash
pip install robotdiff
# or
uv tool install robotdiff
```

## GitHub Action (PR Bot)

Drop this workflow into `.github/workflows/robotdiff.yml` to automatically detect changed URDF, Xacro, MJCF, or SDF files, render 3D ghost overlays, enforce `.robotdiff.yml` budgets, and maintain one sticky summary comment per PR:

```yaml
on: [pull_request]
jobs:
  robotdiff:
    runs-on: ubuntu-latest
    permissions: { contents: read, pull-requests: write }
    steps:
      - uses: actions/checkout@v4
        with: { fetch-depth: 0 }
      - uses: paneendrakumar0/robotdiff@v1
        with: { fail-on-regression: "true" }
```

To embed rendered PNGs directly inside PR comments, grant `contents: write` and add `upload-images-branch: "robotdiff-assets"`.

## Feature Matrix

| Capability | Details |
| :--- | :--- |
| **URDF (`.urdf`)** | Links, joints (including `<mimic>`), rotated inertial frames (`rpy`), relative and local `package://` mesh resolution without ROS. |
| **Xacro (`.xacro`)** | Uses `xacro` CLI when installed; built-in AST-safe Python fallback supports nested `include`, `property`, `macro`, conditionals, and `${...}` math. |
| **MuJoCo MJCF (`.xml`, `.mjcf`)** | Recursive `<include>`, `<compiler>` angle/euler/`meshdir`, `<default>` classes, `diaginertia`/`fullinertia`, `fromto` capsules, `<joint>`/`<freejoint>`, `<actuator>` efforts. |
| **Gazebo SDF (`.sdf`)** | SDF 1.6–1.10 `<sdf><model>`, `<pose relative_to>`, `<inertial>`, primitives + `model://` meshes, `revolute`, `continuous`, `prismatic`, `fixed`, `ball`, `universal` joints. |
| **Cross-Format Diffing** | Normalizes URDF, Xacro, MJCF, and SDF into one IR so `v1.urdf` can be diffed directly against `v1.xml` or `v1.sdf` (`examples/six_dof_arm/`). |
| **Kinematics & Gravity Torque** | $SE(3)$ FK at zero or `--pose`, Parallel Axis Theorem $3 \times 3$ total inertia, CoM shift (mm), workspace reach, static gravity torques, and effort utilization (>85% warning, >100% error). |
| **Pure-Python Self-Collision** | Convex GJK pairwise collision and clearance check across boxes, spheres, cylinders, capsules, and mesh convex hulls with adjacent/fixed-cluster exclusion (`new_self_collision` error). |
| **3D Ghost Renders & HTML** | Headless `1600x900` isometric PNG/SVG, `1800x1100` 2x2 quad PNG (`--views quad`), and standalone dark-slate Three.js interactive HTML viewer (`--render-html`). |
| **Git-Native & Budgets** | Diff `ref:path` revisions directly (`main:arm.urdf`) and enforce `.robotdiff.yml` mass/CoM/reach/torque gates in CI (`policy_budget_exceeded`). |

<details>
<summary>4-View Quad Render & Example Markdown Output (examples/six_dof_arm/v1.urdf -> v2.urdf)</summary>

![robotdiff 4-view quad ghost diff](docs/demo_quad.png)

```markdown
## robotdiff Report: `six_dof_arm` -> `six_dof_arm`

**Formats:** `urdf` -> `urdf` | **Status:** PASS (no physical regressions)

### Summary

| Metric | Old | New | Delta |
| :--- | ---: | ---: | ---: |
| **Total Mass** | 20.6000 kg | 22.8000 kg | +2.2000 kg (+10.68%) |
| **World CoM (m)** | `[0.1414, 0.0461, 0.3002]` | `[0.2092, 0.0485, 0.3170]` | `[+0.0679, +0.0023, +0.0168]` (**69.95 mm**) |
| **Workspace Reach** | 824.33 mm | 924.19 mm | +99.86 mm |
| **Principal Inertia (kg·m²)** | `[0.32589, 1.66517, 1.81521]` | `[0.48007, 2.46773, 2.74167]` | `[+0.15418, +0.80257, +0.92647]` |
| **DOFs** | 6 | 6 | +0 |
| **Min Link Clearance** | 15.02 mm | 9.02 mm | -6.00 mm |

### Static Gravity Torque

| Joint | Old | New | Delta | Effort Limit | Utilization |
| :--- | ---: | ---: | ---: | ---: | ---: |
| `j2_shoulder_lift` | 28.563 Nm | 46.786 Nm | +18.223 Nm | 150.00 Nm | 19.0% -> 31.2% |
| `j3_elbow` | 14.791 Nm | 29.319 Nm | +14.528 Nm | 120.00 Nm | 12.3% -> 24.4% |
| `j4_wrist1` | 0.000 Nm | 0.324 Nm | +0.324 Nm | 55.00 Nm | 0.0% -> 0.6% |
```

</details>

<details>
<summary>Example .robotdiff.yml Policy Configuration</summary>

See [.robotdiff.example.yml](.robotdiff.example.yml):

```yaml
budgets:
  max_mass_delta_kg: 1.5
  max_mass_delta_pct: 15.0
  max_com_shift_mm: 50.0
  max_reach_delta_mm: 100.0
  max_gravity_torque_utilization_pct: 80.0

checks:
  fail_on_new_self_collision: true
  ignore_links:
    - "*_optical_frame"
    - "camera_*"
  ignore_collision_pairs:
    - ["base_link", "cable_carrier"]

poses:
  extended:
    elbow_joint: 0.0
    wrist_joint: 0.0
  folded:
    shoulder_joint: 0.25
    elbow_joint: 1.57
```

</details>

## CLI & Action Reference

### Direct Diff (`robotdiff OLD NEW`)

```text
robotdiff OLD NEW [OPTIONS]
```

`OLD` and `NEW` accept local file paths (`robots/arm.urdf`), `file://` URIs, or git rev-specs (`HEAD~1:robots/arm.urdf`, `main:arm.xml`).

| Flag | Description |
| :--- | :--- |
| `-f`, `--format terminal\|markdown\|json` | Output format (`format_json` includes `"schema_version": "1.0"`). |
| `-o`, `--output PATH` | Write report text to `PATH` instead of stdout. |
| `--config PATH` | Explicit `.robotdiff.yml` path (auto-discovered from repo root by default). |
| `--pose SPEC` | Inline joint positions (`"elbow_joint=1.57,wrist_joint=-0.5"`). |
| `--pose-file PATH` | JSON or YAML file mapping joint names to positions (rad or m). |
| `--render PATH` | Render ghost-diff PNG (`1600x900` iso or `1800x1100` quad). |
| `--render-svg PATH` | Render vector 3D ghost-diff SVG. |
| `--render-html PATH` | Export standalone Three.js interactive 3D HTML viewer. |
| `--views iso\|quad` | Camera layout for `--render` and `--render-svg` (default: `iso`). |
| `--fail-on-regression` | Exit with code `1` if any `Severity.ERROR` regression occurs. |
| `-V`, `--version` | Show installed `robotdiff` version and exit. |

### CI Runner (`python -m robotdiff.ci` / `robotdiff-ci`)

| Flag / Action Input | Description |
| :--- | :--- |
| `--base-ref REF` | Base git ref/SHA (defaults to PR base SHA from `GITHUB_EVENT_PATH` or `HEAD~1`). |
| `--head-ref REF` | Head git ref/SHA (default: `HEAD`). |
| `--files` / `files` | Space- or comma-separated file globs to filter changed robot files. |
| `--config` / `config` | Optional path to `.robotdiff.yml` policy config. |
| `--output-dir PATH` | Directory for rendered PNG/SVG/Markdown artifacts (default: `.robotdiff-out`). |
| `--comment-on-pr` / `comment-on-pr` | Create or update the single sticky PR comment via GitHub REST API. |
| `--upload-images-branch` / `upload-images-branch` | Commit rendered PNGs to an orphan branch for inline PR images. |
| `--fail-on-regression` / `fail-on-regression` | Exit with code `1` if any `Severity.ERROR` regression exists. |

## License

[MIT](LICENSE) — 2026 Paneendra Kumar. See [CONTRIBUTING.md](CONTRIBUTING.md) for development notes.
