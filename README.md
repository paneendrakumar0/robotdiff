# robotdiff

`git diff` for robots — physical impact, kinematics, and 3D ghost overlays on every PR.

[![CI](https://github.com/paneendrakumar0/robotdiff/actions/workflows/ci.yml/badge.svg)](https://github.com/paneendrakumar0/robotdiff/actions/workflows/ci.yml)
[![Python 3.11+](https://img.shields.io/badge/python-3.11%2B-blue.svg)](https://www.python.org/downloads/)
[![License: MIT](https://img.shields.io/badge/license-MIT-green.svg)](LICENSE)

![robotdiff 3D ghost diff](docs/demo_diff.png)

## Quickstart

Run directly without installing or cloning via `uvx` (zero ROS dependency):

```bash
uvx --from git+https://github.com/paneendrakumar0/robotdiff.git robotdiff old.urdf new.urdf --render diff.png
```

Or install locally for CLI usage:

```bash
# With uv
uv tool install git+https://github.com/paneendrakumar0/robotdiff.git

# Or with pip
pip install git+https://github.com/paneendrakumar0/robotdiff.git
```

Try it on the bundled 3-DOF arm fixtures (including cross-format URDF vs. MuJoCo MJCF):

```bash
robotdiff tests/fixtures/arm_v1.urdf tests/fixtures/arm_v2.urdf --render diff.png
robotdiff tests/fixtures/arm_v1.xml tests/fixtures/arm_v2.urdf --format markdown
```

## GitHub Action (PR Bot)

Drop this workflow into `.github/workflows/robotdiff.yml` to compute physical diffs, render 3D ghost overlays, and post a single sticky summary comment on every pull request:

```yaml
on: [pull_request]
jobs:
  robotdiff:
    runs-on: ubuntu-latest
    permissions: { contents: read, pull-requests: write }
    steps:
      - uses: actions/checkout@v4
        with: { fetch-depth: 0 }
      - uses: paneendrakumar0/robotdiff@v0.1.0
        with: { fail-on-regression: "true" }
```

To embed rendered PNGs inline in PR comments instead of downloading the workflow artifact, grant `contents: write` and pass `upload-images-branch: "robotdiff-assets"`.

## Example PR Comment

Comparing `arm_v1.urdf` against `arm_v2.urdf` (extended upper arm, heavier payload, updated joint limits) generates:

```markdown
<!-- robotdiff-pr-comment -->
## robotdiff PR Summary

| Robot | Change | Mass Delta | CoM Shift | Reach Delta | Regressions |
| :--- | :--- | ---: | ---: | ---: | :--- |
| `arm.urdf` | MODIFIED | +1.800 kg (+18.8%) | 87.43 mm | +87.19 mm | PASS |

### `arm.urdf`

**Formats:** `urdf` -> `urdf` | **Status:** PASS (no physical regressions)

| Metric | Old | New | Delta |
| :--- | ---: | ---: | ---: |
| **Total Mass** | 9.6000 kg | 11.4000 kg | +1.8000 kg (+18.75%) |
| **World CoM (m)** | `[0.1188, 0.0000, 0.2437]` | `[0.2026, 0.0000, 0.2684]` | `[+0.0839, +0.0000, +0.0247]` (**87.43 mm**) |
| **Workspace Reach** | 816.58 mm | 903.77 mm | +87.19 mm |
| **Principal Inertia (kg·m²)** | `[0.12099, 0.50753, 0.60301]` | `[0.14400, 0.97184, 1.08965]` | `[+0.02301, +0.46431, +0.48664]` |
| **DOFs** | 3 | 3 | +0 |
```

Per-link and per-joint changes are placed inside collapsible `<details>` blocks below the summary table.

## Supported Formats & Checks

| Capability | Details |
| :--- | :--- |
| **URDF (`.urdf`)** | Links, joints, inertial frame rotation (`rpy`), relative and local `package://` mesh resolution without ROS. |
| **Xacro (`.xacro`)** | Uses `xacro` CLI when installed; falls back to an AST-safe pure-Python expander (`property`, `macro`, `if`/`unless`, `include`, math `${...}`). |
| **MuJoCo MJCF (`.xml`, `.mjcf`)** | Body trees, `<compiler>` angle/euler/meshdir, `<default>` classes, `<asset>` meshes, `diaginertia`/`fullinertia`, `fromto`, `<joint>`/`<freejoint>`, `<actuator>` efforts. |
| **Cross-Format Diffing** | Normalizes URDF, Xacro, and MJCF into one intermediate representation so `arm.urdf` can be diffed directly against `arm.xml`. |
| **Kinematics & Inertials** | $SE(3)$ forward kinematics, world Center of Mass, Parallel Axis Theorem combined $3 \times 3$ inertia, principal moments, bounding-box reach, DOFs. |
| **Regression Checks** | `ERROR`: negative/zero mass on moving links, non-positive-definite inertia, inertia triangle-inequality violation, inverted joint limits, zero joint axis, orphan links, kinematic cycles. `WARNING`: missing meshes, unbounded revolute/prismatic limits. |

## CLI Reference

### Direct File Comparison (`robotdiff`)

```text
robotdiff OLD NEW [OPTIONS]
```

| Flag | Description |
| :--- | :--- |
| `-f`, `--format terminal\|markdown\|json` | Output report format (default: `terminal`). |
| `-o`, `--output PATH` | Write report text to `PATH` instead of stdout. |
| `--render PATH` | Render a `1600x900` isometric 3D ghost-diff PNG to `PATH`. |
| `--render-svg PATH` | Render a vector 3D ghost-diff SVG to `PATH`. |
| `--fail-on-regression` | Exit with code `1` if any `Severity.ERROR` regression is detected. |

### CI Runner (`python -m robotdiff.ci` / `robotdiff-ci`)

| Flag | Description |
| :--- | :--- |
| `--base-ref REF` | Base git ref/SHA (defaults to PR base SHA from `GITHUB_EVENT_PATH` or `HEAD~1`). |
| `--head-ref REF` | Head git ref/SHA (default: `HEAD`). |
| `--files GLOBS` | Space- or comma-separated file globs to filter changed robot files. |
| `--output-dir PATH` | Directory for rendered PNG/SVG/Markdown outputs (default: `.robotdiff-out`). |
| `--comment-on-pr` / `--no-comment-on-pr` | Create or update the single sticky PR comment via GitHub REST API. |
| `--upload-images-branch BRANCH` | Commit PNG renders to an orphan branch for inline Markdown images. |
| `--fail-on-regression` | Exit with code `1` if any `Severity.ERROR` regression is detected. |
