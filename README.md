# robotdiff

`git diff` for robots — physical impact, kinematics, Jacobian & sweep checks, and 3D ghost overlays on every PR.

[![CI](https://github.com/paneendrakumar0/robotdiff/actions/workflows/ci.yml/badge.svg)](https://github.com/paneendrakumar0/robotdiff/actions/workflows/ci.yml)
[![Python 3.10+](https://img.shields.io/badge/python-3.10%2B-blue.svg)](https://www.python.org/downloads/)
[![License: MIT](https://img.shields.io/badge/license-MIT-green.svg)](LICENSE)
[![Release](https://img.shields.io/github/v/release/paneendrakumar0/robotdiff)](https://github.com/paneendrakumar0/robotdiff/releases)

![robotdiff 3D ghost diff](docs/demo_diff.png)

> See the bot live in action on [Demo PR #1: Extend forearm link and payload mass](https://github.com/paneendrakumar0/robotdiff/pull/1).

Robot description changes can shift the center of mass, change static joint
loads, or narrow a joint's allowed motion while looking like small XML edits.
RobotDiff turns those changes into a reviewable structural and calculated
physical diff. Treat collision, workspace, and torque-sweep outputs as
model-based estimates; they do not establish controller stability or hardware
safety. Across the 500 cataloged physical robots (645 descriptions), `226` pass
fully and `179` are partially supported (`111 / 124` evaluated robots pass
all applicable MuJoCo, Pinocchio, and Coal numerical checks); see the
[measured compatibility matrix](validation/COMPATIBILITY.md),
[corpus validation report](validation/ZOO_REPORT.md), and
[numerical validation report](validation/NUMERICAL_REPORT_100.md) before relying
on a particular input format or feature. Reproducible reviews and demos are
documented in [Validation Demos](docs/VALIDATION_DEMOS.md).

## Quickstart

From a clean machine with Git and [uv](https://docs.astral.sh/uv/) installed (ROS is not required):

```bash
git clone https://github.com/paneendrakumar0/robotdiff.git
cd robotdiff
uv sync --locked
# Optional: enable Collada (.dae) mesh geometry support alongside STL/OBJ
# uv sync --locked --extra collada
uv run robotdiff examples/six_dof_arm/v1.urdf
uv run robotdiff examples/six_dof_arm/v1.urdf examples/six_dof_arm/v2.urdf --render diff.png
```

Further examples from the checkout:

```bash
# Resolve the old model and referenced assets from a git commit
uv run robotdiff HEAD:examples/six_dof_arm/v1.urdf examples/six_dof_arm/v2.urdf --render diff.png

# Sample workspace poses and export quad-view PNG plus interactive HTML
uv run robotdiff examples/six_dof_arm/v1.urdf examples/six_dof_arm/v2.urdf \
  --pose "j2_shoulder_lift=0.6,j3_elbow=-0.4" \
  --sweep 200 \
  --views quad --render diff-quad.png \
  --render-html diff.html

# Optional, cautious engineering-impact interpretation
uv run robotdiff examples/six_dof_arm/v1.urdf examples/six_dof_arm/v2.urdf \
  --impact-output impact.json
```

`robotdiff` (`1.5.0rc1`) is not yet published on PyPI. To run the source-hosted CLI
without checking out the repository, or to test pre-release wheels once uploaded
to TestPyPI (see [`docs/TESTPYPI_GUIDE.md`](docs/TESTPYPI_GUIDE.md)):

```bash
uvx --from git+https://github.com/paneendrakumar0/robotdiff.git robotdiff old.urdf new.urdf
# Optional Collada (.dae) support and binary .usd/.usdc support (separate optional usd-core install):
# pip install "robotdiff[collada]"
```

## Supported Formats

| Format | Extensions | Parsed Capabilities |
| :--- | :--- | :--- |
| **URDF** | `.urdf` | Links, rotated inertial frames (`rpy`), joints (`revolute`, `continuous`, `prismatic`, `fixed`, `floating`, `planar`), `<mimic>`, `<gazebo><sensor>`, relative and `package://` meshes without ROS. |
| **Xacro** | `.xacro` | Uses `xacro` CLI if installed; pure-Python AST-safe fallback handles nested `<xacro:include>`, properties, macros, conditionals, and `${...}` math. |
| **MuJoCo MJCF** | `.xml`, `.mjcf` | Recursive `<include>`, `<compiler>` angle/euler/`meshdir`, `<default>` classes, `diaginertia`/`fullinertia`, `fromto` capsules, `<joint>`/`<freejoint>`, `<actuator>` limits, `<camera>`/`<site>`. |
| **Gazebo SDF** | `.sdf` | SDF 1.4–1.11 `<sdf><model>`, `<pose relative_to>`, `<inertial>`, primitives + `model://` meshes, `revolute`, `continuous`, `prismatic`, `fixed`, `ball`, `universal` joints, `<sensor>`. |
| **OpenUSD** | `.usda`, `.usd`, `.usdc` | Pure-Python ASCII `.usda` parser for OpenUSD Physics / REP-0158 (`Xform`, `xformOp:*`, `PhysicsMassAPI`, shapes/`Mesh`, `Physics*Joint` + `drive:*`, `Camera`); optional `usd-core` support for binary `.usd`/`.usdc`. |

These are parsed capabilities, not blanket compatibility claims. Multi-model
SDF worlds are not analyzed as complete worlds. Closed-loop OpenUSD
articulations are reported as unsupported for tree-based kinematics. OpenUSD
rigid bodies without explicit mass or inertia emit warnings because calculated
physical totals can be incomplete. See the [measured matrix](validation/COMPATIBILITY.md).

All 5 formats normalize into one IR ([`examples/six_dof_arm/`](examples/six_dof_arm/) includes parity models `v1.urdf`, `v1.xml`, `v1.sdf`, and `v1.usda`), allowing cross-format diffing such as `robotdiff v1.urdf v1.usda`.
For a Xacro that declares caller arguments, repeat `--xacro-arg NAME=VALUE`
as needed. The pinned Universal Robots UR10 benchmark supplies five arguments;
see [`validation/manifest_extra.json`](validation/manifest_extra.json) for its
exact model and configuration paths.

## Analysis & Visualization Capabilities

- **Kinematics & Static Gravity Torque:** $SE(3)$ FK at zero pose or `--pose` / `--pose-file`, Parallel Axis Theorem $3 \times 3$ total inertia, CoM shift (mm), reach delta (mm), static gravity torques, and effort utilization (>85% warning, >100% error).
- **Jacobian & Manipulability:** Auto-selects serial end-effector link (or `--ee-link NAME`), computes $6 \times n$ geometric Jacobian, Yoshikawa manipulability $w$, condition number $\kappa(J)$, $\sigma_{\min}$, and `singularity_regression` warnings.
- **Seeded Workspace & Torque Sweep (`--sweep N`):** Deterministic Monte Carlo joint sampling computing workspace convex-hull volume ($m^3$), bounding-box volume, and largest sampled gravity torque (not a guaranteed global maximum).
- **Pure-Python Self-Collision Detection:** Convex GJK pairwise collision and minimum clearance across primitives and mesh hulls with adjacent/fixed-joint cluster exclusion.
- **Sensors & MoveIt SRDF (`--srdf`):** Tracks world-frame sensor shifts and diffs MoveIt planning groups, group states, and `<disable_collisions>` while flagging stale link/joint references.
- **3D Renders & Live HTML Viewer:** Headless `1600x900` iso / `1800x1100` 2x2 quad PNG & SVG renders, plus a self-contained Three.js HTML viewer (`--render-html`) featuring real-time joint sliders, sweep animation, visual/collision toggles, and live EE delta readout.
- **Budgets & Git Refs:** Native `ref:path` resolution and `.robotdiff.yml` mass, CoM, reach, torque utilization, and sweep budgets (`policy_budget_exceeded`).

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

## Integrations

The action can be referenced from this repository; a GitHub Marketplace listing
has not been verified. The `v1` tag is floating, so pin a tested commit SHA for
reproducible workflows.

### GitHub Action & SARIF Code Scanning

Add inline PR annotations and sticky PR diff comments with rendered 3D ghost overlays:

```yaml
on: [pull_request]
jobs:
  robotdiff:
    runs-on: ubuntu-latest
    permissions:
      contents: write        # Required only if using upload-images-branch
      pull-requests: write
      security-events: write # Required for GitHub SARIF inline PR annotations
    steps:
      - uses: actions/checkout@v4
        with: { fetch-depth: 0 }
      - uses: paneendrakumar0/robotdiff@v1
        with:
          upload-images-branch: "robotdiff-assets"
          sarif-output: "robotdiff.sarif"
          fail-on-regression: "true"
      - if: always() && hashFiles('robotdiff.sarif') != ''
        uses: github/codeql-action/upload-sarif@v4
        with:
          sarif_file: robotdiff.sarif
```

### Pre-commit Hooks (`.pre-commit-config.yaml`)

Audit modified robot descriptions locally or enforce `.robotdiff.yml` budgets against `HEAD`:

```yaml
repos:
  - repo: https://github.com/paneendrakumar0/robotdiff
    rev: c2c70e2bc9d27251b532f2b29ba1396286c4f27b
    hooks:
      - id: robotdiff-audit     # Standalone physical, inertia, torque, and self-collision check
      # - id: robotdiff-head-diff  # Diff modified files against HEAD using .robotdiff.yml budgets
```

### MCP Server for AI Coding Agents (`robotdiff-mcp`)

Expose `audit_robot`, `diff_robots`, `render_robot_diff`, and `check_srdf_consistency` over stdio JSON-RPC 2.0 (Claude Code, Cursor, Antigravity, Codex):

```json
{
  "mcpServers": {
    "robotdiff": {
      "command": "uvx",
      "args": ["--from", "git+https://github.com/paneendrakumar0/robotdiff.git", "robotdiff-mcp"]
    }
  }
}
```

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

sweep_samples: 0
```

</details>

## CLI & Action Reference

### Direct Diff / Audit (`robotdiff OLD [NEW]`)

`OLD` and optional `NEW` accept local paths, `file://` URIs, or git rev-specs (`HEAD~1:robots/arm.urdf`, `main:arm.xml`). Omitting `NEW` runs a single-robot health audit.

| Flag | Description |
| :--- | :--- |
| `-f`, `--format terminal\|markdown\|json\|sarif` | Output format (SARIF 2.1.0 includes source file line numbers; JSON includes `"schema_version": "1.0"`). |
| `-o`, `--output PATH` | Write report text to `PATH` instead of stdout. |
| `--srdf PATH` | Optional MoveIt `.srdf` path (`--srdf OLD.srdf NEW.srdf` or single audit path). |
| `--config PATH` | Explicit `.robotdiff.yml` path (auto-discovered from repo root by default). |
| `--pose SPEC` / `--pose-file PATH` | Inline joint positions (`"elbow=1.57,wrist=-0.5"`) or JSON/YAML file. |
| `--ee-link NAME` | Target end-effector link for Jacobian and workspace sweep analysis. |
| `--sweep N` | Number of deterministic (`seed=42`) Monte Carlo poses for hull volume & peak torque sweep. |
| `--render PATH` / `--render-svg PATH` | Render ghost-diff PNG (`1600x900` iso or `1800x1100` quad) or vector SVG. |
| `--render-html PATH` | Export standalone Three.js interactive 3D HTML viewer with live joint sliders. |
| `--views iso\|quad` | Camera layout for `--render` and `--render-svg` (default: `iso`). |
| `--xacro-arg NAME=VALUE` | Pass Xacro argument(s) explicitly; repeat as needed. |
| `--fail-on-regression` | Exit with code `1` if any `Severity.ERROR` regression occurs. |
| `--cache-dir PATH` / `--offline` / `--registry PATH` | Configure Model Zoo local cache directory, offline resolution, or custom `registry.json`. |
| `-V`, `--version` | Show installed `robotdiff` version and exit. |

### Model Zoo Quickstart (`robotdiff models`)

RobotDiff includes an offline metadata catalog of **500 distinct physical robots** (`645` pinned descriptions across URDF, Xacro, MJCF, SDF, and OpenUSD) with bounded, integrity-verified on-demand caching (`0` third-party assets shipped in wheels/sdists):

```bash
robotdiff models search panda --redistribution-only
robotdiff models info franka_emika_panda
robotdiff models fetch franka_fr3 --all-formats
robotdiff diff zoo:franka_fr3@xacro zoo:franka_fr3@mjcf --offline --sweep 100
```

See [`MODEL_ZOO.md`](MODEL_ZOO.md) and [`docs/CLI.md`](docs/CLI.md) for search filters, `--accept-restricted-license`, `--strict-storage`, and cache management.

### CI Runner (`python -m robotdiff.ci` / `robotdiff-ci`)

| Flag / Action Input | Description |
| :--- | :--- |
| `--base-ref REF` / `--head-ref REF` | Git refs for diffing (`base-ref` defaults to PR base SHA or `HEAD~1`, `head-ref` to `HEAD`). |
| `--files` / `files` | Space- or comma-separated file globs to filter changed robot files. |
| `--config` / `config` | Optional path to `.robotdiff.yml` policy config. |
| `--output-dir PATH` | Directory for rendered PNG/SVG/Markdown artifacts (default: `.robotdiff-out`). |
| `--sarif-output` / `sarif-output` | Optional workspace-relative path (e.g. `robotdiff.sarif`) to write SARIF 2.1.0 annotations. |
| `--comment-on-pr` / `comment-on-pr` | Create or update the single sticky PR comment via GitHub REST API. |
| `--upload-images-branch` / `upload-images-branch` | Commit rendered PNGs to an orphan branch for inline PR images. |
| `--fail-on-regression` / `fail-on-regression` | Exit with code `1` if any `Severity.ERROR` regression exists. |

## Documentation & Validation Evidence

- **Guides:** [Model Zoo](MODEL_ZOO.md) | [Analysis Guide](docs/ANALYSIS_GUIDE.md) | [CLI Reference](docs/CLI.md) | [Python API](docs/API.md) | [MCP Server](docs/MCP.md) | [GitHub Action & Pre-commit](docs/GITHUB_ACTION.md) | [Architecture](docs/ARCHITECTURE.md) | [Security](docs/SECURITY.md) | [Reproducibility](docs/REPRODUCIBILITY.md) | [Validation Demos](docs/VALIDATION_DEMOS.md) | [Troubleshooting](docs/TROUBLESHOOTING.md) | [Model Contributions](docs/MODEL_CONTRIBUTION_GUIDE.md)
- **Release & Adoption:** [Release Notes v1.5.0](docs/RELEASE_NOTES_v1.5.0.md) | [TestPyPI Guide](docs/TESTPYPI_GUIDE.md) | [Migration & Rollback](docs/MIGRATION_AND_ROLLBACK.md) | [PyPI Description Draft](docs/PYPI_DESCRIPTION.md) | [Marketplace Draft](docs/MARKETPLACE_DRAFT.md) | [Demo Storyboard](docs/DEMO_STORYBOARD.md) | [Announcement Drafts](docs/ANNOUNCEMENT_DRAFTS.md)
- **Validation & Audits:** [Zoo 645-Corpus Report](validation/ZOO_REPORT.md) | [Core Baseline Report](validation/REPORT.md) | [Numerical Report (124 Robots)](validation/NUMERICAL_REPORT_100.md) | [Numerical Summary](validation/NUMERICAL_REPORT.md) | [Compatibility Matrix](validation/COMPATIBILITY.md) | [Security Report](validation/SECURITY_REPORT.md) | [License Review](validation/ZOO_LICENSE_REVIEW.md) | [Third-Party Licenses](validation/THIRD_PARTY_LICENSES.md) | [SBOM](validation/SBOM.json) | [Benchmark Methodology](validation/BENCHMARK_METHODOLOGY.md) | [Release Checklist](validation/RELEASE_CHECKLIST.md)
- **Citation:** See [`CITATION.cff`](CITATION.cff) for software citation metadata.

## License

[MIT](LICENSE) — 2026 Paneendra Kumar. See [CONTRIBUTING.md](CONTRIBUTING.md) for development notes.
