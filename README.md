# robotdiff

Semantic, kinematic, inertial, and self-collision diffs (`git diff` for robots) across URDF, Xacro, MJCF, SDF, and OpenUSD descriptions—no ROS runtime required.

[![CI](https://github.com/paneendrakumar0/robotdiff/actions/workflows/ci.yml/badge.svg)](https://github.com/paneendrakumar0/robotdiff/actions/workflows/ci.yml)
[![Python 3.10+](https://img.shields.io/badge/python-3.10%2B-blue.svg)](https://www.python.org/downloads/)
[![License: MIT](https://img.shields.io/badge/license-MIT-green.svg)](LICENSE)
[![Release](https://img.shields.io/github/v/release/paneendrakumar0/robotdiff)](https://github.com/paneendrakumar0/robotdiff/releases)

![robotdiff 3D ghost diff](docs/demo_diff.png)

> Live bot example: [Demo PR #1 — Extend forearm link and payload mass](https://github.com/paneendrakumar0/robotdiff/pull/1).

Small XML or USD edits can quietly shift a robot's center of mass, overload joint actuators, invalidate MoveIt SRDF pairs, or introduce self-collisions across simulators. RobotDiff parses robot descriptions in pure Python, computes physical and structural deltas, and outputs actionable CI gates and 3D overlays. Collision distances, workspace sweeps, and static gravity torques are model-based engineering estimates rather than hardware safety certifications.

---

## Installation

Install from a clean Python `3.10+` checkout with Git and [uv](https://docs.astral.sh/uv/) (no ROS installation required):

```bash
git clone https://github.com/paneendrakumar0/robotdiff.git
cd robotdiff
uv sync --locked

# Optional COLLADA (.dae) mesh geometry support:
# uv sync --locked --extra collada
```

Or run the `v1.5.0rc1` pre-release directly from source without checking out the repo (`robotdiff` is not yet published on PyPI):

```bash
uvx --from git+https://github.com/paneendrakumar0/robotdiff.git robotdiff old.urdf new.urdf
```

For binary `.usd`/`.usdc` stages beyond ASCII `.usda`, install `usd-core` separately in your environment.

---

## Quick Start

```bash
# 1. Single-robot structural and physical health audit
uv run robotdiff examples/six_dof_arm/v1.urdf

# 2. Physical & kinematic diff with 3D ghost overlay and interactive HTML viewer
uv run robotdiff examples/six_dof_arm/v1.urdf examples/six_dof_arm/v2.urdf \
  --pose "j2_shoulder_lift=0.6,j3_elbow=-0.4" \
  --sweep 200 \
  --views quad --render diff-quad.png \
  --render-html diff.html

# 3. Diff across Git commits or across formats (URDF vs OpenUSD)
uv run robotdiff HEAD~1:examples/six_dof_arm/v1.urdf examples/six_dof_arm/v2.urdf
uv run robotdiff examples/six_dof_arm/v1.urdf examples/six_dof_arm/v1.usda

# 4. Discover and analyze permissively licensed robots from the Model Zoo
uv run robotdiff models search panda --redistribution-only
uv run robotdiff models fetch franka_emika_panda --format-type urdf
uv run robotdiff zoo:franka_emika_panda@urdf --offline
```

<details>
<summary>Example 4-view quad ghost diff output (examples/six_dof_arm/v1.urdf -> v2.urdf)</summary>

![robotdiff 4-view quad ghost diff](docs/demo_quad.png)

</details>

---

## Core Features

- **Structural, Control & SRDF Diffs:** Detects link/joint/limit edits, `<ros2_control>` interfaces, ROS 1 `<transmission>` blocks, sensor pose shifts, and stale MoveIt `.srdf` planning groups or disabled collision pairs.
- **Kinematics, Inertia & Gravity Loads:** Recursive $SE(3)$ forward kinematics, world center of mass, Parallel Axis Theorem $3 \times 3$ composite inertia, $6 \times n$ geometric Jacobian & manipulability metrics, and static gravity torques ($\mathbf{g} = [0, 0, -9.80665]\,\text{m/s}^2$).
- **Analytical Self-Collision & Workspace Sweeps:** Pure-Python GJK minimum separation distances across primitives and convex hulls plus deterministic (`seed=42`) Monte Carlo workspace and worst-case torque sampling.
- **Visualization & Formats:** Headless isometric/quad PNG and vector SVG ghost overlays, standalone interactive Three.js HTML diffs with live joint sliders, JSON (`schema_version: "1.0"`), Markdown, and SARIF 2.1.0 annotations.
- **CI, Pre-commit & MCP Automation:** Composite GitHub Action (`robotdiff-ci`) with fork-safe token isolation and `.robotdiff.yml` budgets, `pre-commit` hooks (`robotdiff-hook`), and a stdio JSON-RPC 2.0 MCP server (`robotdiff-mcp`).
- **Offline Curated Model Zoo Index (`robotdiff models`):** Bundles metadata only (`0` third-party assets packaged) across `500` physical robots (`645` pinned descriptions) with SHA-256 verification, bounded cache sizing, and per-asset license gating (`41` restricted/uncertain models require explicit opt-in).

---

## Supported Formats

| Format | Extensions | Capabilities |
|---|---|---|
| **URDF** | `.urdf` | Links, rotated inertials (`rpy`), joints (`revolute`, `continuous`, `prismatic`, `fixed`, `floating`, `planar`), `<mimic>`, sensors, relative and `package://` meshes without ROS. |
| **Xacro** | `.xacro` | Uses ROS `xacro` CLI when available; pure-Python AST-safe evaluator handles `<xacro:include>` namespaces, properties, `load_yaml`, macros, conditionals, and `${...}` expressions. |
| **MuJoCo MJCF** | `.xml`, `.mjcf` | Recursive `<include>`, `<compiler>`/`<default>` inheritance, `diaginertia`/`fullinertia`, mesh/capsule/`fromto` inertias, `<joint>` pivots, `<freejoint>`, `<actuator>`, sensors. |
| **Gazebo SDF** | `.sdf` | SDF `1.4`–`1.11` `<model>`, `<pose relative_to>`, `model://` URI resolution, `<inertial>`, primitives/meshes, `revolute`/`continuous`/`prismatic`/`fixed`/`ball`/`universal` joints, sensors. |
| **OpenUSD** | `.usda`, `.usd`, `.usdc` | Pure-Python ASCII `.usda` physics articulations (`Xform`, `PhysicsMassAPI`, primitives/`Mesh`, `Physics*Joint` + drives); optional `usd-core` support for binary `.usd`/`.usdc`. |

Unsupported constructs are explicitly flagged rather than approximated—most notably multi-model SDF worlds, SDF `screw` joints, MJCF `<equality>` closed loops, zero-link Xacro helper macros, and closed-loop OpenUSD graphs.

---

## Measured Compatibility Summary

Benchmarked across the pinned corpus without modifying upstream robot descriptions ([full corpus report](validation/ZOO_REPORT.md), [compatibility matrix](validation/COMPATIBILITY.md)):

- **Full Corpus (`645` descriptions / `500` cataloged physical robots, commit `2971c42`):** **`226`** robots passed cleanly and **`179`** are partially supported (`405 / 500` operational robots; `312` passed + `209` partially supported across descriptions; `49` unsupported due to closed loops, zero-link macros, or screw/multi-model limits; `15` upstream-invalid; `60` missing external ROS dependencies or exceeding `250 MiB` storage caps; `0` crashes).
- **Independent Multi-Engine Reference Validation ([`NUMERICAL_REPORT_100.md`](validation/NUMERICAL_REPORT_100.md)):** Evaluated **`124`** physical robots (`100` configurations each, `seed=20261228`) against **MuJoCo 4.2.0**, **Pinocchio 4.1.0**, and **Coal 3.0.3**, with **`111`** passing every applicable numerical metric and **`116`** multi-format pairs verified in cross-format checks.

---

## Documentation

- **Usage, Analysis & Troubleshooting:** [`docs/CLI.md`](docs/CLI.md) and [`docs/VALIDATION_DEMOS.md`](docs/VALIDATION_DEMOS.md)
- **Python API:** [`docs/API.md`](docs/API.md)
- **Model Zoo & Model Contributions:** [`docs/MODEL_ZOO.md`](docs/MODEL_ZOO.md)
- **ROS 2, GitHub Action & Pre-commit:** [`docs/GITHUB_ACTION.md`](docs/GITHUB_ACTION.md)
- **MCP Agent Server (`robotdiff-mcp`):** [`docs/MCP.md`](docs/MCP.md)
- **Architecture:** [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md)
- **Security Threat Model & Audits:** [`docs/SECURITY.md`](docs/SECURITY.md), [`validation/SECURITY_REPORT.md`](validation/SECURITY_REPORT.md), [`validation/THIRD_PARTY_LICENSES.md`](validation/THIRD_PARTY_LICENSES.md), [`validation/SBOM.json`](validation/SBOM.json)
- **Known Limitations:** [`validation/COMPATIBILITY.md`](validation/COMPATIBILITY.md)
- **Reproducible Benchmarks:** [`docs/REPRODUCIBILITY.md`](docs/REPRODUCIBILITY.md), [`validation/BENCHMARK_METHODOLOGY.md`](validation/BENCHMARK_METHODOLOGY.md), [`validation/ZOO_REPORT.md`](validation/ZOO_REPORT.md), [`validation/NUMERICAL_REPORT_100.md`](validation/NUMERICAL_REPORT_100.md), [`validation/NUMERICAL_REPORT.md`](validation/NUMERICAL_REPORT.md), [`validation/REPORT.md`](validation/REPORT.md)

---

## Contributing & License

- **Contributing:** See [`CONTRIBUTING.md`](CONTRIBUTING.md) and [`CHANGELOG.md`](CHANGELOG.md).
- **Citation:** See [`CITATION.cff`](CITATION.cff).
- **License:** [MIT](LICENSE) — Copyright (c) 2026 Paneendra Kumar.
