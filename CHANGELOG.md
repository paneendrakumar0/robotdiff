# Changelog

All notable changes to `robotdiff` are documented in this file.

## [1.5.1] - release candidate, unpublished

- Correct one-degree-of-freedom mimic-joint FK, Jacobian, static gravity,
  effort-limit warnings, and sampled workspace peak loads using independent
  joint coordinates. Invalid mimic references, cycles, incompatible joint types,
  and inconsistent follower overrides now raise actionable errors.
- Enforce the restricted-asset consent gate for online retrieval and offline
  cache reuse. Full-corpus and staged benchmark scripts no longer bypass it.
- Label older Model Zoo and independent-reference measurements as historical;
  they are not v1.5.1 validation outcomes.
- Add a package-only quickstart that works without a source checkout and explain
  virtual-environment installation on externally managed Python systems.

## [1.5.0] - 2026-12-30

### Added & Fixed (Model Zoo & Final Engineering)
- **Offline Curated Model Zoo (`robotdiff.zoo`, `robotdiff models ...`):**
  - Bundles metadata only (`500` physical robots / `645` pinned representations across URDF, Xacro, MJCF, SDF, and OpenUSD) in `src/robotdiff/zoo/data/registry.json` validated against Draft 2020-12 JSON Schema (`0` third-party assets packaged).
  - Adds `robotdiff models list|search|info|fetch|cache|validate`, `zoo:<id>@<format>` resolution on `diff`/`audit`, offline cache mode (`--offline`), and cross-format comparison (`compare_cached_representations`).
- **Download & Transient Storage Security (`zoo/cache.py`):**
  - Enforces HTTPS-only remotes, 40-char SHA-1 Git pins, post-checkout entry SHA-256 verification, Git `ls-tree` preflight (`250 MiB` per-model cap, blocking submodules `160000` and symlinks `120000`), streamed `.tar.gz`/`.zip` decompression bounds, POSIX `RLIMIT_FSIZE`, whole-root LRU eviction accounting for `index.json`/staging overhead, and fail-closed `strict_storage_limit`.
- **Asset-Level Licensing & Opt-In Gate (`ZOO_LICENSE_REVIEW.md`):**
  - Reviewed all `85` flagged robots (`100` representations) across descriptions, visual/collision meshes, textures, and OEM terms; gates `41` restricted/uncertain models behind `--accept-restricted-license` while keeping `459` clear for redistribution.
- **Parser Recovery & Independent Validation:**
  - Implemented MJCF mesh/capsule/joint-pivot inertia (`float32` vertex fidelity matching MuJoCo `4.2.0`), Xacro `insert_block` forwarding, slicing/boolean coercion, `trimesh` geometry LRU caching, and zero-link Xacro macro fragment classification (`unsupported`).
  - Verified `124` distinct physical robots (`100` poses each) across MuJoCo `4.2.0`, Pinocchio `4.1.0`, and Coal `3.0.3` (`111` all-applicable passing, `57` floating-base SE(3), `109` Coal) and executed bounded single-commit `645`-representation full-corpus validation (`312` passed, `209` partially supported, `0` crashes).
- **Documentation & Validation Evidence:** Added `docs/MODEL_ZOO.md`, `docs/API.md`, `docs/CLI.md`, `docs/MCP.md`, `docs/GITHUB_ACTION.md`, `docs/ARCHITECTURE.md`, `docs/SECURITY.md`, `docs/REPRODUCIBILITY.md`, `docs/VALIDATION_DEMOS.md`, `CITATION.cff`, and validation reports.

### Upgrade Notes (`1.4.0` -> `1.5.0`)
- **Optional COLLADA Extra:** Base installations now fall back to box placeholders cleanly instead of failing when `.dae` files are rendered without `pycollada`. Install `robotdiff[collada]` for full `.dae` mesh decoding.
- **Default License Gating in Model Zoo:** `ModelCache` defaults to `allow_restricted_downloads=False`, blocking automatic download of `41` restricted/uncertain models unless `--accept-restricted-license` is passed.
- **Fail-Closed Parser Bounds:** `ROBOTDIFF_MAX_XML_BYTES` (`16 MiB`), depth/element limits, and `ROBOTDIFF_MAX_MESH_BYTES` (`64 MiB`) enforce resource bounds by default (override via environment variables for trusted local models).
- **MJCF & OpenUSD Accuracy:** MJCF mesh/capsule inertia (`float32` vertex fidelity) and OpenUSD joint pivot (`child_origin_xyz`/`rpy`) fixes align results with MuJoCo `4.2.0` and `pxr.UsdPhysics`, changing inertials on previously implicit-mass MJCF models relative to `1.4.0`.
- **Standalone Audit Invocation:** Single-robot audits use `robotdiff <FILE>` on the main CLI (`robotdiff-hook audit` in pre-commit; `audit_robot` in `robotdiff-mcp`).

## [1.4.0] - 2026-12-18

### Added
- **`ros2_control` & ROS 1 `<transmission>` Diffing (`models.py`, `urdf_parser.py`, `diff_engine.py`, `formatters.py`):**
  - Parses `<ros2_control>` blocks (system/actuator/sensor, hardware plugins & parameters, joint command/state interfaces, `initial_value`, and mimic parameters) as well as legacy ROS 1 `<transmission>` blocks (`type`, joint/actuator `hardwareInterface`, `mechanicalReduction`, and actuator names).
  - Detects `control_joint_not_found` (`Severity.ERROR`), `control_interface_removed` (`Severity.WARNING`), and `hardware_plugin_changed` (`Severity.WARNING`) regressions across control diffs and single-robot audits.
  - Renders compact Control Interfaces summaries in terminal, Markdown, JSON (`"control_interfaces"`), and SARIF outputs whenever control tags are present, keeping models without control tags uncluttered.
- **Cross-Release Format Compatibility (`xacro_parser.py`, `sdf_parser.py`, `mjcf_parser.py`, `_xml_utils.py`, `loader.py`):**
  - Supports ROS 1 `$(find pkg)` and ROS 2 `$(find-pkg-share pkg)` / `$(find-pkg-prefix pkg)`, legacy unprefixed `<property>`/`<macro>`/`<insert_block>` tags, macro `^` parameter forwarding, and `$(arg name)` with `<xacro:arg>` defaults in pure-Python Xacro expansion.
  - Supports SDF 1.4 through 1.11 (`<frame>`, `<pose relative_to="...">`, `model://` URI resolution via `model.config`/`models/`, SDF 1.4–1.6 `<use_parent_model_frame>`, nested `<model>`, and local/fallback `<include>` handling).
  - Supports MuJoCo 2.x and 3.x (`autolimits`, `limited="auto"`, `assetdir`, inline `<mesh vertex/face>`, `<tendon>`, `<site>`, `<camera>`, `<flexcomp>`, special geom skipping, and `<default class="...">` inheritance chains).
- **Python 3.10–3.13 & Cross-OS Support (`.github/workflows/ci.yml`, `pyproject.toml`, `git_refs.py`, `cli.py`):**
  - Restored Python 3.10+ compatibility (`requires-python = ">=3.10"`) and expanded GitHub Actions CI across Ubuntu (Python 3.10, 3.11, 3.12, 3.13), macOS (Python 3.12), and Windows (Python 3.12).
  - Hardened Windows `file://` URI, drive-letter path resolution, and UTF-8 stdout fallback handling.
- **Tests:** Added `tests/test_control_and_compat.py` and `tests/test_backward_compat.py` locking down v1.x JSON schema keys, CLI flags, `.robotdiff.yml` config loading, and public Python API exports.

## [1.3.1] - 2026-12-17

### Added & Fixed
- Added `examples/six_dof_arm/v1.usda` providing full 5-format parity (`URDF`, `MJCF`, `SDF`, `OpenUSD`) on the flagship 6-DOF robot arm alongside regenerated `docs/demo_diff.png` and `docs/demo_quad.png`.
- Updated `README.md` with 5-format comparison, GitHub Action SARIF Code Scanning snippet, `.pre-commit-config.yaml` hook config, and `robotdiff-mcp` stdio setup.
- Tightened `action.yml` Marketplace description under 125 characters covering OpenUSD support.

## [1.3.0] - 2026-12-17

### Added
- **Source Line Tracking & SARIF 2.1.0 Formatter (`formatters.py`, parsers, `cli.py`, `ci.py`, `action.yml`):** Recorded `source_line` metadata on `Link`, `Joint`, `SensorMount`, `Geometry`, and SRDF entries across URDF, MJCF, SDF, OpenUSD, and SRDF parsers. Added `--format sarif` (`format_sarif` / `build_sarif_document`) outputting SARIF 2.1.0 diagnostics with `ruleId`, `message`, `%SRCROOT%` file URI, and exact `startLine`. Added sanitized `--sarif-output` in `robotdiff.ci` and `sarif-output` input in `action.yml` for `github/codeql-action/upload-sarif@v3` inline PR annotations.
- **Pre-commit Hook Support (`.pre-commit-hooks.yaml`, `src/robotdiff/hooks.py`):** Added `robotdiff-audit` and `robotdiff-head-diff` pre-commit hooks backed by `robotdiff-hook` (`audit` and `head-diff`), automatically ignoring non-robot XML files such as ROS `package.xml` and launch XMLs.
- **Built-in Stdio MCP Server (`src/robotdiff/mcp_server.py`):** Added a zero-extra-dependency stdio JSON-RPC 2.0 MCP server (`robotdiff-mcp`) supporting `initialize`, `notifications/initialized`, `ping`, `tools/list`, and `tools/call` for `audit_robot`, `diff_robots`, `render_robot_diff`, and `check_srdf_consistency`.
- **Tests:** Added `tests/test_sarif_and_hooks.py` and `tests/test_mcp_server.py`.

## [1.2.0] - 2026-12-17

### Added
- **Geometric Jacobian, Manipulability & Singularity Diffing (`src/robotdiff/analysis.py`):** Auto-detects serial end-effector links (or accepts `--ee-link NAME`), computes the $6 \times n$ world-frame geometric Jacobian $J(q)$, translational and full 6-DOF Yoshikawa manipulability $w = \sqrt{\det(J J^T)}$, condition number $\kappa(J)$, and $\sigma_{\min}$. Flags `singularity_regression` (`Severity.WARNING`) when $\sigma_{\min}$ drops below `1e-3` or drops by more than 50%.
- **Seeded Monte Carlo Workspace & Worst-Case Torque Sweep (`--sweep N`, `sweep_samples`):** Opt-in deterministic sweep (`seed=42`) sampling joint configurations across joint limits to compute workspace convex-hull volume (`ConvexHull`), bounding-box volume, max reach, and per-joint worst-case static gravity torque + peak pose, flagging `sweep_torque_exceeds_effort_limit` (`Severity.ERROR`) or `sweep_high_torque_utilization` (`Severity.WARNING`). Also configurable via `.robotdiff.yml` `sweep_samples`.
- **Interactive Joint Sliders in 3D HTML Viewer (`src/robotdiff/html_renderer.py`):** Embeds `kinematic_tree` (`old`, `new`, `slider_joints`) with link-local meshes, a real-time **Joint Controls** sidebar for every shared actuated joint, **Reset to Zero Pose** and **Animate Sweep** controls, live Three.js FK articulation for both red/green ghost arms and CoM markers, and a live end-effector position delta HUD readout.
- **Tests:** Added `tests/test_analysis.py` (analytical & central finite-difference Jacobian verification, Yoshikawa manipulability, singularity warning, deterministic sweep volume/torque checks) and extended `tests/test_renderer.py`.

## [1.1.0] - 2026-12-17

### Added
- **OpenUSD Support (`src/robotdiff/parsers/usd_parser.py`):** Pure-Python parser for ASCII OpenUSD (`.usda`) articulations following OpenUSD Physics / REP-0158 conventions (`Xform` hierarchies, `xformOp:*`, `PhysicsMassAPI`, `Cube`/`Sphere`/`Cylinder`/`Capsule`/`Mesh` shapes with inline vertices/faces, `Physics*Joint` + `drive:*` limits/damping, `Camera` sensors), plus optional binary `.usd`/`.usdc` fallback via `pxr.Usd` (`usd-core`) with actionable `UnsupportedFormatError` guidance when absent. Registered in `loader.py` and `robotdiff.ci` for 5-way cross-format diffing.
- **Single-Robot Health Audit Mode (`robotdiff OLD`):** Made `NEW` optional on the CLI; passing a single robot runs `audit_model` / `audit_policy` (`validate_model`, FK kinematics, static gravity torques, self-collision check, sensor world poses, optional SRDF checks, and `.robotdiff.yml` gravity utilization gates) with full terminal, Markdown, JSON (`"mode": "audit"`), PNG/SVG, and interactive HTML output.
- **Sensor Frame Shift Tracking (`SensorMount`, `SensorPose`, `SensorDiff`):** Extracts camera, IMU, lidar, and site frames from URDF (`<gazebo><sensor>` / `<link><sensor>`), SDF (`<sensor>`), MJCF (`<camera>` / `<site>`), and OpenUSD (`Camera`), computes world-frame translation/rotation deltas, and emits `sensor_frame_shifted` warnings when an upstream change moves a sensor without editing its mount.
- **MoveIt SRDF Diffing (`src/robotdiff/srdf.py`, `--srdf`):** Parses and diffs planning groups, named `<group_state>` configurations, and `<disable_collisions>` pairs across explicit `--srdf` paths or auto-detected sibling `.srdf` files, flagging `stale_srdf_reference` errors whenever renamed or removed links/joints leave stale SRDF references.
- **Fixtures & Tests:** Added `tests/fixtures/arm_v1.usda`, `arm_v1.srdf`, `arm_v2.srdf`, `arm_sensors_v1.urdf`, `arm_sensors_v2.urdf`, `tests/test_usd_parser.py`, and `tests/test_audit_and_srdf.py`.

## [1.0.1] - 2026-12-17

### Fixed
- Silenced spurious SciPy gimbal-lock `UserWarning` in `rotation_matrix_to_rpy` for exact +/-90 degree pitch orientations across MJCF and SDF models.
- Improved error reporting in `resolve_robot_input` when a git rev-spec branch or commit reference cannot be resolved.
- Surfaced explicit self-collision status and `.robotdiff.yml` policy gate results in Markdown PR summaries and `format_json` (`policy_source`).

## [1.0.0] - 2026-12-17

### Added
- Stable public Python API (`robotdiff.__version__ = "1.0.0"`, `load_robot`, `compute_kinematics`, `diff_models`, `check_self_collisions`, `render_ghost_diff`, `render_html_diff`, `evaluate_policy`) and CLI `--version` / `-V` flag.
- `"schema_version": "1.0"` top-level field on JSON diff output (`format_json`).
- MuJoCo MJCF `<include file="..."/>` expansion with circular-include detection and `includedir` support.
- URDF `<mimic>` joint parsing, dependent FK evaluation, and diff tracking.
- Fixed zero-mass virtual sensor frame handling in model validation.
- Flagship 6-DOF articulated robot arm examples across URDF, MJCF, and SDF under `examples/six_dof_arm/` with isometric and quad demo renders in `docs/`.
- Hardening test suite (`tests/test_edge_cases.py`), `.github/workflows/release.yml` for PyPI Trusted Publishing, and `CONTRIBUTING.md`.

## [0.4.0] - 2026-12-17

### Added
- Git-native `ref:path` resolution (`src/robotdiff/git_refs.py`) enabling `robotdiff HEAD~1:robots/arm.urdf robots/arm.urdf` and `robotdiff main:arm.urdf feature:arm.urdf`, extracting sibling relative meshes and Xacro includes while distinguishing Windows drive letters and `file://` URIs.
- Policy gate configuration via `.robotdiff.yml` and `--config` (`src/robotdiff/config.py`) supporting `budgets` (`max_mass_delta_kg`, `max_mass_delta_pct`, `max_com_shift_mm`, `max_reach_delta_mm`, `max_gravity_torque_utilization_pct`), `checks` (`fail_on_new_self_collision`, `ignore_links`, `ignore_collision_pairs`), and named `poses`.
- `.robotdiff.example.yml` reference template and `config` input in `action.yml`.
- Unit tests in `tests/test_git_refs.py` and `tests/test_config.py`.

## [0.3.0] - 2026-12-17

### Added
- Pure-Python self-collision and minimum clearance detector (`src/robotdiff/collision.py`) using convex GJK across boxes, spheres, cylinders, capsules, and mesh convex hulls with automatic adjacent-link and fixed-joint cluster exclusion.
- Self-collision diffing in `diff_models` reporting `new_self_collision` (`Severity.ERROR`), `existing_self_collision` (`Severity.WARNING`), resolved pairs, and clearance changes across terminal, Markdown, and JSON formatters.
- Multi-view quad PNG/SVG layout (`--views iso|quad`) producing `1800x1100` 2x2 Isometric, Top (XY), Front (XZ), and Side (YZ) views.
- Standalone interactive Three.js 3D HTML viewer (`src/robotdiff/html_renderer.py`, `--render-html diff.html`) with mesh decimation/capping, visual vs. collision toggles, opacity control, CoM markers, and click-to-inspect link metrics.
- Unit and CLI tests in `tests/test_collision.py` and `tests/test_renderer.py`.

## [0.2.0] - 2026-12-17

### Added
- Gazebo SDF parser (`src/robotdiff/parsers/sdf_parser.py`) supporting SDF 1.6 through 1.10 (`<sdf><model>`, `<pose relative_to>`, `<inertial>`, `<visual>`, `<collision>`, `model://` meshes, and `revolute`, `continuous`, `prismatic`, `fixed`, `ball`, `universal` joints) with auto-detection in `loader.py` and `robotdiff.ci`.
- Non-zero joint pose evaluation via `--pose` and `--pose-file` (JSON or YAML) wired into kinematics, diffing, and 3D rendering.
- Static gravity torque/force computation (`g = [0, 0, -9.80665]`) and effort utilization percentage reporting across terminal, Markdown, and JSON formatters.
- Gravity effort regression checks: `high_gravity_torque_utilization` (`Severity.WARNING` > 85%) and `gravity_torque_exceeds_effort_limit` (`Severity.ERROR` > 100%).
- SDF fixture (`tests/fixtures/arm_v1.sdf`) and unit tests in `tests/test_sdf_and_gravity.py`.

## [0.1.0] - 2026-12-17

### Added
- Unified robot IR (`RobotModel`, `Link`, `Geometry`, `Joint`) with zero-ROS parsers for URDF, Xacro (CLI + AST-safe fallback), and MuJoCo MJCF.
- $SE(3)$ forward kinematics, world Center of Mass, Parallel Axis Theorem $3 \times 3$ inertia tensor, workspace reach, and physical regression checks.
- Rich terminal, GitHub-flavored Markdown, and JSON report formatters.
- Headless `1600x900` 3D ghost-diff PNG and SVG renderer (`trimesh` + `matplotlib`).
- Composite GitHub Action (`action.yml`) and `robotdiff.ci` bot posting sticky PR comments with optional orphan-branch image hosting.
