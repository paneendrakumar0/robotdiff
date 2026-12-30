# RobotDiff Software Architecture

RobotDiff separates **format parsing**, **physical/kinematic evaluation**, **semantic diffing/auditing**, **rendering/integrations**, and **curated Model Zoo curation & caching** into decoupled layers.

## Architectural Layers

![RobotDiff Software Architecture](figures/architecture_diagram.svg)

See also [`figures/architecture_diagram.png`](figures/architecture_diagram.png).

```text
  Inputs (URDF, Xacro, MJCF, SDF, OpenUSD, Git ref:path, zoo:<id>@<fmt>)
       │
       ▼
  ┌─────────────────────────────────────────────────────────────────────┐
  │ 1. Parsing & IR Normalization (robotdiff/parsers/, models.py)      │
  │    urdf_parser | xacro_parser | mjcf_parser | sdf_parser | usd_parser│
  │    -> Unified RobotModel (Links, Joints, Geometries, Controls, SRDF)│
  └─────────────────────────────────────────────────────────────────────┘
       │
       ├──────────────────────┬───────────────────────┐
       ▼                      ▼                       ▼
  ┌─────────────┐      ┌─────────────┐        ┌───────────────────┐
  │ 2. Analysis │      │ 3. Diff &   │        │ 4. Rendering &    │
  │ kinematics  │      │   Policy    │        │   Output Formats  │
  │ analysis    │      │ diff_engine │        │ renderer (PNG/SVG)│
  │ collision   │      │ config/ci   │        │ html_renderer (3D)│
  │ srdf        │      │ impact      │        │ formatters (JSON/ │
  └─────────────┘      └─────────────┘        │   Markdown/SARIF) │
                                              └───────────────────┘
       ▲
       │
  ┌─────────────────────────────────────────────────────────────────────┐
  │ 5. Agent & Curated Zoo Track (mcp_server.py, robotdiff/zoo/)        │
  │    registry.json (500 models/645 reps metadata, zero bundled assets)│
  │    ModelCache (staging isolation, two-phase Git preflight, streaming│
  │    archive caps, symlink/submodule/traversal guards, license gate)  │
  │    cross_format (MuJoCo / Pinocchio / cross-format correspondence)   │
  └─────────────────────────────────────────────────────────────────────┘
```

## Module Responsibilities

### 1. Unified Intermediate Representation (`src/robotdiff/models.py`)
All description formats normalize into `RobotModel` containing:
- `links: dict[str, Link]` (mass, `com_local`, 3x3 `inertia_local_3x3`, `visuals`, `collisions`, `has_inertial`).
- `joints: dict[str, Joint]` (`FIXED`, `REVOLUTE`, `CONTINUOUS`, `PRISMATIC`, `FLOATING`, `BALL`, `PLANAR`, `UNIVERSAL`, `SCREW`, axis, origin, limits, dynamics, `mimic`).
- `sensors`, `transmissions`, `ros2_control_systems`, and `warnings` (`ParseWarning` with severity and source line numbers).

### 2. Zero-ROS Parsers (`src/robotdiff/parsers/`)
- **URDF (`urdf_parser.py`):** Relative and `package://` mesh lookup via directory climbing without requiring ROS environment variables.
- **Xacro (`xacro_parser.py`):** Uses ROS `xacro` CLI when present or falls back to a built-in AST-safe Python evaluator supporting `<xacro:include>` (including `ns="..."` namespaces), macros, `insert_block`, `load_yaml`, `math.*`, string helpers, and `${...}` expressions with XML size/depth limits.
- **MJCF (`mjcf_parser.py`):** Parses `<compiler>` conventions, `<default>` class inheritance chains, `<include>`, analytic and mesh-derived `<geom>` mass/inertia (`inertia="legacy|exact|convex|shell"` with MuJoCo `float32` vertex fidelity), `fromto` capsules, `<joint pos="..."/>` pivot transforms, `<freejoint>`, and equality-constraint warnings.
- **SDF (`sdf_parser.py`):** SDF 1.4–1.11 `<pose relative_to>`, `model://` URI resolution, nested models, and explicit multi-model world rejection (`unsupported_multi_model_world`).
- **OpenUSD (`usd_parser.py`):** Pure-Python ASCII `.usda` physics articulation parser plus optional `pxr.Usd` binary `.usd`/`.usdc` fallback.

### 3. Physics, Geometry, and Semantic Diff (`kinematics.py`, `analysis.py`, `collision.py`, `diff_engine.py`, `impact.py`, `config.py`)
- **`kinematics.py`:** Recursive $SE(3)$ tree FK, world CoM, Parallel Axis Theorem 3x3 composite inertia, visual/mesh bounding reach (with LRU cache for file-backed `trimesh` loads), sensor world poses, and static gravity torques (`g = [0, 0, -9.80665] m/s^2`).
- **`analysis.py`:** World-aligned $6 \times n$ geometric Jacobian, Yoshikawa manipulability, condition number, and seeded Monte Carlo workspace/torque sweep (`ConvexHull` volume).
- **`collision.py`:** Pure-Python analytical GJK pairwise separation distance (`Box`, `Sphere`, `Cylinder`, `Capsule`, and mesh `convex_hull`) with adjacent/fixed-cluster exclusion and a `1e-5 m` shrink margin.
- **`diff_engine.py` & `config.py`:** Structural and physical deltas, audit diagnostics, `.robotdiff.yml` budget enforcement, and regression severity (`INFO`, `WARNING`, `ERROR`).

### 4. Renderers & Ecosystem Adapters (`renderer.py`, `html_renderer.py`, `formatters.py`, `ci.py`, `hooks.py`, `mcp_server.py`)
- Headless `matplotlib` isometric and 2x2 quad ghost-diff PNG/SVG rendering, self-contained Three.js HTML viewer with live joint controls, SARIF 2.1.0 annotations, GitHub Action PR orchestration, pre-commit hooks, and stdio JSON-RPC 2.0 MCP server.

### 5. Curated Model Zoo (`src/robotdiff/zoo/`)
- **`registry.json` & `schema.py`:** Draft 2020-12 JSON Schema metadata for 500 physical robots / 645 representations with zero bundled third-party assets.
- **`cache.py`:** Security-hardened download manager enforcing `https://`/optional-local scheme validation, two-phase `git ls-tree` size preflight, streamed `.tar.gz`/`.zip` byte limits, POSIX `RLIMIT_FSIZE`, isolated staging (`staging_dir`), symlink/submodule/traversal blocking, LRU eviction, pinned SHA-256 verification, and default opt-in gating for restricted-license models (`--accept-restricted-license`).
- **`validator.py` & `cross_format.py`:** Subprocess-isolated verification workers (`RLIMIT_AS` on Linux, timeouts, `zero-link` macro fragment separation) and reference adapters (`verify_against_mujoco`, `verify_against_pinocchio`).
