# RobotDiff — PyPI Package Description Draft (`v1.5.0rc1`)

> Drafted cleanly for `pypi.org/project/robotdiff` (reproducible with `README.md` / explicit GitHub raw/permalink URLs).

## RobotDiff

**Zero-ROS semantic, physical, and 3D ghost diffs for URDF, Xacro, MJCF, SDF, and OpenUSD robot descriptions.**

RobotDiff parses robot descriptions in pure Python (no ROS installation required), detects structural, inertial, kinematic, dynamic, self-collision, and `ros2_control` regressions, exports 3D PNG/SVG/Three.js HTML ghost diffs, runs policy budgets in CI (GitHub Actions, SARIF 2.1.0, pre-commit), exposes an MCP stdio server (`robotdiff-mcp`), and ships an offline Model Zoo index (`robotdiff models`).

### Key Capabilities

- **Multi-Format Parsing (`URDF`, `Xacro`, `MJCF`, `SDF`, `OpenUSD`):** Hardened `lxml` parsing, AST-safe pure-Python Xacro expansion (`insert_block`, `load_yaml`, `$(find ...)`, namespaced includes), MuJoCo `<default>` + mesh/capsule inertia + joint pivots, SDF `1.4–1.11` frame transforms, and ASCII `.usda` / `pxr.Usd` physics parsing.
- **Physics & Self-Collision Analysis:** Recursive $SE(3)$ FK, composite CoM & Parallel Axis Theorem inertia tensor, world $6\times n$ Jacobian, static gravity torques, seeded Monte Carlo workspace sweeps, and analytical GJK clearance/collision checks.
- **Curated Offline Model Zoo (`0` bundled third-party assets):** Indexes **500 distinct physical robots** (`645` pinned representations) locally via `robotdiff models list/search/info` and fetches files on demand into a security-hardened, SHA-256-verified LRU cache with explicit license/redistribution gating (`459` clear, `41` opt-in gated via `--accept-restricted-license`).
- **Automation Interfaces:** Composite GitHub Action (`robotdiff-ci`), SARIF 2.1.0 code-scanning output, pre-commit hooks (`robotdiff-hook`), Python API (`robotdiff`, `robotdiff.zoo`), and stdio JSON-RPC 2.0 MCP server (`robotdiff-mcp`).

### Measured Engineering & Validation Scope (`v1.5.0rc1`)

- **Full-Corpus Evaluation (`645` representations / `500` physical robots):** `226` physical robots fully passed and `179` partially supported (`405 / 500` operational; `312` passed + `209` partially supported across `645` descriptions; `49` unsupported including MJCF equality loops, zero-link Xacro macros, and SDF `screw` joints; `15` upstream-invalid; `60` unresolved due to external ROS packages, >`250 MiB` storage caps, timeouts, or symlinks/submodules; `0` crashes).
- **Independent Reference Accuracy:** `124` physical robots evaluated (`100` deterministic poses each) across MuJoCo `4.2.0`, Pinocchio `4.1.0`, and Coal `3.0.3`, with `111` passing all applicable numerical metrics.

### Installation

```bash
pip install robotdiff
# Optional COLLADA (.dae) visual mesh decoding:
pip install "robotdiff[collada]"
```
