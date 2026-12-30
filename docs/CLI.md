# CLI, Analysis & Troubleshooting Reference

`robotdiff` compares two robot descriptions (`robotdiff OLD NEW`), audits a single description (`robotdiff OLD`), manages curated Model Zoo caches (`robotdiff models ...`), and runs corpus benchmarks (`robotdiff benchmark`).

---

## Core Diff & Audit Command

```bash
robotdiff OLD [NEW] [OPTIONS]
```

Inputs `OLD` and optional `NEW` accept:
- Local files (`.urdf`, `.xacro`, `.sdf`, `.xml`/MJCF, `.usda`/`.usd`/`.usdc`)
- Git revision specs (e.g., `HEAD~1:robots/arm.urdf`, `main:arm.xml`)
- Model Zoo identifiers (e.g., `zoo:franka_emika_panda`, `zoo:franka_emika_panda@mjcf`)

Common options:
- `--format, -f [terminal|markdown|json|sarif]`: Output format (`sarif` emits SARIF 2.1.0 with source line numbers; `json` includes `"schema_version": "1.0"`)
- `--output, -o PATH`: Write formatted report text to `PATH`
- `--impact-output PATH`: Write machine-readable engineering impact JSON
- `--config PATH`: Explicit `.robotdiff.yml` budget configuration (auto-discovered by default)
- `--srdf PATH [--srdf NEW.srdf]`: MoveIt `.srdf` path(s) (sibling `.srdf` files auto-detected when present)
- `--pose SPEC` / `--pose-file PATH`: Override joint positions (`"j2=0.6,j3=-0.4"` or JSON/YAML mapping)
- `--xacro-arg NAME=VALUE`: Supply Xacro arguments explicitly (repeatable)
- `--render FILE.png`, `--render-svg FILE.svg`, `--render-html FILE.html`, `--views [iso|quad]`: Render static 3D ghost diffs or standalone Three.js interactive HTML
- `--ee-link NAME`: Target end-effector link for Jacobian and workspace sweep metrics
- `--sweep N`: Deterministic (`seed=42`) Monte Carlo configuration sweep count (`0` disables)
- `--fail-on-regression`: Exit `1` on `Severity.ERROR` regressions or budget breaches
- `--cache-dir PATH`, `--offline`, `--registry PATH`: Configure Model Zoo cache directory, offline resolution, or custom `registry.json`
- `--version, -V`: Print version and exit

Exit codes: `0` = pass (no error-level regression), `1` = regression/policy failure with `--fail-on-regression`, `2` = invalid input, parse failure, or restricted license block.

---

## Analysis & Policy Semantics

- **Topology & Controls:** Normalizes links, joints (`FIXED`, `REVOLUTE`, `CONTINUOUS`, `PRISMATIC`, `FLOATING`, `BALL`, `PLANAR`, `UNIVERSAL`), actuator limits, `<ros2_control>`, ROS 1 `<transmission>`, sensors, and MoveIt SRDF metadata into [`RobotModel`](../src/robotdiff/models.py).
- **Mass, CoM & Inertia:** Aggregates link masses and transforms each link's local $3 \times 3$ inertia tensor about composite CoM via the Parallel Axis Theorem.
- **Kinematics, Jacobian & Gravity Torques:** Evaluates recursive $SE(3)$ FK (supporting fixed roots, 6-DoF `<freejoint>`, and post-motion OpenUSD/MJCF joint pivots), world $6 \times n$ geometric Jacobian at `--ee-link` (Yoshikawa manipulability, condition number, $\sigma_{\min}$), and static gravity loads ($\mathbf{g} = [0, 0, -9.80665]\,\text{m/s}^2$).
- **Analytical GJK Self-Collision:** Evaluates pairwise Euclidean separation across non-adjacent primitives (`Box`, `Sphere`, `Cylinder`, `Capsule`) and mesh convex hulls (`1e-5 m` shrink margin, fallback to visual geometry when collision is omitted). Concave triangle meshes use conservative convex hulls.
- **Seeded Workspace Sweeps (`--sweep N`):** Deterministic uniform sampling (`seed=42`) reporting sampled max reach, bounding box, 3D `ConvexHull` reachable volume, and peak sampled static gravity torques (numerical sample estimates, not global extrema proofs).
- **Policy Budgets (`.robotdiff.yml`):** Gate PRs via `budgets` (`max_mass_delta_kg`, `max_mass_delta_pct`, `max_com_shift_mm`, `max_reach_delta_mm`, `max_gravity_torque_utilization_pct`), `checks.fail_on_new_self_collision`, `checks.ignore_links`, `checks.ignore_collision_pairs`, and named `poses` (see [`.robotdiff.example.yml`](../.robotdiff.example.yml)).

---

## Model Zoo & Benchmark Subcommands

### `robotdiff models list`
```bash
robotdiff models list [--format table|json] [--category CAT] [--ecosystem ECO] [--status STATUS] [--limit N] [--registry PATH]
```

### `robotdiff models search QUERY`
```bash
robotdiff models search QUERY [--category CAT] [--format-type FMT] [--ecosystem ECO] [--status STATUS] [--redistribution-only] [--json] [--limit N] [--registry PATH]
```

### `robotdiff models info MODEL_ID`
```bash
robotdiff models info franka_emika_panda [--json] [--registry PATH]
```

### `robotdiff models fetch MODEL_ID`
```bash
robotdiff models fetch MODEL_ID [--format-type FMT] [--all-formats] [--cache-dir PATH] [--offline] [--verify/--no-verify] [--force] [--max-cache-mb MB] [--accept-restricted-license] [--strict-storage] [--json] [--registry PATH]
```

### `robotdiff models validate [MODEL_IDS...]` / `robotdiff benchmark`
```bash
robotdiff models validate [MODEL_IDS...] [--stage 50|100|...|500] [--all] [--category CAT] [--format-type FMT] [--all-formats] [--cache-dir PATH] [--offline] [--no-render] [--timeout SEC] [--memory-mib MIB] [--max-cache-mb MB] [--output PATH] [--update-registry] [--json] [--registry PATH]
robotdiff benchmark [--stage 50|100|...|500] [--all] [--category CAT] [--format-type FMT] [--all-formats] [--limit N] [--cache-dir PATH] [--offline] [--no-render] [--timeout SEC] [--memory-mib MIB] [--max-cache-mb MB] [--output PATH] [--update-registry] [--json] [--registry PATH]
```
Note: `--memory-mib` enforces POSIX `RLIMIT_AS` in Linux worker subprocesses (`resource` module, unavailable on Windows).

### `robotdiff models cache [status|prune|clear]`
```bash
robotdiff models cache status [--cache-dir PATH] [--json]
robotdiff models cache prune --max-cache-mb 2048 [--cache-dir PATH] [--json]
robotdiff models cache clear [MODEL_ID] [--cache-dir PATH] [--json]
```

---

## Troubleshooting

- **`.dae` (COLLADA) meshes render as placeholder boxes:** Base `robotdiff` keeps runtime dependencies minimal; install `pip install "robotdiff[collada]"` for full `.dae` decoding, or use `uv sync --locked --extra collada` from source.
- **`Automatic download blocked` on Universal Robots or OEM models:** `41` of `500` Model Zoo robots carry restrictive manufacturer terms or uncertain/`NOASSERTION` licenses. Search permissively licensed descriptions via `--redistribution-only` (`robotdiff models info <id>` often finds permissive alternate formats like `@mjcf`), or pass `--accept-restricted-license` only after verifying your usage rights.
- **`RLIMIT_AS` or cache budget errors on large assets:** Export `OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1` before running memory-capped workers (`--memory-mib 4096`), increase `--max-cache-mb` or prune cache slots. Monolithic upstream repos >`250 MiB` intentionally trigger `max_model_bytes` security limits.
- **Unresolved `$(find ...)` ROS packages:** RobotDiff parses `package.xml` / `model.config` by climbing parent directories without ROS installed. Clone missing sibling packages locally, set `ROBOTDIFF_PACKAGE_MAP='{"pkg": "/path/to/pkg"}'`, pass `--xacro-arg name=val`, or use `use_xacro_cli=True` in trusted Python environments with ROS sourced.
- **`Model ... is not cached for offline use`:** Fetch once while online with matching `--cache-dir` before passing `--offline`.
- **`Hard aggregate storage enforcement unavailable` (`--strict-storage`):** Point `ROBOTDIFF_STAGING_DIR` to a sized Linux `tmpfs` mount or enable streamed archive retrieval (`prefer_streamed_archive=True`); Windows/macOS lack unprivileged per-directory hard quota enforcement for multi-file Git checkouts.
- **Single-file audit syntax:** Invoke `robotdiff path/to/robot.urdf` (omitting `NEW`), whereas pre-commit uses `robotdiff-hook audit` and MCP uses `audit_robot`.
