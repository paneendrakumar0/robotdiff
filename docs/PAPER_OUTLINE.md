# Research Paper Outline — RobotDiff & the 500-Robot Cross-Format Benchmark

## Working Title
**RobotDiff: Zero-ROS Semantic Differential Analysis, Bounded Model Caching, and 500-Robot Cross-Format Validation**

---

## 1. Motivation & Problem Statement
- Robot description drift across URDF, Xacro, MJCF, SDF, and OpenUSD causes silent kinematic, inertial, collision, and sim-to-real regressions in CI/CD pipelines.
- Existing workflows depend on monolithic ROS workspaces or manual simulator scripting (`gazebo`, `mujoco`, `pinocchio`), leaving PR-level engineering regressions (mass shifts, CoM drift, collision margin changes, SRDF staleness, cross-format divergence) unchecked before merge.
- Evaluating third-party descriptions at corpus scale also exposes supply-chain and legal risks: zip-bombs, symlink escapes, unbounded Git checkouts, unpinned floating refs, and ambiguous upstream CAD/mesh redistribution rights.

## 2. System Design & Unified Intermediate Representation
- **Normalized IR (`RobotModel`):** Links, inertial tensors, joint kinematics (`REVOLUTE`, `CONTINUOUS`, `PRISMATIC`, `FLOATING`, `BALL`, `PLANAR`, `UNIVERSAL`, `FIXED`, explicit rejection/warning of `SCREW`/equality loops), visual/collision geometries, sensors, transmissions, `ros2_control`, and sibling MoveIt SRDF metadata.
- **Zero-ROS Parsing Pipeline:**
  - Hardened `lxml` XML bounds (`16 MiB` default, external entities/DTD disabled).
  - Pure-Python AST-whitelisted Xacro expander (`insert_block`, namespaced `<xacro:include>`, `load_yaml`, math/string helpers) eliminating shell/`eval` risk.
  - MJCF `<compiler>`/`<default>` inheritance engine, `<geom>` mesh/capsule/joint-pivot inertia (`float32` vertex fidelity matching MuJoCo compiler), SDF `1.4–1.11` frame resolver, and ASCII `.usda` / `pxr.Usd` frontend.
- **Analytical Physics & Self-Collision Core:** Recursive $SE(3)$ FK, Parallel Axis Theorem composite inertia, $6 \times n$ geometric Jacobian, Yoshikawa manipulability, static gravity torques, seeded Monte Carlo workspace sweeps, and pure-Python analytical GJK clearance/collision checks.

## 3. Curated Model Zoo & Security Architecture (`robotdiff.zoo`)
- **Offline Metadata Index (`500` physical robots, `645` pinned descriptions):** Draft 2020-12 schema storing zero bundled third-party assets.
- **Transient Storage & Security Controls:** HTTPS-only pinned 40-char Git SHAs, `git ls-tree` two-phase preflight (`max_model_bytes = 250 MiB`), streamed `.tar.gz`/`.zip` byte counters blocking forged zip-bombs synchronously, symlink/submodule/traversal rejection, POSIX `RLIMIT_FSIZE`/`RLIMIT_AS`, whole-root LRU eviction accounting for metadata and active staging headroom, fail-closed `strict_storage_limit` mode, and explicit platform-boundary disclosure (Windows/macOS).
- **Three-Tier Licensing Governance:** Distinction among metadata indexing, user-authorized upstream retrieval, and asset redistribution; representation- and mesh-level audit across all `85` flagged robots leaving `459` redistribution-clear models and gating `41` restricted/uncertain models behind explicit opt-in (`--accept-restricted-license`).

## 4. Independent Numerical & Cross-Format Evaluation
- **Core Baseline (`100` files + `7` extra + `6` Menagerie MuJoCo arms):** Sub-`1e-8` agreement prior to Zoo expansion (`< 3e-14` on analytical 6-DoF arm).
- **Phase 3 Multi-Engine Reference Suite (`124` evaluated physical robots / `165` representations, `100` seeded poses each, `seed=20261228`):**
  - Evaluated across Pinocchio `4.1.0` (`105` URDF/Xacro models), MuJoCo `4.2.0` (`60` MJCF models), and Coal `3.0.3` (`152` clearance/collision sets).
  - **`111` robots** passed every applicable metric (`124` passed at least one engine, **`57`** passed moving 6-DoF floating-base SE(3) checks, **`109`** passed all Coal collision + clearance checks).
  - Clear failure attribution: `google_robot@mjcf` nonplanar OBJ quad (`9.412e-5 kg`), 3 `robotis_turtlebot3_*` unexpanded upstream `${namespace}` tags (`3.349e-8` rotated inertia), and `9` grazing convex-hull boundary pairs within `<= 5.56e-5 m` Coal GJK distance tolerance.
- **Cross-Format Correspondence (`zoo_cross_format_results.json`):** `116` multi-format pairs compared with `0` errors; `15/15` MuJoCo and `15/15` Pinocchio spot checks passed after Phase 4 MJCF mesh-inertia and cache fixes.

## 5. Full-Corpus Validation Results & Engineering Insights
- **Single-Commit 645-Representation Bounded Evaluation (`git_commit: 2971c42`):**
  - `645` representations (`500` unique robots): **`312` passed**, **`209` partially supported** (`521 / 645` working representations across **`405 / 500`** physical robots), **`49` unsupported**, **`15` upstream_invalid**, **`60` unresolved**, `0` unexpected crashes (`failed=0`).
  - Zero-link Xacro macro libraries (`14`) separated cleanly into `unsupported` so helper includes do not inflate pass counts.
  - Bounded resource telemetry: median execution `1.076 s` (`max 11.060 s`), peak RSS `1,715,964 KiB` (`openarm_v1@mjcf`), max cache `12,284.94 MiB` under `12,288 MiB` budget.

## 6. Developer Integration & Open Limitations
- PR review automation (`robotdiff-ci`, SARIF 2.1.0, Three.js interactive HTML diffs), pre-commit hooks, and stdio MCP server (`robotdiff-mcp`).
- Honest open scope boundaries: MJCF closed-loop equality constraints (`29` models), SDF screw joints (`3` PR2 models), multi-model SDF worlds (`3`), external multi-repo ROS packages (`~14` Xacros), oversized `>250 MiB` monoliths (`doosan`, `rubicon`, `elephantrobotics` 120s timeout), Windows/macOS kernel resource-limit gaps, and unverified external cross-account fork PR execution.

---

## 7. Reproducible Figures, Tables & Publication Venue Suitability

- **Tables & Plots:** [`docs/BENCHMARK_TABLES.md`](BENCHMARK_TABLES.md), [`figures/architecture_diagram.svg`](figures/architecture_diagram.svg) (`.png`), [`figures/format_compatibility_645.svg`](figures/format_compatibility_645.svg) (`.png`), [`figures/numerical_validation_124.svg`](figures/numerical_validation_124.svg) (`.png`), and [`validation/NUMERICAL_REPORT_100.md`](../validation/NUMERICAL_REPORT_100.md).
- **Primary Software-Paper Venue Fit — Journal of Open Source Software (JOSS):** Strongest alignment with RobotDiff's contribution and eligibility criteria: OSI-approved MIT license, public source repository, automated test suite, installation/API documentation, and reproducible verification demonstrating clear research utility in robotics CI/CD and sim-to-real auditing without claiming unverified user adoption or novel control theory.
- **Alternative Software Venues — SoftwareX / Journal of Open Research Software (JORS):** Appropriate if foregrounding software architecture, bounded download security (`ModelCache`), and the reproducible `645`-representation / `124`-robot validation methodology in a longer journal format.
- **Robotics Venue Option — IEEE RA-L / ICRA (Software & Benchmarks Framing):** Eligible only if framed around empirical cross-format description discrepancy taxonomy and multi-engine validation results (`116` cross-format pairs, `124` evaluated robots) rather than tool packaging alone; any submission must explicitly state the `226` full / `179` partial corpus coverage and excluded constructs (`equality` loops, `screw` joints, multi-model SDF worlds).

