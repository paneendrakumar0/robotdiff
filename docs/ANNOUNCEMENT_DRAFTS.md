# Community & Social Announcement Drafts (`RobotDiff v1.5.0`)

> **Draft only — do not publish until `v1.5.0` is authorized, tagged, and released.**

---

## 1. LinkedIn Announcement Draft

Most robotics CI pipelines lint Python and C++, yet let silent regressions slip through robot descriptions—mass changes, Center-of-Mass shifts, self-collisions, broken `ros2_control` joints, and sim-to-real divergence across URDF, Xacro, MJCF, SDF, and OpenUSD.

That's why I built **RobotDiff (`v1.5.0`)**: a zero-ROS semantic diff, physical audit, 3D ghost-diff renderer, CI GitHub Action, and MCP server (`pip install robotdiff`).

What `v1.5.0` adds alongside the core engine:
- **Curated Offline Model Zoo index (`500` physical robots / `645` pinned descriptions):** Search metadata offline without bundling third-party assets; fetch on demand with SHA-256 verification, 250 MiB preflight caps, streamed archive bounds, and explicit asset-level licensing gates (`459` redistribution-clear, `41` restricted/uncertain models blocked unless explicitly opted in).
- **Independent Multi-Engine Verification:** Evaluated **`124` robots** (`100` configurations each) against **MuJoCo 4.2.0**, **Pinocchio 4.1.0**, and **Coal 3.0.3** (`111` passing all applicable numerical checks, plus `116` cross-format pairs).
- **Full-Corpus Evaluation (`2971c42`):** Across all `645` pinned representations (`500` physical robots), **`226` robots passed cleanly and `179` are partially supported** (`405/500` operational, zero unexpected crashes), while MJCF closed-loop equality constraints (`29`), zero-link Xacro helper macros (`14`), SDF screw joints (`3`), external ROS packages, and upstream source defects stay explicitly flagged rather than silently mis-computed.
- **Built for Engineering Teams & AI Agents:** Headless PNG/SVG & interactive Three.js HTML ghost diffs, SARIF 2.1.0 Code Scanning, pre-commit hooks, and a zero-extra-dependency stdio MCP server (`robotdiff-mcp`).

Repository & documentation: `https://github.com/paneendrakumar0/robotdiff` (MIT License)

#Robotics #ROS2 #MuJoCo #URDF #Sim2Real #OpenSource #RoboticsEngineering #CI

---

## 2. Robotics Community Announcement Draft (ROS Discourse / Gazebo / Open-Source Robotics)

**Title:** RobotDiff v1.5.0: Zero-ROS Semantic/Physical Diffs for URDF, Xacro, MJCF, SDF & OpenUSD (with 500-Robot Validation Evidence)

Hi everyone,

Sharing **RobotDiff `v1.5.0`** (`MIT`), a standalone Python CLI, GitHub Action, pre-commit hook, and stdio MCP tool for reviewing changes across URDF, Xacro, MJCF, SDF, OpenUSD (`.usda`/optional `pxr`), and sibling MoveIt SRDF files without requiring a sourced ROS environment.

### What It Checks on Every Change
- **Structural & Control Diffs:** Links, joints, limits, `<ros2_control>` interfaces, ROS 1 `<transmission>`, sensors, and stale SRDF links/groups/disabled collision pairs.
- **Kinematics, Dynamics & Collision:** Recursive $SE(3)$ FK, composite CoM & inertia tensor, $6\times n$ world Jacobian, static gravity torques, seeded Monte Carlo workspace sweeps, and analytical GJK separation distance / self-collision pairs.
- **Cross-Format & Visual Review:** Headless PNG/SVG ghost diffs, interactive standalone Three.js HTML diffs (`--render-html`), JSON, Markdown, and SARIF 2.1.0 annotations.
- **Offline Model Zoo (`robotdiff models`)**: Bundles metadata only (`0` third-party CAD files in wheels) across **500 distinct physical robots / 645 pinned representations**, with SHA-256 verification, bounded transient storage, and per-asset license gating (`41` restricted/uncertain entries gated by default).

### Honest Validation Numbers (No Cherry-Picking)
- **Full-Corpus (`645` representations / `500` robots, bounded single commit `2971c42`):** `226` robots passed + `179` partially supported (`312` passed + `209` partial across descriptions, `0` crashes). Open limitations remain explicitly surfaced: MJCF `<equality>` loops (`29`), zero-link Xacro macro libraries (`14`), SDF `screw` joints (`3` PR2), multi-model SDF worlds (`3`), external uninstalled multi-repo ROS packages (`~13`), oversized `>250 MiB` repos, and binary USD features outside tested trees.
- **Reference Comparison:** `124` robots (`100` poses each) checked against Pinocchio `4.1.0`, MuJoCo `4.2.0`, and Coal `3.0.3` (`111` passed all applicable metrics; full exceptions & CSV/JSON evidence included in `validation/`).

Try locally: `pip install robotdiff` (or `pip install "robotdiff[collada]"` for `.dae` visual meshes). Feedback and Model Zoo corrections via PRs are very welcome!
