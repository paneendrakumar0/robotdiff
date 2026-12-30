# RobotDiff v1.5.0 Release Notes (Candidate `v1.5.0rc1`)

> **Status:** Conditional release candidate `v1.5.0rc1` awaiting explicit owner authorization for PR merges, release tagging, PyPI/TestPyPI publishing, and GitHub Marketplace updates.

---

## Highlights

- **Curated Offline Model Zoo (`robotdiff models`, `robotdiff.zoo`):**
  - Indexes **500 distinct physical robots** and **645 pinned descriptions** (URDF, Xacro, MJCF, SDF, OpenUSD) validated against Draft 2020-12 JSON Schema, bundling **zero** third-party meshes/CAD files in wheels or sdists.
  - Adds `robotdiff models list|search|info|fetch|cache|validate`, `zoo:<id>@<format>` direct resolution in `robotdiff diff`, `--offline`, and cross-format correspondence (`compare_cached_representations`).
- **Hardened Security & Transient Storage Enforcement (`ModelCache`, `_xml_utils.py`, `ci.py`):**
  - HTTPS-only remotes, 40-char SHA-1 Git pinning, SHA-256 verification, two-phase `git ls-tree` size/symlink/submodule preflight (`250 MiB` cap), streamed `.tar.gz`/`.zip` byte limits, POSIX `RLIMIT_FSIZE`, whole-root LRU eviction accounting for `index.json`/staging overhead, compact Windows-safe cache slugs, and fail-closed `strict_storage_limit`.
  - Fork-hardened GitHub Actions (`use_xacro_cli` disabled on fork PRs, orphan branch/write skipping, read-only `GITHUB_TOKEN`, path/command sanitization); live cross-account fork execution remains explicitly unverified pending an independent second GitHub account.
- **Asset-Level Licensing Governance (`validation/ZOO_LICENSE_REVIEW.md`):**
  - All `85` flagged physical robots (`100` representations) audited across descriptions, visual meshes, collision meshes, textures, and OEM terms; **`41` restricted/uncertain models** are blocked from automatic retrieval by default (`--accept-restricted-license` opt-in), leaving **`459` redistribution-clear models**.
- **Parser & Kinematics Advances:**
  - MJCF mesh/capsule/joint-pivot inertia (`float32` vertex fidelity matching MuJoCo `4.2.0`), Xacro AST `insert_block` forwarding, slicing/boolean coercion, file-backed `trimesh` LRU caching backed by `load_bounded_mesh`, OpenUSD `child_origin_xyz`/`rpy` & closed-loop detection, and graceful fallback when optional `.dae` codecs (`pycollada`) are absent (`pip install "robotdiff[collada]"` optional extra).
- **Verified Numerical & Full-Corpus Coverage:**
  - **Independent reference verification:** `124` evaluated physical robots (`100` poses each, `seed=20261228`) across MuJoCo `4.2.0`, Pinocchio `4.1.0`, and Coal `3.0.3`, with **`111` passing all applicable metrics** (`57` moving floating-base $SE(3)$, `109` Coal clearance + collision).
  - **Bounded full-corpus run (`2971c42`):** Across all `645` representations (`500` unique physical robots), **`312` passed** and **`209` partially supported** (`226` fully passed + `179` partially supported = `405 / 500` operational physical robots; `49` unsupported, `15` upstream_invalid, `60` unresolved, `0` crashes). Cross-format evaluation (`594a154`) verified **`116` multi-format pairs** with `0` errors (`15/15` MuJoCo, `15/15` Pinocchio).

---

## Installation Examples

```bash
# Core CLI, headless renderer, Interactive HTML, MCP server, & offline Model Zoo index
pip install robotdiff

# With optional COLLADA (.dae) visual mesh decoding
pip install "robotdiff[collada]"

# Using uv
uv tool install robotdiff
```

---

## Known Limitations & Scope Boundaries

- RobotDiff does **not** achieve universal compatibility across all 500 cataloged robots: `226` fully pass and `179` are partially supported, while MJCF closed-loop `<equality>` (`29`), zero-link Xacro helper macros (`14`), SDF `screw` joints (`3` PR2), multi-model SDF worlds (`3`), external multi-repo ROS packages (`~13`), oversized `>250 MiB` / timeout monoliths (`doosan`, `rubicon`, `elephantrobotics`), and binary USD simulation features remain outside scope (`validation/COMPATIBILITY.md`).
- Live execution of a cross-account external fork PR remains **unverified / blocked** pending an independent second GitHub account (`docs/GITHUB_ACTION.md`).

---

## Recommended Merge Sequence (When Authorized)

1. Verify CI green on PR #3 (`validation/final-engineering`), PR #4 (`feature/model-zoo`), and PR #5 (`integration/v1.5.0rc1-model-zoo`).
2. Merge **PR #3 (`validation/final-engineering`) -> `main`**.
3. Retarget **PR #5 (`integration/v1.5.0rc1-model-zoo`)** base to `main` (`0` conflicts confirmed via `git merge-tree`) and merge **PR #5 -> `main`**.
4. Close **PR #4 (`feature/model-zoo`)** as superseded by PR #5 (all PR #4 commits up to `a3d26e1` are merged ancestors of PR #5).
5. Tag and publish only after clean `main` CI verification and final checksum check.
