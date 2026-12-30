# Release Readiness Checklist (`v1.5.0rc1`)

Development tracks remain independent (no merges to `main`, release tags, PyPI uploads, or Marketplace publishing without explicit approval):

1. **Core PR #3 (`validation/final-engineering`):** Independent core parsers, kinematics, collision, CLI, MCP, Action, pre-commit, and Core validation baseline.
2. **Model Zoo PR #4 (`feature/model-zoo`):** Offline `500`-robot / `645`-representation registry, `ModelCache` security & storage bounds, license audit, `124`-robot multi-engine validation, Phase 4 parser recovery, and single-commit `645`-run evidence.
3. **Integrated Candidate PR #5 (`integration/v1.5.0rc1-model-zoo`):** Unified `1.5.0rc1` candidate merging Core RC1 fixes (`load_bounded_mesh`, AST depth guard, render downsampling) and `robotdiff.zoo`.

---

## Core & Model Zoo Engineering Checklist

- [x] **Core RC1 & OpenUSD / Collision baselines (`validation/final-engineering`, `release/v1.5.0rc1-prep`):** `normalized_final.json` (36/43/1/18/2), articulated `cartpole.usda` / `v1.usda` vs `pxr.UsdPhysics`, Coal `BVH` vs `Convex` STL (`unitree G1`), render RSS reductions (`-79.5%` / `-72.3%`), `THIRD_PARTY_LICENSES.md` (`26` permissive deps, `0` copyleft), hosted Core CI [Run 52252213107](https://github.com/paneendrakumar0/robotdiff/actions/runs/52252213107).
- [x] **Registry scope locked:** `500` unique physical robots, `645` pinned representations, Draft 2020-12 schema & duplicate checks passing.
- [x] **Phase 1 — Storage & download security:** HTTPS-only + 40-char SHA pinning, `git ls-tree` size/symlink/submodule preflight (`250 MiB` cap), streamed `.tar.gz`/`.zip` bounds, `RLIMIT_FSIZE`, whole-root LRU eviction accounting for metadata/staging headroom (`2971c42`), fail-closed `strict_storage_limit` mode, and `38/38` `test_zoo_cache.py` passing.
- [x] **Phase 2 — Complete licensing:** All `85` flagged robots (`100` reps) audited across descriptions, meshes, textures, and OEM terms; `41` restricted/uncertain models gated (`auto_download_allowed=false`, `redistribution_allowed=false`); `459` clear; zero bundled third-party assets.
- [x] **Phase 3 — Independent numerical verification (`>= 100` robots):** `124` evaluated robots (`100` poses each, `seed=20261228`) across MuJoCo `4.2.0`, Pinocchio `4.1.0`, and Coal `3.0.3`; `111` passed all applicable checks (`57` floating-base `SE(3)`, `109` Coal); tolerances & exceptions documented.
- [x] **Phase 4 — Parser & MJCF recovery:** MJCF mesh/capsule/joint-pivot inertia (`float32`), `insert_block` Xacro forwarding, slice/bool coercion, zero-link Xacro `unsupported` separation (`14`), documented equality/screw/multi-model SDF boundaries, historical baselines preserved.
- [x] **Phase 5 — Full 645 validation:** Bounded single-commit (`2971c42`) run completed (`312` passed, `209` partially supported, `49` unsupported, `15` upstream_invalid, `60` unresolved, `0` crashes; `max cache 12,284.94 MiB <= 12,288 MiB`); `zoo_cross_format_results.json` (`594a154`) refreshed (`116` pairs, `15/15` MuJoCo, `15/15` Pinocchio).
- [x] **Phase 7 & 8 — Docs & evidence:** Complete API, CLI, Model Zoo, MCP, GitHub Action, Security, Architecture, Reproducibility, Compatibility, Benchmark Methodology, Paper Outline, Validation Demos, and `CITATION.cff`.
- [x] **Phase 6 — Integrated `1.5.0rc1` packaging & local smoke checks:** Built clean `dist/robotdiff-1.5.0rc1-py3-none-any.whl` (`99c48f9691da951712486b4c225fbca2ae5799b4bce2303bda3ad3a810593f3a`) and `dist/robotdiff-1.5.0rc1.tar.gz` (`4898e8316f80b34eec7b247c81d1315c7c24df426edc1da62e2cf24d93328233`), `twine check` PASSED; verified clean Python 3.11 venv installs (`robotdiff 1.5.0rc1`, `500/645` Zoo index, `0` third-party assets), offline cache miss/fetch/audit (`franka_emika_panda@urdf`), restricted block (`universal_robots_ur5`), JSON/SARIF/impact/PNG/SVG/HTML renders, `robotdiff-mcp` stdio (`audit_robot`), `robotdiff-ci`, `robotdiff-hook`, `pre-commit try-repo`, `ruff check .`, and `181 passed`. Hosted 6-job CI matrix runs on PR #4 and PR #5 upon push.
- [ ] **External cross-account fork PR security test (Retained Blocker):** Unverified — requires an authorized independent contributor fork PR; documented in [`SECURITY_REPORT.md`](SECURITY_REPORT.md) and [`docs/GITHUB_ACTION.md`](../docs/GITHUB_ACTION.md).
- [ ] **Explicit user authorization required before:** Merging to `main`, creating release tags, uploading wheels/sdists to PyPI/TestPyPI, or publishing to GitHub Marketplace.
