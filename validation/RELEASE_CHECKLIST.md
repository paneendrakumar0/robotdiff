# Release Readiness Checklist (`v1.5.0rc1`)

Branches are maintained independently across three PR tracks (no merges to `main`, release tags, PyPI uploads, or Marketplace publishing without explicit approval):

1. **Core PR #3 (`validation/final-engineering`):** Independent core parsers, kinematics, collision, CLI, MCP, Action, pre-commit, and Core validation baseline.
2. **Model Zoo PR #4 (`feature/model-zoo`):** Offline `500`-robot / `645`-representation registry, `ModelCache` security & storage bounds, license audit, `124`-robot multi-engine validation, Phase 4 parser recovery, and single-commit `645`-run evidence.
3. **Integrated Candidate PR #5 (`integration/v1.5.0rc1-model-zoo`):** Unified package aligning version `1.5.0rc1`, wheel/sdist build verification, installed CLI/Zoo/MCP/Action smoke tests, and 6-job multi-OS CI pass.

---

## Checklist

- [x] **Registry scope locked:** `500` unique physical robots, `645` pinned representations, schema Draft 2020-12 & duplicate checks passing.
- [x] **Phase 1 — Storage & download security:** HTTPS-only + 40-char SHA pinning, `git ls-tree` size/symlink/submodule preflight (`250 MiB` cap), streamed `.tar.gz`/`.zip` decompression bounds, `RLIMIT_FSIZE`, whole-root LRU eviction accounting for metadata/staging headroom (`2971c42`), fail-closed `strict_storage_limit` mode, and `38/38` `test_zoo_cache.py` passing.
- [x] **Phase 2 — Complete licensing:** All `85` flagged robots (`100` representations) audited at description & mesh level; `41` restricted/uncertain models gated (`auto_download_allowed=false`, `redistribution_allowed=false`); `459` clear; zero bundled third-party assets.
- [x] **Phase 3 — Independent numerical verification (`>= 100` robots):** `124` evaluated robots (`100` poses each, `seed=20261228`) across MuJoCo `4.2.0`, Pinocchio `4.1.0`, and Coal `3.0.3`; `111` passed all applicable checks (`57` floating-base `SE(3)`, `109` Coal); tolerances & exceptions documented.
- [x] **Phase 4 — Parser & MJCF recovery:** MJCF mesh/capsule/joint-pivot inertia (`float32`), `insert_block` Xacro forwarding, slice/bool coercion, zero-link Xacro `unsupported` separation (`14`), documented equality/screw/multi-model SDF boundaries, historical baselines preserved.
- [x] **Phase 5 — Full 645 validation:** Bounded single-commit (`2971c42`) run completed (`312` passed, `209` partially supported, `49` unsupported, `15` upstream_invalid, `60` unresolved, `0` crashes; `max cache 12,284.94 MiB <= 12,288 MiB`); `zoo_cross_format_results.json` refreshed (`116` pairs, `15/15` MuJoCo, `15/15` Pinocchio).
- [x] **Phase 7 & 8 — Docs & evidence:** Complete API, CLI, Model Zoo, MCP, GitHub Action, Security, Architecture, Reproducibility, Compatibility, Benchmark Methodology, Paper Outline, Validation Demos, and `CITATION.cff`.
- [ ] **Phase 6 — Integrated packaging, smoke checks, & 6-job CI matrix:** Complete in PR #5 (`integration/v1.5.0rc1-model-zoo`) and re-verify multi-OS CI on PR #4 & PR #5.
- [ ] **External cross-account fork PR security test (Retained Blocker):** Unverified — requires an authorized independent contributor fork PR; documented in [`SECURITY_REPORT.md`](SECURITY_REPORT.md) and [`docs/GITHUB_ACTION.md`](../docs/GITHUB_ACTION.md).
- [ ] **Explicit user authorization required before:** Merging to `main`, creating release tags, uploading wheels/sdists to PyPI, or publishing to GitHub Marketplace.
