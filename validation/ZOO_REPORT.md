# RobotDiff Model Zoo Validation Report

> **Historical evidence:** The 645-representation outcome file cites commit
> `2971c4258fce`, before the v1.5.1 candidate. Do not promote these physical
> robot or representation counts to candidate-specific validation results.

Date: 2026-12-30.
This report records the single-commit **Phase 5 bounded 645-representation full-corpus validation**, updated cross-format benchmarks, and preserved historical baselines for the RobotDiff Model Zoo (**500 distinct physical robots**, **645 pinned description representations**).

> **Provenance & Non-Overwriting Policy:** Historical baselines are preserved intact and never merged into a single unattributed run:
> - Core 100-entry + 7-model pre-Zoo baseline: [`REPORT.md`](REPORT.md) (`results.json`, `normalized_recheck.json`, `results_extra.json`)
> - Staged expansion (`100 -> 200 -> 350 -> 500`): [`zoo_stages.json`](zoo_stages.json), [`zoo_curated_results.json`](zoo_curated_results.json), [`zoo_benchmark_results.json`](zoo_benchmark_results.json), [`ZOO_FAILURE_TRIAGE.md`](ZOO_FAILURE_TRIAGE.md)
> - Phase 4 recovery & MJCF mesh inertia verification: [`zoo_phase4_recovery.json`](zoo_phase4_recovery.json), [`zoo_mjcf_mesh_mass_recheck.json`](zoo_mjcf_mesh_mass_recheck.json), [`ZOO_PHASE4_TRIAGE.md`](ZOO_PHASE4_TRIAGE.md)
> - Phase 3 multi-engine numerical validation (`124` robots): [`zoo_numerical_100_results.json`](zoo_numerical_100_results.json), [`NUMERICAL_REPORT_100.md`](NUMERICAL_REPORT_100.md)

---

## 1. Phase 5 Single-Commit 645-Representation Summary

Machine-readable evidence: [`zoo_full_645_results.json`](zoo_full_645_results.json)
Runner: [`scripts/run_zoo_full_645.py`](../scripts/run_zoo_full_645.py)
Evaluated `git_commit`: `2971c4258fcee5438c2e3d87a04e914442e978ed`
Generated UTC: `2026-12-30T06:19:18.427600+00:00`
Elapsed time: `10,252.836 s` (`~2h 51m` across `10` workers, `--timeout 120`, `--memory-mib 4096`, `--max-cache-mb 12288`)

| Aggregate Metric | Count | Notes |
|---|---:|---|
| Unique physical robots | **500** | Exactly 500 (schema & duplicate checks pass) |
| Physical robots `passed` | **226** | All valid checks cleanly passed |
| Physical robots `partially_supported` | **179** | Valid articulated robot parsed, audited, & rendered with warnings |
| Physical robots `unsupported` | **31** | Recognized outside scope (MJCF equality, zero-link macros, SDF screw/multi-model) |
| Physical robots `upstream_invalid` | **10** | Malformed upstream XML/float/missing-body/syntax |
| Physical robots `unresolved` | **54** | Oversized >250 MiB, 120s timeout, symlinks/submodules, external ROS pkgs |
| Representations evaluated | **645** | All 645 pinned entries recorded |
| Representations `passed` | **312** | `312 / 645` (`48.4%`) |
| Representations `partially_supported` | **209** | `521 / 645` (`80.8%`) working robots parsed & rendered |
| Representations `unsupported` | **49** | `29` MJCF equality, `14` zero-link Xacro macros, `3` multi-model SDF, `3` SDF `screw` |
| Representations `upstream_invalid` | **15** | `10` XML/float/syntax/diffuse bugs, `3` empty models, `2` non-finite/cyclic |
| Representations `unresolved` | **60** | `17` timeout, `12` >250 MiB/`max_cache`, `6` submodule/symlink, `25` external/missing Xacro deps |
| Unexpected crashes (`failed`) | **0** | Zero uncaught crashes |

### Per-Format Outcome Matrix (`645` Representations)

| Format | `passed` | `partially_supported` | `unsupported` | `upstream_invalid` | `unresolved` | Total |
|---|---:|---:|---:|---:|---:|---:|
| URDF | 142 | 47 | 0 | 3 | 33 | **225** |
| Xacro | 80 | 139 | 14 | 0 | 26 | **259** |
| MJCF | 74 | 5 | 29 | 1 | 0 | **109** |
| SDF | 16 | 16 | 6 | 10 | 1 | **49** |
| OpenUSD | 0 | 2 | 0 | 1 | 0 | **3** |
| **Total** | **312** | **209** | **49** | **15** | **60** | **645** |

---

## 2. Resource, Security, & Download Telemetry

Every single representation record in [`zoo_full_645_results.json`](zoo_full_645_results.json) captures all 14 operational telemetry fields:

- **Download & Integrity:** `downloaded`: `423`, `cached_reused`: `186`, `blocked_security_or_budget`: `18`, `failed`: `18` (`17` x 120s timeout on `elephantrobotics/mycobot_ros` sparse Git + `1` >250 MiB `rubicon` archive extraction). All **`609`** fetched representations passed SHA-256 verification.
- **Worker Execution Time (`n = 645`):** `min = 0.000 s`, `median = 1.076 s`, `p95 = 4.838 s`, `max = 11.060 s`.
- **Peak Worker RSS (`n = 609` executed parses):** `min = 139,140 KiB`, `median = 156,088 KiB`, `p95 = 791,192 KiB`, **`max = 1,715,964 KiB`** (`openarm_v1@mjcf`). All subprocess workers operated cleanly inside the `4096 MiB` `RLIMIT_AS` bound.
- **Bounded Cache Utilization:** Peak measured cache root size was **`12,881,694,944 bytes` (`12,284.94 MiB`)**, strictly within the `12,288 MiB` ceiling with zero false eviction failures after commit `2971c42`.
- **Licensing Distribution:** **`459`** redistribution-clear physical robots and **`41`** restricted/uncertain models (`auto_download_allowed: false`, bypassed only in benchmark evaluation with explicit `allow_restricted_downloads_in_benchmark: true`, never on default CLI runs). See [`ZOO_LICENSE_REVIEW.md`](ZOO_LICENSE_REVIEW.md).

---

## 3. Cross-Format & Reference Spot Benchmarks

Machine-readable evidence: [`zoo_cross_format_results.json`](zoo_cross_format_results.json)
Evaluated `git_commit`: `594a154381b4ebe8f8f4d05d7f0cba98b60ae171` (`2026-12-30T09:36:33.445970+00:00`)

- **Cross-Format Correspondence:** **`116`** multi-format pairs compared with **`0` errors**.
- **MuJoCo Spot Reference:** **`15 / 15` passed** (improved from historical pre-Phase-4 `10 / 15` on `2026-12-27` after fixing MJCF mesh/capsule inertia, `float32` vertex fidelity, and `<joint pos>` pivots).
- **Pinocchio Spot Reference:** **`15 / 15` passed**.
- **Expanded Multi-Engine Validation:** See [`NUMERICAL_REPORT_100.md`](NUMERICAL_REPORT_100.md) (**124 distinct physical robots** evaluated across MuJoCo `4.2.0`, Pinocchio `4.1.0`, and Coal `3.0.3`, with `111` passing all applicable checks).
