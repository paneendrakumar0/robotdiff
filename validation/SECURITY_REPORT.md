# Security Evaluation Report (Phases 1 & 2)

Date: 2026-12-30.
Scope: XML/Xacro parsing isolation, Model Zoo download and bounded transient storage (`ModelCache`), asset-level license gating, and GitHub Action PR trust boundaries.

---

## 1. Attack Surface Controls & Measured Verification

Offline regression coverage in [`tests/test_zoo_cache.py`](../tests/test_zoo_cache.py) (**38 tests** passing after commit `2971c42`) plus [`tests/test_xml_safety.py`](../tests/test_xml_safety.py) and live **645-representation corpus enforcement** verify the following controls:

| Attack Vector / Control | Enforcement Mechanism | Verified Behavior & Evidence |
|---|---|---|
| **Unsafe remote protocols / refs** | `ModelCache._validate_remote_url`, `-c protocol.allow=never`, `-c protocol.https.allow=always`, `^[0-9a-f]{40}$` SHA pinning | Rejects non-`https://`, SSH, ext, leading-dash git options, and non-40-char floating branches/tags (`file://` allowed only via explicit `allow_local_remotes=True` in tests). |
| **Oversized Git checkouts** | Two-phase `--filter=blob:none` + `git ls-tree -r -l` size sum (`max_model_bytes = 250 MiB`) BEFORE blob materialization | Blocked `doosan_robots` (`373,491,089` B) and oversized `280,907,410` B repos cleanly before cache installation in [`zoo_full_645_results.json`](zoo_full_645_results.json) and in `test_fetch_rejects_oversized_checkout_and_cleans_interrupted_temp` (`> 1 MiB` local limit). |
| **Compressed archive expansion (Zip-bombs / forged headers)** | `_HashingLimitedStream` during HTTP read + incremental byte counter inside `_safe_extract_zip` & `_safe_extract_tar_gz` | Rejects forged `ZipFile.infolist` headers and gzip inflation past `max_bytes` synchronously (`test_zip_slip_and_symlink_rejection_and_lru_prune`, `100 B` / `128 KiB` limits, and live `rubicon@sdf` >`250 MiB` archive rejection). |
| **Path traversal & symlink / submodule escapes** | `-c core.symlinks=false`, `-c submodule.recurse=false`, `git ls-tree` `160000`/`120000` check, `_audit_tree_no_symlinks`, `_safe_extract_*` | Blocked `2` Git submodules (`cmake`, `pal_talos`) and `3` tree symlinks (`quadruped12wrapper.py`, `nextage`) in corpus run, plus `../../evil.txt`, ZIP symlinks (`0o120777`), and tar `SYMTYPE` escapes offline. |
| **Interrupted downloads & disk exhaustion** | Atomic `.staging` swap + unconditional cleanup, `_cleanup_interrupted_downloads`, `_check_disk_headroom`, cross-process `.transaction.lock` | Partial HTTP/Git temp dirs removed cleanly on interrupt/SHA mismatch; `min_free_mb=64` preflight aborts before disk write when space is exhausted; concurrent second writer rejects cleanly on timeout `0`. |
| **Aggregate cache & metadata exhaustion** | Whole-root `_dir_size_bytes(self.root)` LRU pruning (`_prune_unlocked`) reserving staging & `index.json` headroom + re-prune after metadata writes | Verified at `1 MiB` tight boundary (`test_prune_accounts_for_index_metadata_overhead`, `2971c42`) and across all **645** representations (`max_observed_cache_bytes = 12,881,694,944` = `12,284.94 MiB <= 12,288 MiB`). |
| **Linux single-file / worker memory caps** | `RLIMIT_FSIZE` on POSIX `git` subprocesses + worker `RLIMIT_AS` (`4096 MiB`) with `120 s` timeout | Peak Linux worker RSS measured at `1,715,964 KiB` (`openarm_v1@mjcf`); `17` `elephantrobotics` stalls terminated cleanly at `120 s` Git/worker timeout without leaking cache state. |
| **Strict storage enforcement** | `strict_storage_limit=True` (`ROBOTDIFF_STRICT_STORAGE=1`) | Fails closed with `RobotDiffError` when Git multi-file staging resides on an unbounded filesystem without `ROBOTDIFF_STAGING_DIR` size-bounded mount or `prefer_streamed_archive=True` (`streamed_tar_gz_byte_counter` path verified under `strict_storage_limit=True`). |
| **XML/Xacro evaluation** | Hardened `lxml` (`resolve_entities=False`, `load_dtd=False`, `no_network=True`, `huge_tree=False`, `16 MiB` limit) + AST whitelist Xacro evaluator | No `eval()` or external network DTD resolution; recursion/include depth bounded. |

---

## 2. Platform-Specific Resource Limitations

Hard OS-level transient storage enforcement varies by host kernel:

- **Linux (Primary Verified Platform):** Full `RLIMIT_AS`, `RLIMIT_FSIZE`, and `os.wait4` (`ru_maxrss` KiB) work cleanly. Strict multi-file Git transient storage requires either mounting a bounded tmpfs (`ROBOTDIFF_STAGING_DIR`, e.g., `/dev/shm` or dedicated `mount -t tmpfs -o size=...`) or enabling `prefer_streamed_archive=True`.
- **macOS:** Recent macOS kernels do not enforce `RLIMIT_AS` (`memory_mib`), and per-process transient multi-file quota enforcement without a size-bounded disk image relies on streamed `.tar.gz`/`.zip` paths or fail-closed `strict_storage_limit`.
- **Windows:** Python's POSIX `resource` module (`RLIMIT_AS`, `RLIMIT_FSIZE`, `os.wait4`) is unavailable; preflight `git ls-tree` size checks and Python streamed archive counters enforce logical limits, while kernel filesystem quotas remain out of scope of an unprivileged CLI process (`strict_storage_limit=True` intentionally fails closed rather than claiming OS enforcement).

---

## 3. Asset Licensing & Redistribution Boundary ([`ZOO_LICENSE_REVIEW.md`](ZOO_LICENSE_REVIEW.md))

- Out of **500 physical robots**, **`85` flagged robots (`100` representations)** underwent representation-, visual-mesh-, collision-mesh-, texture-, and OEM-terms review.
- **`44` robots** (`50` representations) cleared after pinned license inspection; **`41` restricted/uncertain robots** (`50` representations — `21` restrictive manufacturer graphical/CAD terms such as UR/KHI, `6` NC/ND, `15` uncertain/missing/mixed OEM provenance) remain gated behind **`auto_download_allowed = false, redistribution_allowed = false`** (`459` redistribution-clear models total).
- Zero third-party URDF/MJCF/mesh files are shipped in `robotdiff` wheels or sdists.

---

## 4. Open Blocker — External Cross-Account GitHub Fork PR Test

- [`action.yml`](../action.yml) and [`docs/GITHUB_ACTION.md`](../docs/GITHUB_ACTION.md) require `pull_request` (never `pull_request_target`) and gate write permissions (`pull-requests: write`, `security-events: write`, `contents: write`) behind `github.event.pull_request.head.repo.full_name == github.repository`.
- **Honest Unverified Blocker:** End-to-end execution from an authorized external independent contributor's cross-account fork PR has **not** been executed because no independent second GitHub account is available during release preparation. Same-repository workflow execution remains verified via Draft PR #2 ([`GITHUB_INTEGRATION.md`](GITHUB_INTEGRATION.md)); external fork write-token denial relies on documented workflow conditions until exercised with an authorized external fork contributor.
