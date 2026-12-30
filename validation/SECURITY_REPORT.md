# Security Evaluation Report (Core + Model Zoo Phases 1 & 2)

Updated: 2026-12-30. Covers input parser hardening, MCP framing/argument bounds, render downsampling, Model Zoo download & transient storage enforcement (`ModelCache`), asset-level license gating, and GitHub Action fork trust boundaries. (Records measured tests; not a formal security certification.)

---

## 1. Core Parser, Rendering, & MCP Safeguards

- **XML parsing (`_xml_utils.py`):** Disables external entity resolution, DTD loading, external network access, and unrestricted-depth libxml mode; caps input bytes (`16 MiB`, `ROBOTDIFF_MAX_XML_BYTES`), nesting depth (`256`, `ROBOTDIFF_MAX_XML_DEPTH`), and element count (`500,000`, `ROBOTDIFF_MAX_XML_ELEMENTS`).
- **URI & path confinement (`_xml_utils.py`, `git_refs.py`, `xacro_parser.py`):** Blocks remote schemes (`http(s)://`, `ftp://`, `data:`) and remote/UNC `file://` hosts inside robot descriptions; confines `package://`/`model://`/`<xacro:include>`/`xacro.load_yaml` and git `materialize_snapshot` outputs inside workspace roots without `..` or symlink escapes.
- **Mesh loading (`_xml_utils.py`, `kinematics.py`):** `load_bounded_mesh` (combined with `_load_cached_mesh` LRU caching) caps file size (`64 MiB`), inspects binary STL 84-byte triangle headers pre-decode, caps faces (`2,000,000`) / vertices (`1,000,000`), and rejects non-finite vertices.
- **Pure-Python Xacro (`xacro_parser.py`):** AST evaluator whitelist (`no eval()`), macro depth (`64`), include depth (`32`), expanded elements (`100,000`), expression length (`4,096`), AST depth (`64`), sequence replication (`100,000`), and exponentiation magnitude bounds.
- **OpenUSD (`usd_parser.py`):** Bounds input (`16 MiB`, `ROBOTDIFF_MAX_USD_BYTES`), tokens (`2,000,000`), brace depth (`128`), mesh vertex/face counts, and non-finite transforms/masses.
- **MCP stdio (`mcp_server.py`):** Bounds framed & NDJSON messages (`16 MiB`, `ROBOTDIFF_MCP_MAX_MESSAGE_BYTES`), validates `Content-Length`, rejects boolean IDs/samples, caps strings (`4,096`), batches (`64`), `sweep_samples` (`10,000`), and blocks `..` output paths.
- **Render downsampling (`renderer.py`):** Strided per-mesh (`6,000`) and scene (`48,000`) triangle limits plus `fig.clear()` / `plt.close(fig)`, measured on Linux subprocesses:
  - Apptronik Apollo peak RSS dropped `1,256,940 -> 258,172 KiB` (`-79.5%`, `-998,768 KiB`)
  - Fourier N1 peak RSS dropped `1,067,928 -> 295,740 KiB` (`-72.3%`, `-772,188 KiB`)
- **Core security regressions:** Covered by `tests/test_security_and_action.py`, `tests/test_xml_safety.py`, and Hypothesis suites across five formats.

---

## 2. Model Zoo Transient Storage & Download Enforcement ([`cache.py`](../src/robotdiff/zoo/cache.py))

Offline regression coverage in [`tests/test_zoo_cache.py`](../tests/test_zoo_cache.py) (**38 tests** passing after commit `2971c42`) plus the **645-representation corpus benchmark** ([`zoo_full_645_results.json`](zoo_full_645_results.json)) verify:

| Attack Vector / Control | Enforcement Mechanism | Verified Behavior & Evidence |
|---|---|---|
| **Unsafe remote protocols / refs** | `_validate_remote_url`, `-c protocol.allow=never`, `-c protocol.https.allow=always`, `^[0-9a-f]{40}$` SHA pinning | Rejects non-`https://`, SSH, ext, leading-dash git options, and non-40-char floating refs (`file://` requires explicit `allow_local_remotes=True` in tests). |
| **Oversized Git checkouts** | Two-phase `--filter=blob:none` + `git ls-tree -r -l` size sum (`max_model_bytes = 250 MiB`) BEFORE blob materialization | Blocked `doosan_robots` (`373,491,089` B) and oversized `280,907,410` B repos pre-checkout in live corpus run + `1 MiB` local cap tests. |
| **Compressed archive bombs** | `_HashingLimitedStream` during HTTP read + incremental byte counter inside `_safe_extract_zip` & `_safe_extract_tar_gz` | Rejects forged `ZipFile.infolist` headers and gzip inflation past `max_bytes` synchronously (`100 B` / `128 KiB` test cases, live `rubicon@sdf` >`250 MiB` archive rejection). |
| **Path traversal & symlink / submodule escapes** | `-c core.symlinks=false`, `-c submodule.recurse=false`, `git ls-tree` `160000`/`120000` check, `_audit_tree_no_symlinks` | Blocked `2` submodules (`cmake`, `pal_talos`) and `3` tree symlinks (`quadruped12wrapper.py`, `nextage`) in corpus run, plus `../../evil.txt`, ZIP `0o120777`, and tar `SYMTYPE` offline. |
| **Interrupted downloads & disk exhaustion** | Atomic `.staging` swap + unconditional cleanup, `_cleanup_interrupted_downloads`, `_check_disk_headroom`, `.transaction.lock` | Partial temps purged on interrupt/SHA mismatch; `min_free_mb=64` preflight blocks low-disk fetches; concurrent second writer rejects cleanly at timeout `0`. |
| **Aggregate cache & metadata exhaustion** | Whole-root `_dir_size_bytes(self.root)` LRU pruning (`_prune_unlocked`) reserving staging & `index.json` headroom + re-prune after metadata writes | Verified at `1 MiB` boundary (`test_prune_accounts_for_index_metadata_overhead`, `2971c42`) and across all **645** reps (`max_observed_cache_bytes = 12,881,694,944` = `12,284.94 MiB <= 12,288 MiB`). |
| **Linux single-file / worker memory caps** | POSIX `RLIMIT_FSIZE` on `git` + worker `RLIMIT_AS` (`4096 MiB`) with `120 s` timeout | Peak Zoo RSS `1,715,964 KiB` (`openarm_v1@mjcf`); `17` `elephantrobotics` stalls terminated cleanly at `120 s`. |
| **Strict storage enforcement** | `strict_storage_limit=True` (`ROBOTDIFF_STRICT_STORAGE=1`) | Fails closed on unbounded multi-file Git filesystems without `ROBOTDIFF_STAGING_DIR` bounded mount or `prefer_streamed_archive=True`. |

---

## 3. Platform-Specific Resource & Licensing Boundaries

- **Linux:** Full `RLIMIT_AS`, `RLIMIT_FSIZE`, and `os.wait4` (`ru_maxrss`); multi-file hard storage limits use size-bounded `tmpfs` (`ROBOTDIFF_STAGING_DIR`) or streamed `.tar.gz`/`.zip`.
- **macOS / Windows:** Windows lacks POSIX `resource` (`RLIMIT_AS`/`RLIMIT_FSIZE` unavailable); recent macOS ignores `RLIMIT_AS`; `strict_storage_limit=True` fails closed instead of relying on periodic polling.
- **Asset Licensing & Redistribution (`ZOO_LICENSE_REVIEW.md`):** Audited all `85` flagged physical robots (`100` reps); `44` cleared (`50` reps), **`41` restricted/uncertain models** (`50` reps: `21` OEM CAD/graphical terms, `6` NC/ND, `15` uncertain/mixed OEM) stay gated (`auto_download_allowed = false`, `redistribution_allowed = false`), leaving `459` redistribution-clear models and `0` third-party assets inside wheels/sdists.
- **External Fork PR Gate:** `use_xacro_cli`, orphan asset pushes, and token writes remain disabled on forks by `ci.py`/workflow guards (`contents: read` / `head.repo.full_name == repository`, verified locally by `test_workflows_declare_least_privilege_and_avoid_pull_request_target` and `test_ci_fork_pr_skips_writes_disables_xacro_cli_and_writes_sarif` and verified live on cross-account external fork [PR #8](https://github.com/paneendrakumar0/robotdiff/pull/8): positive run [52784924246](https://github.com/paneendrakumar0/robotdiff/actions/runs/52784924246) ran with `Contents: read`, skipped orphan push/PR comment HTTP 403, and uploaded `robotdiff-report` (`120,650` B); negative run [52785969972](https://github.com/paneendrakumar0/robotdiff/actions/runs/52785969972) disabled `use_xacro_cli` and failed closed with exit code `2` on out-of-workspace `xacro.load_yaml`). Exact reproduction steps are documented in [`docs/GITHUB_ACTION.md`](../docs/GITHUB_ACTION.md).
