# RobotDiff Security Architecture and Threat Model

This document summarizes the security controls, resource ceilings, and platform boundaries implemented in RobotDiff core and `robotdiff.zoo`.

## 1. XML & Expression Parsing Safeguards

- **XML Entity & External Resource Protection:** All XML parsers (`urdf_parser`, `xacro_parser`, `mjcf_parser`, `sdf_parser`, `srdf`) use hardened `lxml` parser settings disabling external entity resolution (`resolve_entities=False`), DTD loading (`load_dtd=False`), network fetches (`no_network=True`), and `huge_tree`.
- **Pre-Parse Size Budget:** XML input files are checked against a 16 MiB default cap before parsing (`ROBOTDIFF_MAX_XML_BYTES` overrides for trusted inputs).
- **Safe Xacro Evaluation:** When ROS `xacro` CLI is unavailable or bypassed, [`xacro_parser.py`](../src/robotdiff/parsers/xacro_parser.py) evaluates `${...}` expressions with an AST whitelist allowing numeric/boolean arithmetic, `math.*`, whitelisted string methods, and recursive `<xacro:include>` cycle/depth guards—without `eval()` or arbitrary imports.
- **Mesh/Asset Path Containment:** Local/Model Zoo mesh paths and archive extractions reject `..` traversal, Windows drive escapes, and symlink escapes via `validate_safe_relative_path`.

## 2. Model Zoo Storage, Protocol, and Archive Enforcement ([`cache.py`](../src/robotdiff/zoo/cache.py))

| Mechanism | Guarantee and Scope |
|---|---|
| **Remote URL policy** | Only `https://` remotes are permitted by default (`protocol.allow=never`, `protocol.https.allow=always`). `file://` and custom Git/SSH/ext protocols are rejected unless `allow_local_remotes=True` is explicitly set in Python tests. |
| **Pinned immutability** | All `git` representations require a 40-character SHA-1 revision (`^[0-9a-f]{40}$`), verified after checkout via `git rev-parse HEAD` and entry-file SHA-256 verification. |
| **Git protocol flags** | Invokes `git` with `-c core.symlinks=false`, `-c submodule.recurse=false`, `-c transfer.fsckObjects=true`, `-c fetch.fsckObjects=true`, `-c fetch.unpackLimit=1`. |
| **Two-phase preflight (Git)** | Fetches commit tree objects without blobs (`--filter=blob:none` fallback to bounded shallow fetch), inspects `git ls-tree -r -l` before writing working files, rejects submodules (`160000`) and symlinks (`120000`), and enforces `max_model_bytes` (default `250 MiB`) BEFORE blob materialization whenever blob sizes are reported cleanly by Git. |
| **Streamed `.tar.gz` / `.zip` bounds** | Fuel ZIPs, HTTP downloads, and GitHub `tar.gz` archives (`prefer_streamed_archive=True`) wrap HTTP response streams in `_HashingLimitedStream` counting compressed bytes during read AND enforcing `max_bytes` uncompressed per-chunk inside `_safe_extract_tar_gz` and `_safe_extract_zip` (blocking zip-bombs, symlinks, hardlinks, device nodes, and path traversal). |
| **Linux `RLIMIT_FSIZE`** | Subprocess `git` invocations on POSIX attach a pre-exec `RLIMIT_FSIZE` single-file size ceiling alongside timeout killing (`default 180s`). |
| **Atomic staging isolation** | Temporary checkouts and extractions run inside `staging_root` (`ROBOTDIFF_STAGING_DIR` or `<cache>/.staging`), reserving space across cache slots under an advisory cross-process file lock (`.transaction.lock`) and cleaning up temporary directories unconditionally on failure or interruption. |
| **Strict storage mode** | When `strict_storage_limit=True` is enabled for Git multi-file checkouts on a filesystem larger than the storage budget without bounded staging or streamed archives, `ModelCache` **fails closed** with `RobotDiffError` rather than falling back to polling alone. |
| **LRU eviction** | Cache-wide disk footprint defaults to `4096 MiB` (`ROBOTDIFF_MAX_CACHE_MB`), evicting least-recently-used complete cache slots (`_prune_unlocked`) outside active transaction preservation sets. |

## 3. Subprocess Worker & Platform Limitations

- **Linux memory ceiling:** Isolated validation workers enforce `RLIMIT_AS` (`--memory-mib`) via POSIX `resource.setrlimit`. This bounds virtual address space (`OPENBLAS_NUM_THREADS=1` recommended inside workers so BLAS thread stacks do not exhaust `RLIMIT_AS`).
- **Windows / macOS limitations:** Windows lacks `RLIMIT_AS` / `RLIMIT_FSIZE` / `os.wait4` (`resource` module unavailable); macOS reports `ru_maxrss` in bytes and ignores `RLIMIT_AS` enforcement in newer kernels. Hard multi-file filesystem quotas remain dependent on mounting a size-bounded staging volume (`ROBOTDIFF_STAGING_DIR`, e.g., Linux `tmpfs -o size=...`) or using `prefer_streamed_archive=True`.
- **Untrusted repositories:** RobotDiff parses XML/meshes safely without invoking ROS launch files or Python scripts inside downloaded repos, but downstream third-party libraries (such as external optional backends) should still be treated according to their own security advisories.

## 4. License and Redistribution Gating

- **Metadata vs Redistribution:** Registry metadata (`registry.json`) indexes upstream repositories without bundling third-party URDF/MJCF/meshes in `robotdiff` wheels or source distributions.
- **Default Opt-In Gate:** Models with restrictive OEM graphical terms, `CC-BY-NC-*`, `CC-BY-ND-*`, or uncertain/`NOASSERTION` licenses are tagged `auto_download_allowed=False, redistribution_allowed=False` and refuse automatic retrieval unless `--accept-restricted-license` (or `ModelCache(..., allow_restricted_downloads=True)`) is explicitly passed.

## 5. GitHub Action Fork Boundary

- [`action.yml`](../action.yml) workflows must use `pull_request`, never `pull_request_target`, when parsing untrusted PR files.
- Privileged write steps (`pull-requests: write`, `security-events: write`, `contents: write` for asset branches) must remain gated to same-repository branches (`github.event.pull_request.head.repo.full_name == github.repository`).
- Cross-account external fork execution was verified live in closed unmerged PR #8 (`paneendrakumar976/robotdiff` -> `paneendrakumar0/robotdiff:main`): positive run `52784924246` ran with `Contents: read`, skipped asset-branch push and PR comment writes (`HTTP 403`), and produced `robotdiff-report` (`120,650` B); negative run `52785969972` ran with `use_xacro_cli=False` and exited `2` failing closed on out-of-workspace `xacro.load_yaml` traversal.
