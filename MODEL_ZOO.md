# RobotDiff Model Zoo

The RobotDiff Model Zoo indexes **500 distinct physical robots** across **645 pinned description representations** (URDF, Xacro, MJCF, SDF, and OpenUSD) using an offline bundled metadata index ([`src/robotdiff/zoo/data/registry.json`](src/robotdiff/zoo/data/registry.json)) conforming to Draft 2020-12 JSON Schema ([`src/robotdiff/zoo/data/registry.schema.json`](src/robotdiff/zoo/data/registry.schema.json)).

RobotDiff packages ship **metadata only**—no third-party URDFs, MJCFs, meshes, textures, or SDK assets are bundled inside `robotdiff` wheels or source distributions. Assets are fetched on demand into an isolated local cache at pinned 40-character Git commits or versioned archive coordinates with SHA-256 verification.

---

## Quick Start

### 1. Browse and Search Offline

All catalog browsing commands run completely offline using the bundled registry:

```bash
# List curated models
robotdiff models list --limit 25
robotdiff models list --category manipulator --format json

# Search by keyword, format, ecosystem, or license status
robotdiff models search panda --redistribution-only
robotdiff models search unitree --format-type mjcf --json

# Inspect full provenance, formats, asset licenses, and SHA-256 metadata
robotdiff models info franka_emika_panda
robotdiff models info zoo:franka_emika_panda@mjcf --json
```

### 2. Fetch, Cache, and Audit a Model

```bash
# Fetch a permissively licensed model into the local LRU cache
robotdiff models fetch franka_emika_panda --format-type urdf --cache-dir ~/.cache/robotdiff/models

# Run standalone offline audit and cross-format diff from the cached slot
robotdiff diff zoo:franka_emika_panda@urdf --cache-dir ~/.cache/robotdiff/models --offline
robotdiff diff zoo:franka_emika_panda@urdf zoo:franka_emika_panda@mjcf \
  --cache-dir ~/.cache/robotdiff/models --offline --render panda_cross.png

# Inspect or prune the cache
robotdiff models cache status --cache-dir ~/.cache/robotdiff/models --json
robotdiff models cache prune --max-cache-mb 2048 --cache-dir ~/.cache/robotdiff/models
```

---

## Security & Bounded Transient Storage

`ModelCache` ([`src/robotdiff/zoo/cache.py`](src/robotdiff/zoo/cache.py)) isolates network retrievals before installing verified files into cache slots:

- **Protocol & Pinning:** Only `https://` remotes with 40-character Git commit SHA-1 hashes (`^[0-9a-f]{40}$`) or HTTPS archive coordinates are permitted by default (`file://` and custom Git protocols are rejected). Post-checkout `git rev-parse HEAD` and entry-file SHA-256 verification detect drift or tampering.
- **Symlink, Submodule, & Traversal Prevention:** Git tree inspection and streamed archive extractors block symlinks (`120000`), Git submodules (`160000`), hardlinks, device nodes, and `..` / drive-path escapes.
- **Bounded Preflight & Streaming Limits:** Git checkouts inspect `git ls-tree -r -l` before materializing blobs against `max_model_bytes` (`250 MiB` default) and `max_cache_bytes` (`4096 MiB` default). Streamed archives (`.tar.gz` / `.zip`) enforce byte caps incrementally during download and decompression. POSIX Git subprocesses also attach `RLIMIT_FSIZE`.
- **Fail-Closed Strict Mode (`--strict-storage` / `ROBOTDIFF_STRICT_STORAGE=1`):** Refuses multi-file Git checkouts on unbounded filesystems unless either a size-bounded staging volume (`ROBOTDIFF_STAGING_DIR`, e.g., Linux sized `tmpfs`) or streamed archive retrieval is active.

See [`docs/SECURITY.md`](docs/SECURITY.md) and [`validation/SECURITY_REPORT.md`](validation/SECURITY_REPORT.md) for platform caveats and attack-surface test results.

---

## Licensing, Restrictions, and Redistribution Policy

RobotDiff distinguishes three legal operations across every catalog entry:

1. **Metadata Indexing:** Storing repository URLs, pinned commit hashes, and license classifications in `registry.json` (`auto_download_allowed` may be `true` or `false`).
2. **User-Authorized Upstream Downloading:** Fetching upstream descriptions and meshes from their canonical origin into a private local cache.
3. **Asset Redistribution (`redistribution_allowed`):** Whether downstream users or CI workflows may mirror, re-host, or redistribute the upstream files.

All **85 flagged physical robots** (non-commercial, no-derivatives, OEM proprietary mesh terms, or `NOASSERTION` / unclear upstream licenses) were reviewed at description, visual mesh, collision mesh, and texture granularity in [`validation/ZOO_LICENSE_REVIEW.md`](validation/ZOO_LICENSE_REVIEW.md):

- Entries with uncertain, missing, `CC-BY-NC-*`, `CC-BY-ND-*`, or restrictive manufacturer terms default to **`auto_download_allowed = false`** and **`redistribution_allowed = false`**.
- Attempting to fetch a gated model stops cleanly unless the user explicitly passes `--accept-restricted-license` (CLI) or `ModelCache(..., allow_restricted_downloads=True)` (Python API) after confirming upstream terms apply to their use case.
- Public availability on GitHub never implies redistribution permission. Filter strictly for CI-safe redistributable robots using `robotdiff models search <query> --redistribution-only`.

---

## Validation & Contribution Links

- **CLI Reference:** [`docs/CLI.md`](docs/CLI.md)
- **Python API (`robotdiff.zoo`):** [`docs/API.md`](docs/API.md)
- **Corpus Validation Report:** [`validation/ZOO_REPORT.md`](validation/ZOO_REPORT.md)
- **Compatibility Matrix & Known Gaps:** [`validation/COMPATIBILITY.md`](validation/COMPATIBILITY.md)
- **Independent Reference Validation (124 Robots):** [`validation/NUMERICAL_REPORT_100.md`](validation/NUMERICAL_REPORT_100.md)
- **Contributing Models:** [`docs/MODEL_CONTRIBUTION_GUIDE.md`](docs/MODEL_CONTRIBUTION_GUIDE.md)
