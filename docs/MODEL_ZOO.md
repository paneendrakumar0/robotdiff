# RobotDiff Model Zoo

The RobotDiff Model Zoo indexes **500 distinct physical robots** across **645 pinned descriptions** (URDF, Xacro, MJCF, SDF, and OpenUSD) in a bundled offline index ([`src/robotdiff/zoo/data/registry.json`](../src/robotdiff/zoo/data/registry.json)) validated against Draft 2020-12 JSON Schema ([`src/robotdiff/zoo/registry.schema.json`](../src/robotdiff/zoo/registry.schema.json)).

RobotDiff wheels and source distributions bundle **metadata only**—no third-party URDFs, MJCFs, meshes, textures, or SDK assets are packaged. Upstream files are fetched on demand into an isolated local cache at pinned 40-character Git commits or versioned Fuel coordinates with SHA-256 verification.

---

## Quick Start

### Browse and Search Offline

Catalog discovery commands run locally without network access:

```bash
robotdiff models list --limit 25
robotdiff models list --category manipulator --format json
robotdiff models search panda --redistribution-only
robotdiff models info franka_emika_panda
robotdiff models info zoo:franka_emika_panda@mjcf --json
```

### Fetch, Cache, and Audit

```bash
# Fetch a permissively licensed description into the local LRU cache
robotdiff models fetch franka_emika_panda --format-type urdf --cache-dir ~/.cache/robotdiff/models

# Run standalone offline audit and cross-format diff from cache
robotdiff examples/six_dof_arm/v1.urdf >/dev/null
robotdiff zoo:franka_emika_panda@urdf --cache-dir ~/.cache/robotdiff/models --offline
robotdiff zoo:franka_emika_panda@urdf zoo:franka_emika_panda@mjcf \
  --cache-dir ~/.cache/robotdiff/models --offline --render panda_cross.png

# Inspect or prune cached slots
robotdiff models cache status --cache-dir ~/.cache/robotdiff/models --json
robotdiff models cache prune --max-cache-mb 2048 --cache-dir ~/.cache/robotdiff/models
```

---

## Security & Bounded Transient Storage

`ModelCache` ([`src/robotdiff/zoo/cache.py`](../src/robotdiff/zoo/cache.py)) isolates retrievals before committing verified slots:

- **Protocol & Pinning:** Permits `https://` remotes with 40-character SHA-1 Git pins (`^[0-9a-f]{40}$`) or HTTPS archive coordinates by default (`file://` and custom Git/SSH protocols rejected). Verifies `git rev-parse HEAD` and entry-file SHA-256 checksums.
- **Symlink, Submodule, & Traversal Prevention:** Inspects Git trees and archive entries to block symlinks (`120000`), Git submodules (`160000`), hardlinks, device nodes, and `..` / drive-path escapes.
- **Bounded Preflight & Streaming Limits:** Enforces `git ls-tree -r -l` size preflight (`max_model_bytes = 250 MiB`), streamed compressed/uncompressed byte counters for `.tar.gz`/`.zip`, POSIX `RLIMIT_FSIZE`, and whole-root LRU eviction (`max_cache_bytes = 4096 MiB` default).
- **Strict Storage Mode (`--strict-storage` / `ROBOTDIFF_STRICT_STORAGE=1`):** Refuses multi-file Git checkouts on unbounded filesystems unless a bounded staging directory (`ROBOTDIFF_STAGING_DIR`, e.g., sized Linux `tmpfs`) or streamed archive retrieval is active.

See [`docs/SECURITY.md`](SECURITY.md) and [`validation/SECURITY_REPORT.md`](../validation/SECURITY_REPORT.md) for threat models and platform limits.

---

## Licensing & Redistribution Policy

RobotDiff separates metadata indexing, user-authorized upstream retrieval, and downstream redistribution across all catalog entries:

1. **Metadata Indexing:** Repository URLs, pinned commits, and license identifiers live offline in `registry.json`.
2. **Upstream Download Gate (`auto_download_allowed`):** Entries with uncertain/`NOASSERTION`/`TODO`, non-commercial (`CC-BY-NC-*`), no-derivatives (`CC-BY-ND-*`), or restrictive OEM terms (`Universal Robots Graphical T&Cs`, `KHI CAD Data Disclaimer`, mixed OEM provenance) default to `auto_download_allowed: false` (`41` of `500` robots). Fetching them requires explicit opt-in via `--accept-restricted-license` (or `ModelCache(..., allow_restricted_downloads=True)`).
3. **Asset Redistribution (`redistribution_allowed`):** Use `--redistribution-only` when filtering for open CI-safe robots (`459` clear entries). Public GitHub availability never grants redistribution permission.

See [`validation/ZOO_LICENSE_REVIEW.md`](../validation/ZOO_LICENSE_REVIEW.md) for the asset-level audit across all `85` flagged physical robots.

---

## Contributing Models

To add a new physical robot or representation to [`registry.json`](../src/robotdiff/zoo/data/registry.json):

1. **Eligibility Rules:**
   - Pin an `https://` Git repo at a 40-character commit SHA-1 (or a versioned Gazebo Fuel URL).
   - Register only top-level standalone robot descriptions (not helper macros, bare meshes, or launch scripts).
   - Group multiple formats (`urdf`, `xacro`, `mjcf`, `sdf`, `usd`) under the same physical robot entry rather than creating duplicate robot entries ([`detect_registry_duplicates`](../src/robotdiff/zoo/registry.py) enforces uniqueness).
   - Record accurate `license` and `asset_license` identifiers matching [`registry.schema.json`](../src/robotdiff/zoo/registry.schema.json) (Draft 2020-12); never commit third-party CAD or XML files into this repository.
2. **Verify Locally:**
   ```bash
   uv run robotdiff models fetch <model_id> --all-formats --cache-dir /tmp/rd-zoo-cache
   uv run robotdiff models validate <model_id> --all-formats --cache-dir /tmp/rd-zoo-cache --update-registry
   uv run ruff check .
   uv run pytest -v tests/test_zoo_registry.py tests/test_zoo_cache.py tests/test_zoo_cli.py tests/test_zoo_cross_format.py
   ```
   Never hand-edit measured `validation_status` or `entry_sha256` values; let `robotdiff models validate --update-registry` populate measured outputs cleanly.

See [`docs/CLI.md`](CLI.md), [`docs/API.md`](API.md), and [`validation/ZOO_REPORT.md`](../validation/ZOO_REPORT.md) for full details.
