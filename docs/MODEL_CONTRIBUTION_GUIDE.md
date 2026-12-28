# Model Zoo contribution guide

This guide explains how to propose, verify, and submit a new physical robot model
or an additional format representation to the RobotDiff Model Zoo registry
([`src/robotdiff/zoo/data/registry.json`](../src/robotdiff/zoo/data/registry.json)).

## 1. Eligibility rules

1. **Public accessibility & pinned revision:** Every `git` source must point to an
   `https://` repository and a full 40-character SHA-1 commit hash (`^[0-9a-f]{40}$`).
   Every `fuel` source must specify a pinned version (`https://fuel.gazebosim.org/1.0/<owner>/models/<name>`).
2. **Stand-alone robot descriptions only:** Only register top-level robot entry
   points (`.urdf`, `.xacro`, `.xml`, `.sdf`, `.usda`/`.usd`/`.usdc`). Do not
   register individual meshes, dependency fragments, macro-only includes, or
   launch scripts as robot models.
3. **Zero duplicate physical inflation:** Multiple description formats (`urdf`,
   `xacro`, `mjcf`, `sdf`, `usd`) or variants for the same physical robot must
   be added under that single `ZooModelEntry.representations` list — never as a
   separate top-level physical entry.
   [`detect_registry_duplicates`](../src/robotdiff/zoo/registry.py) rejects both
   duplicate `(manufacturer, name)` identities and duplicate `(source_type, repository, entry_point)` sources.
4. **Honest licensing & zero asset bundling:** Third-party meshes and description
   files are never committed inside the Python package. Record exact upstream
   `license` and `asset_license` strings; `classify_license` marks `NOASSERTION`,
   `CC-BY-NC-*`, `CC-BY-ND-*`, and proprietary/EULA terms with
   `redistribution_allowed: false` and an explicit `license_blocker`.

## 2. Schema requirements

Every entry is validated against
[`registry.schema.json`](../src/robotdiff/zoo/registry.schema.json) (JSON Schema Draft 2020-12):

- **Model fields:** `id` (`^[a-z0-9][a-z0-9_-]*$`), `name`, `manufacturer`,
  `category` (`ROBOT_CATEGORIES`), `dof`, `variants`, `primary_format`,
  `validation_status`, `supported_operations`, `representations`.
- **Representation fields:** `id`, `format` (`urdf`, `xacro`, `mjcf`, `sdf`, `usd`),
  `source_ecosystem` (`SOURCE_ECOSYSTEMS`), `source_type` (`git`, `fuel`, `http`),
  `repository`, `revision`, `entry_point` (safe relative POSIX path without `..`),
  `asset_dirs`, `dependencies` (`ros_packages`, `package_map`, `xacro_args`,
  `external_includes`, `python_extras`),
  `license`, `asset_license`, `redistribution_allowed`, `license_blocker`,
  `dof`, `variant`, `integrity`, `validation`.

## 3. Local verification workflow

Before submitting a PR adding or modifying Model Zoo entries:

1. **Fetch & validate your model in an isolated cache directory:**

   ```bash
   uv run robotdiff models fetch <model_id> --all-formats --cache-dir /tmp/rd-zoo-cache
   uv run robotdiff models validate <model_id> --all-formats --cache-dir /tmp/rd-zoo-cache --update-registry
   ```

2. **Record real measured outcomes:** Never hand-edit `validation_status` to
   `passed` or fabricate SHA-256 digests (`entry_sha256`, `verified_bytes`).
   `robotdiff models validate --update-registry` populates measured checks, DOFs,
   integrity digests, and exact `unsupported` / `upstream_invalid` / `unresolved`
   diagnoses automatically.

3. **Run schema, duplicate detection, lint, and tests:**

   ```bash
   uv run ruff check .
   uv run pytest -v tests/test_zoo_registry.py tests/test_zoo_cache.py tests/test_zoo_cli.py tests/test_zoo_cross_format.py
   ```
