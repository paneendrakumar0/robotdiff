# Reproducibility Guide

Every quantitative result in RobotDiff is tied to pinned repository SHA-1 revisions, fixed random seeds, isolated cache staging, and bounded subprocess checks.

## Prerequisites

- Git (`>= 2.25` for sparse checkout; `--filter=blob:none` supported)
- Python `>= 3.10` (`3.11` used in primary benchmark)
- [`uv`](https://docs.astral.sh/uv/) package manager (`uv sync --locked`)
- Optional reference validation engines (`uv run --with mujoco --with pin ...`):
  - `mujoco` (`4.2.0` tested)
  - `pin` / Pinocchio (`4.1.0` tested) and `coal` (`3.0.3` tested via Pinocchio stack)

## 1. Core Test Suite & Linting

```bash
uv sync --locked
uv run ruff check .
uv run pytest -v
```

## 2. Phase 1 — Storage & Download Security Checks

Reproduce strict storage boundary enforcement, Zip-bomb / `.tar.gz` stream caps, path traversal, symlinks, submodules, unsafe protocol blocking, LRU cache eviction, and failure cleanup cleanly offline:

```bash
uv run pytest -v tests/test_zoo_cache.py tests/test_xml_safety.py tests/test_git_refs.py
```

On Linux, multi-file Git transient writes can be strictly confined on a dedicated size-bounded tmpfs staging mount:

```bash
export ROBOTDIFF_STAGING_DIR=/dev/shm/robotdiff-staging
export ROBOTDIFF_STRICT_STORAGE=1
```

## 3. Phase 2 — License Audit & Schema Verification

Verify Model Zoo registry integrity, Draft 2020-12 JSON Schema conformance, zero physical-robot duplicates, and default opt-in gating on restricted assets:

```bash
uv run pytest -v tests/test_zoo_registry.py tests/test_zoo_cli.py
```

## 4. Phase 3 — Independent Numerical Validation (`124` Robots, `100` Poses Each)

Run the seeded (`seed=20261228`, `100` deterministic valid configurations per robot) comparison across Pinocchio (`4.1.0`), MuJoCo (`4.2.0`), and Coal (`3.0.3`):

```bash
uv run --with mujoco --with pin python scripts/validate_zoo_100_references.py \
  --cache-dir /dev/shm/robotdiff-zoo-cache \
  --max-cache-mb 8192 \
  --num-poses 100 \
  --workers 8 \
  --timeout 240
```

Outputs are recorded to [`validation/zoo_numerical_100_results.json`](../validation/zoo_numerical_100_results.json) and [`validation/NUMERICAL_REPORT_100.md`](../validation/NUMERICAL_REPORT_100.md).

## 5. Phase 4 — MJCF / Xacro Recovery Verification

Verify MJCF mesh/capsule/joint-pivot inertia and Xacro AST evaluation fixes offline:

```bash
uv run pytest -v tests/test_real_mjcf_regressions.py tests/test_real_xacro_regressions.py tests/test_zoo_validator_inertia.py
```

## 6. Phase 5 — Full 645-Representation Bounded Validation

Run all `645` pinned representations under bounded memory (`4096 MiB` `RLIMIT_AS`), timeout (`120 s`), and cache capacity (`12288 MiB`; `8192 MiB` is also supported with increased LRU eviction):

```bash
uv run python scripts/run_zoo_full_645.py \
  --cache-dir /dev/shm/robotdiff-zoo-cache \
  --max-cache-mb 12288 \
  --batch-size 50 \
  --timeout 120 \
  --memory-mib 4096 \
  --workers 10
```

Historical evidence snapshots (`validation/zoo_curated_results.json`, `validation/zoo_benchmark_results.json`, `validation/ZOO_FAILURE_TRIAGE.md`) are preserved separately from the commit-stamped `validation/zoo_full_645_results.json` report.

## 7. Cross-Format Correspondence Benchmarks

```bash
uv run --offline --with mujoco --with pin python validation/compare_zoo_cross_format.py \
  --cache-dir /dev/shm/robotdiff-zoo-cache \
  --output validation/zoo_cross_format_results.json
```

## 8. Clean Wheel & Sdist Verification

```bash
rm -rf dist/
uv build
uv tool run twine check dist/*
python3 -m venv /tmp/rd-clean-venv
/tmp/rd-clean-venv/bin/pip install dist/*.whl
/tmp/rd-clean-venv/bin/robotdiff --version
/tmp/rd-clean-venv/bin/robotdiff models list --limit 10
```
