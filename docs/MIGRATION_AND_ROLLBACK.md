# Version Migration (`1.4.0 -> 1.5.0`) & Release Rollback Runbook

---

## 1. Migration Notes (`v1.4.0` to `v1.5.0`)

`v1.5.0` preserves backward compatibility with existing v1.x CLI flags, JSON `"schema_version": "1.0"`, `.robotdiff.yml` budgets, `robotdiff-ci`, `robotdiff-hook`, and `robotdiff-mcp` tool schemas, while introducing the following changes:

1. **Optional `.dae` (COLLADA) Codec Extra:**
   Base `pip install robotdiff` no longer crashes if `pycollada` is absent when exporting HTML/PNG/SVG visuals (`--render-html` gracefully falls back to marker boxes). Install `pip install "robotdiff[collada]"` to render `.dae` geometries directly.
2. **Default License Gating in Model Zoo:**
   `robotdiff.zoo.ModelCache` defaults to `allow_restricted_downloads=False`. Fetching one of the `41` restricted/uncertain models without `--accept-restricted-license` intentionally stops cleanly (`exit 2`). Use `robotdiff models search <q> --redistribution-only` for open CI-safe robots.
3. **Strict Path & Security Bounds in CI / MCP:**
   `ROBOTDIFF_MAX_XML_BYTES` (`16 MiB`), `ROBOTDIFF_MAX_XML_DEPTH` (`256`), `ROBOTDIFF_MAX_XML_ELEMENTS` (`500,000`), `ROBOTDIFF_MAX_MESH_BYTES` (`64 MiB`), `ROBOTDIFF_MAX_MESH_FACES` (`2,000,000`), and MCP framing bounds reject malformed or traversal payloads fail-closed; trusted local overrides remain available via env vars.
4. **OpenUSD Pivots & MJCF Inertial Fidelity:**
   OpenUSD post-motion `physics:localPos1`/`localRot1` (`child_origin_xyz`/`rpy`) and MJCF mesh/capsule/joint-pivot inertia (`float32` vertex precision) align results closely with `pxr.UsdPhysics` and MuJoCo `4.2.0`, so legacy MJCF density regressions on arms like `flexiv_rizon4` or `franka_fr3` may change metrics relative to `1.4.0` (eliminating previous implicit-mass errors).
5. **CLI Audit Reminder:**
   Single-model audits run via `robotdiff <FILE>` or `robotdiff diff <FILE>` (omitting the second path), while pre-commit uses `robotdiff-hook audit`.

---

## 2. Release Rollback & Recovery Procedures

### A. PyPI / TestPyPI Package Regression
Never attempt to delete and re-upload an identical version number on PyPI (`PyPI` forbids filename reuse even after file deletion):
1. **Mitigate Bad Release Immediately:** In PyPI project management (`pypi.org/manage/project/robotdiff/releases/`), **yank** the affected release (`1.5.0rc1` / `1.5.0`) with an explicit reason so `pip`/`uv` stop resolving it for new installs without breaking pinned lockfiles.
2. **Revert Repository Change:** Create a revert PR against `main`, verify the 6-job CI matrix passes, bump version cleanly (e.g., `1.5.0rc2` or `1.5.1`), verify on `testpypi`, and publish the fixed version.

### B. GitHub Release & Tag Rollback (Pre-PyPI / Immediate Detection)
If a broken release tag `v1.5.0` is created before PyPI publication:
1. Delete the draft/published GitHub Release via GitHub UI or `gh release delete v1.5.0`.
2. Delete remote tag (`git push origin :refs/tags/v1.5.0`) and local tag (`git tag -d v1.5.0`) **only** before PyPI publication or external mirroring.
3. Revert the release merge commit cleanly with `git revert -m 1 <merge_sha>` (never `git push --force` to `main`).

### C. GitHub Action Floating `v1` Tag Recovery
If a `v1.5.x` update breaks downstream GitHub Action workflows referencing `@v1`:
1. Point the `v1` tag back to the last known good minor release tag (`git tag -f v1 v1.4.0 && git push origin refs/tags/v1 --force`, with explicit owner authorization).
2. Recommend users pin immutable commit SHAs in `.github/workflows/*.yml`.
3. Do not force-rewrite `robotdiff-assets` orphan branch unless explicitly cleaning stale PR asset commits.
