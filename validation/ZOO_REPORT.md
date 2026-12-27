# RobotDiff Model Zoo validation

Updated: 2026-12-27. **Model Zoo decision: NOT READY for a stable release.**
This report separates physical robot identities from description representations
and preserves raw benchmark outcomes, including failures.

## Curation and coverage

The registry contains **489 distinct physical robots** and **634 representations**
from pinned upstream sources. It began with 500 entries. Two entries described
the same SO-ARM101 hardware, so their four representations now belong to one
physical robot. Ten non-robot control mechanisms, sensors, props, and scenes
were removed from the physical-robot registry and preserved with reasons in
[`zoo_excluded_nonrobots.json`](zoo_excluded_nonrobots.json). This changes the
physical count by eleven; it does not discard any original benchmark result.

The staged run measured all original 500 entries, then
[`summarize_zoo_results.py`](../scripts/summarize_zoo_results.py) reconciled its
rows with the curated registry. Reproduce the curated result with:

```bash
uv run --no-sync python scripts/summarize_zoo_results.py
```

| Measured outcome | Physical robots | Representations |
|---|---:|---:|
| In registry | 489 | 634 |
| Downloaded with entry checksum | 474 | 604 |
| Parsed | 425 | 549 |
| Rendered | 423 | 540 |
| Independently checked against a reference library | Pending separate reference run | Pending |

The internal validation pipeline classified 230 physical robots as `passed`,
190 as `partially_supported`, 53 as `unresolved`, 13 as `upstream_invalid`,
and three as `unsupported`. `passed` means the applicable RobotDiff checks
completed; it is **not** a claim of independent numerical verification or of
hardware safety. All 634 representations have a recorded status in
[`zoo_curated_results.json`](zoo_curated_results.json).

The raw staged result is [`zoo_benchmark_results.json`](zoo_benchmark_results.json).
The [`zoo_stages.json`](zoo_stages.json) file records the original 100, 200,
350, and 500-entry stages. Earlier 100-entry and intermediate snapshots are
preserved as separate files, including the first run before parser fixes.
Future stage selection supports increments of 50 physical entries.

## Unsupported and unresolved models

The three explicitly unsupported robots are `gzsim_ackermann_steering`,
`gzsim_diff_drive`, and `gzsim_diff_drive_skid`. Their SDF sources are
multi-model worlds; RobotDiff currently analyzes only one model per world.

The 53 unresolved physical entries include unavailable Gazebo Fuel downloads
and Xacro include or ROS package dependencies. The 13 `upstream_invalid`
entries include source parsing errors. Per-representation error strings and
warnings are preserved in the curated machine-readable results. An unresolved
download is not counted as a parser failure.

## Licensing and dependencies

Seventy-four physical robots have at least one representation whose model or
asset redistribution permission needs review. This includes `NOASSERTION`,
unclassified license strings, and separate graphical-asset terms. The Zoo
stores metadata and downloads assets on demand into a local cache; it does not
bundle these upstream files into the core release artifacts. License terms
must be checked before redistributing any model or mesh.

## Remaining Zoo release blockers

- Independent MuJoCo and Pinocchio checks are still being measured for the
  curated pinned versions. Internal `passed` results must remain distinct.
- Fifty-three physical entries are unresolved and 13 have upstream-invalid
  results; specific causes need triage or explicit compatibility limits.
- The staged prefetch path can exceed its nominal cache-size setting; a
  500-entry run occupied about 14 GiB on a 16 GiB tmpfs. Worker time and
  virtual-memory limits were applied, and future staged runs reject concurrent
  writers, but a hard fetch-cache budget remains to be implemented.
- The feature branch must complete hosted CI, package installation, and
  documentation checks before any stable release decision.

No Model Zoo feature has been merged into the stable release candidate.
