# RobotDiff Model Zoo validation

Updated: 2026-12-28. **Model Zoo decision: NOT READY for a stable release.**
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
| Passed at least one independent reference check | 14 | 27 passing checks (12 MuJoCo + 15 Pinocchio) |

The internal validation pipeline classified 230 physical robots as `passed`,
190 as `partially_supported`, 53 as `unresolved`, 13 as `upstream_invalid`,
and three as `unsupported`. `passed` means the applicable RobotDiff checks
completed; it is **not** a claim of independent numerical verification or of
hardware safety. All 634 representations have a recorded status in
[`zoo_curated_results.json`](zoo_curated_results.json). Its `validation` field
reflects the latest pinned registry result; `initial_validation` preserves the
original 500-entry run. Five focused MJCF rechecks and the Cassie constraint
recheck are retained separately. Their outcomes did not change physical model
status totals because the affected robots also have other representations.

## Independent numerical comparison

[`zoo_cross_format_results.json`](zoo_cross_format_results.json) records 119
cross-format comparisons and the original 15 MuJoCo and 15 Pinocchio checks,
each at 25 deterministic configurations. No comparison script crashed; this is
not a claim that all cross-format metrics matched. Initially 10/15 MuJoCo and
15/15 Pinocchio checks passed. After the MJCF root-pose parser correction,
[`zoo_mjcf_numerical_recheck.json`](zoo_mjcf_numerical_recheck.json) records
XArm7 and LEAP hand passing the same 25-configuration MuJoCo comparisons.
The combined outcome is 12/15 MuJoCo and 15/15 Pinocchio passing checks,
covering **14 distinct physical robots** with at least one passing reference.
The reference tolerance was `1e-8` for the reported quantities.

Three MuJoCo comparisons remain failed: Cassie differs by up to 0.479 m in
FK and 6.293 N·m in gravity load because its equality constraints are outside
the tree-based model scope; Flexiv Rizon4 differs by 1.875 kg in mass and
FR3 by 2.821 kg because their MJCF inputs use implicit geometry mass. The
parser now warns for equality constraints and implicit mass. The Zoo marks
Cassie's MJCF representation unsupported and the two implicit-mass MJCF
representations partially supported. The focused outcomes are in
[`zoo_mjcf_focused_recheck.json`](zoo_mjcf_focused_recheck.json) and
[`zoo_cassie_recheck.json`](zoo_cassie_recheck.json).

The raw staged result is [`zoo_benchmark_results.json`](zoo_benchmark_results.json).
The [`zoo_stages.json`](zoo_stages.json) file records the original 100, 200,
350, and 500-entry stages. Earlier 100-entry and intermediate snapshots are
preserved as separate files, including the first run before parser fixes.
Future stage selection supports increments of 50 physical entries.

## Unsupported and unresolved models

The three physical robots with overall unsupported status are `gzsim_ackermann_steering`,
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

- Independent references cover only 14 of 489 physical robots, and three
  pinned MJCF comparisons still fail for explicitly documented constructs.
- Fifty-three physical entries are unresolved and 13 have upstream-invalid
  results; specific causes need triage or explicit compatibility limits.
- The staged prefetch path can exceed its nominal cache-size setting; a
  500-entry run occupied about 14 GiB on a 16 GiB tmpfs. Worker time and
  virtual-memory limits were applied, and future staged runs reject concurrent
  writers, but a hard fetch-cache budget remains to be implemented.
- The latest source commit `e858d07` passed 137 local tests and Ruff, and
  [six-job hosted CI](https://github.com/paneendrakumar0/robotdiff/actions/runs/52214583304)
  passed Ubuntu Python 3.10–3.13, Windows 3.12, and macOS 3.12. A local wheel
  installed in a fresh environment and its packaged registry returned 13
  Universal Robots search matches. That wheel still carries the base branch's
  `1.4.0` metadata; version alignment with the validated core is a release
  integration gate, and this experimental wheel was not published.

No Model Zoo feature has been merged into the stable release candidate.
