# RobotDiff Model Zoo validation

Updated: 2026-12-28. **Model Zoo decision: NOT READY for a stable release.**
This report separates physical robot identities from description representations
and preserves raw benchmark outcomes, including failures.

## Curation and coverage

The original curated registry contains **489 distinct physical robots** and **634 representations**
from pinned upstream sources. It began with 500 entries. Two entries described
the same SO-ARM101 hardware, so their four representations now belong to one
physical robot. Ten non-robot control mechanisms, sensors, props, and scenes
were removed from the physical-robot registry and preserved with reasons in
[`zoo_excluded_nonrobots.json`](zoo_excluded_nonrobots.json). This changes the
physical count by eleven; it does not discard any original benchmark result.
The pinned original registry is preserved in
[`zoo_registry_baseline_489.json`](zoo_registry_baseline_489.json). Eleven
distinct physical robots were then added, making the current registry **500
robots and 645 representations**.

The staged run measured all original 500 entries, then
[`summarize_zoo_results.py`](../scripts/summarize_zoo_results.py) reconciled its
rows with the curated registry. Reproduce the curated result with:

```bash
uv run --no-sync python scripts/summarize_zoo_results.py
```

| Measured outcome | Physical robots | Representations |
|---|---:|---:|
| In current registry | 500 | 645 |
| Downloaded with entry checksum | 498 | 629 |
| Parsed, including one zero-link Xacro macro | 448 | 573 |
| Rendered | 446 | 563 |
| Passed at least one independent reference check | 22 | 27 earlier checks plus 8 new Pinocchio checks |

The current internal validation pipeline classifies 243 physical robots as `passed`,
199 as `partially_supported`, 39 as `unresolved`, 15 as `upstream_invalid`,
and four as `unsupported`. `passed` means the applicable RobotDiff checks
completed; it is **not** a claim of independent numerical verification or of
hardware safety. All original 634 representations have a recorded status in
[`zoo_curated_results.json`](zoo_curated_results.json). Its `validation` field
reflects the latest pinned registry result; `initial_validation` preserves the
original 500-entry run. Five focused MJCF rechecks and the Cassie constraint
recheck are retained separately. Their outcomes did not change physical model
status totals because the affected robots also have other representations.
The full 645-representation corpus has not been rerun on the latest combined
code; registry statuses carry forward the original staged measurements except
for the recorded focused rechecks.
The eleven-model run and two corrected Flexiv rechecks are recorded in
[`zoo_batch_500_results.json`](zoo_batch_500_results.json) and
[`zoo_batch_500_flexiv_recheck.json`](zoo_batch_500_flexiv_recheck.json).
Ten of eleven new robots downloaded, parsed, and rendered; nine passed internal
checks. TriFingerEdu has partial inertia data; Upkie Cookie's pinned Codeberg
source returned HTTP 504.

## Independent numerical comparison

[`zoo_cross_format_results.json`](zoo_cross_format_results.json) records 119
cross-format comparisons and the original 15 MuJoCo and 15 Pinocchio checks,
each at 25 deterministic configurations. No comparison script crashed; this is
not a claim that all cross-format metrics matched. Initially 10/15 MuJoCo and
15/15 Pinocchio checks passed. After the MJCF root-pose parser correction,
[`zoo_mjcf_numerical_recheck.json`](zoo_mjcf_numerical_recheck.json) records
XArm7 and LEAP hand passing the same 25-configuration MuJoCo comparisons.
The combined outcome is 12/15 MuJoCo and 15/15 Pinocchio passing checks,
covering **14 distinct physical robots** with at least one passing reference
in that earlier batch. The new 100-pose Pinocchio 4.1.0 run verified **eight
more distinct robots**, including Galaxea R1 Pro, PSYONIC Ability Hand,
TriFingerEdu, Poppy Humanoid, and four I2RT arms. See
[`zoo_new_urdf_pinocchio_100.json`](zoo_new_urdf_pinocchio_100.json): it records
max, mean, and RMS errors for total mass (kg), CoM and FK position (m), rotation
matrix entries, geometric Jacobian entries, and gravity loads (N·m). Each
quantity used an absolute `1e-8` tolerance in its stated units. The largest
measured error was Galaxea gravity load, `1.71e-13 N·m`. The first attempt,
preserved in [`zoo_new_urdf_pinocchio_100_initial.json`](zoo_new_urdf_pinocchio_100_initial.json),
timed out on Galaxea at 180 s and exposed an ambiguous Pinocchio fixed-joint/body
frame name on PSYONIC. The final run used a 600 s per-model timeout and
selected Pinocchio body frames explicitly. Both then passed. Pinocchio's
free-flyer base was held at its neutral pose for these eight comparisons;
moving-base evidence remains the separate five-robot core validation.
TriFingerEdu's separate internal inertia finding is still open; this reference
checks total mass, not its individual or composite inertia tensor.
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

The parser now computes analytic density-derived mass and inertia for MJCF box,
sphere, and cylinder geometry. A synthetic MuJoCo 4.2.0 reference measured
maximum mass error `1.78e-15 kg` and inertia error `1.94e-16 kg m²`; see
[`zoo_mjcf_density_reference.json`](zoo_mjcf_density_reference.json). Mesh-derived
mass remains explicitly warned as unsupported. Fresh 25-pose Flexiv and FR3
comparisons in [`zoo_mjcf_mesh_mass_recheck.json`](zoo_mjcf_mesh_mass_recheck.json)
retain the same 1.875 and 2.821 kg discrepancies.

The raw staged result is [`zoo_benchmark_results.json`](zoo_benchmark_results.json).
The [`zoo_stages.json`](zoo_stages.json) file records the original 100, 200,
350, and 500-entry stages. Earlier 100-entry and intermediate snapshots are
preserved as separate files, including the first run before parser fixes.
Future stage selection supports increments of 50 physical entries.

## Unsupported and unresolved models

The three physical robots with overall unsupported status are `gzsim_ackermann_steering`,
`gzsim_diff_drive`, and `gzsim_diff_drive_skid`. Their SDF sources are
multi-model worlds; RobotDiff currently analyzes only one model per world.

The original 53 unresolved physical entries include unavailable Gazebo Fuel downloads
and Xacro include or ROS package dependencies. The 13 `upstream_invalid`
entries include source parsing errors. Per-representation error strings and
warnings are preserved in the curated machine-readable results. An unresolved
download is not counted as a parser failure.
All original 66 unresolved and upstream-invalid physical robots have
individual source, revision, error, and next-action records in
[`ZOO_FAILURE_TRIAGE.md`](ZOO_FAILURE_TRIAGE.md). A fresh Fuel retry downloaded,
parsed, and rendered TurtleBot2, but 22 mesh URIs remain unresolved. The
Clearpath A200 package dependency was supplied; its pinned Xacro is a macro
library that expands to zero links without a caller. It remains unresolved.
The full 16-model Fuel retry in
[`zoo_fuel_batch_recheck.json`](zoo_fuel_batch_recheck.json) downloaded 15,
parsed 13, and passed four internal checks. Eight are partial, three returned
invalid hierarchy or source data, and Rubicon exceeded the 250 MiB per-model
limit. The PR2 gripper uses an unsupported SDF screw joint; its focused
[`zoo_pr2_screw_recheck.json`](zoo_pr2_screw_recheck.json) now classifies that
construct as unsupported instead of upstream-invalid. See also
[`zoo_fuel_recheck.json`](zoo_fuel_recheck.json) and
[`zoo_clearpath_recheck.json`](zoo_clearpath_recheck.json).

## Licensing and dependencies

The original 74 flagged physical robots (89 representations) have individual
metadata reviews in [`ZOO_LICENSE_REVIEW.md`](ZOO_LICENSE_REVIEW.md). Eleven
new robots have conservatively unreviewed asset terms, so 85 current physical
robots have at least one representation whose model or
asset redistribution permission needs review. This includes `NOASSERTION`,
unclassified license strings, and separate graphical-asset terms. The Zoo
stores metadata and downloads assets on demand into a local cache; it does not
bundle these upstream files into the core release artifacts. License terms
must be checked before redistributing any model or mesh. Metadata triage does
not establish per-asset redistribution rights.

## Remaining Zoo release blockers

- Independent references cover 22 of 500 physical robots, and three
  pinned MJCF comparisons still fail for explicitly documented constructs.
- The latest parser and resolver changes need a full 645-representation rerun;
  current registry statuses combine the preserved staged run and focused checks.
- Thirty-nine physical entries remain unresolved and 15 have upstream-invalid
  results. All original 66 cases are triaged; individual fixes remain.
- Budgeted stage runs now fetch and evaluate one model at a time, with LRU
  eviction, a cross-process transaction lock, bounded HTTP/ZIP writes, and
  interrupted temporary-file cleanup. Git checkout disk use is sampled every
  50 ms, so a transient Git write can exceed the nominal cap between checks.
  A strictly hard transient cap remains unproved. The old prefetch run used
  about 14 GiB on a 16 GiB tmpfs.
- The previous source commit `e858d07` passed 137 local tests and Ruff, and
  [six-job hosted CI](https://github.com/paneendrakumar0/robotdiff/actions/runs/52214583304)
  passed Ubuntu Python 3.10–3.13, Windows 3.12, and macOS 3.12. The current
  local suite passed 144 tests and Ruff; the preceding Fuel recheck commit
  passed [all six hosted jobs](https://github.com/paneendrakumar0/robotdiff/actions/runs/52302892957).
  Hosted CI on the new reference-adapter commit is pending.
  The Zoo branch declares `1.5.0.dev0`, separate from core `1.5.0rc1`.
  A clean wheel installation reported that version and all 500/645 packaged
  registry entries; wheel and sdist passed `twine check`. Nothing was published.

No Model Zoo feature has been merged into the stable release candidate.
