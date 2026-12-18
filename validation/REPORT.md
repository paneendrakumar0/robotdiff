# RobotDiff v1.5.0 validation status

This is an evidence log, not a compatibility certificate. The 100-row pinned
manifest in `manifest.json` is a benchmark target. `results.json` contains only
completed measurements. Entries absent from results are **not tested**.

## Reproduction

```bash
uv sync --locked
uv run python scripts/benchmark_models.py validation/manifest.json validation/results.json
```

Each entry records the upstream repository, exact commit, model path, category,
and the repository's reported license identifier. `NOASSERTION` requires review
of the relevant upstream license files before redistribution. The runner keeps
source files intact, runs each model in a separate process, and records parse,
render, wall time, warnings, errors, and Linux peak resident memory. Numerical
results are **RobotDiff outputs**, not independently verified reference values.

The archive downloader has size limits. A failed download or uninstantiated
Xacro macro is a benchmark failure, not a claim that the robot is incompatible.
The manifest also includes generic OpenUSD stages that may lack articulations;
these are deliberately counted as non-standalone inputs when no links result.

## Current findings

- Twenty Universal Robots Xacro entries and three TurtleBot3 URDF files were run. Seventeen macro
  fragments expanded to zero links and are now classified as non-standalone.
  Three top-level Xacro files failed expansion with missing arguments or macro
  parameters. All three TurtleBot3 files parsed and rendered successfully, with
  zero recorded parser warnings. Their exact results are in `results.json`.
- The remaining 77 manifest entries have **not been measured**. The full run
  was interrupted during a large upstream source archive download; the runner
  now streams downloads and caps archive size to avoid unbounded memory use.
- The built 1.4.0 wheel installed and its CLI audit ran in a fresh Python 3.11
  environment. The source quickstart audit, git-ref diff, render, and sweep ran.
- Unit tests: 94 passed on Python 3.10, 3.11, 3.12, and 3.13 on Linux.
  Ruff and wheel build passed. macOS/Windows CI jobs have not been verified locally.
- PyPI's project and 1.4.0 JSON endpoints returned HTTP 404 on 2026-12-18.
  The expected GitHub Marketplace action URL and GitHub 1.4.0 release endpoint
  also returned HTTP 404. The `v1` git ref exists. No publication was attempted.

## Numerical correctness

The existing suite checks some Jacobians against analytical and finite
difference examples and exercises inertia, gravity, and collision calculations.
An independent comparison with Pinocchio, MuJoCo, Drake, or another trusted
robotics library has **not yet been completed**. No cross-library tolerance can
be claimed. Workspace volume and peak torque from `--sweep` are sampled
estimates, not certified global extrema.

## Security and robustness

- The benchmark archive reader originally held a full upstream zip response in
  memory. It now streams in 1 MiB chunks and rejects archives larger than
  512 MiB compressed or 2 GiB unpacked.
- External model files can still consume significant parser, rendering, and
  collision time. The benchmark uses a 120-second worker timeout, but resource
  limits in the product CLI have not been assessed.
- Property-based fuzzing of malformed inputs and a complete unsupported-tag
  inventory remain outstanding. The current results do not justify a broad
  robustness claim.

## Release assessment

**Not ready for v1.5.0.** Complete the 100-model run with actual standalone
robots across all five formats, independently verify numerical outputs, fix
reproducible crashes with regression tests, run all six CI jobs and integrations,
and review license identifiers before requesting release approval.
