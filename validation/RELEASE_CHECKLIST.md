# v1.5.0 release readiness

Updated: 2026-12-25. **Decision: NOT READY.** No release tag or package upload
has been created.

| Gate | Status | Evidence or remaining work |
|---|---|---|
| Baseline 100-model benchmark | Verified on current code | [`normalized_final.json`](normalized_final.json) retains the same 36/43/1/18/2 status counts as the original run after the OpenUSD fixes. |
| Expanded standalone robots | Partial | All seven extra inputs parse/render, but four-bar is unsupported for closed-loop kinematics; Unitree Go2/G1 passed Pinocchio checks. Kinova Gen3 Lite has unresolved meshes. |
| Articulated OpenUSD | Partial | Cartpole static FK, joint graph/axes/limits, and explicit inertials matched OpenUSD 26.11; its rail mass/inertia are unspecified. Four-bar's closed loop is explicitly unsupported. |
| Independent numerical checks | Partial | Six MJCF models × 100 poses passed MuJoCo checks; three URDF models × 100 poses passed Pinocchio FK/gravity and sampled workspace checks; one primitive-only robot × 100 poses passed Coal collision checks. Mesh collision and moving floating-base poses remain pending. |
| Robustness and security | Partial | XML size/depth, optional benchmark memory limits, and bounded MCP request parsing added; broader adversarial inputs and rendering memory budget pending. |
| GitHub Action on real PR | Verified for same-repository PR | [Draft PR #2](GITHUB_INTEGRATION.md) closed without merge; actual fork PR behavior pending. |
| Hosted CI matrix | Verified on draft PR #3 at `4bf2012` | [Six-job run 51758233209](https://github.com/paneendrakumar0/robotdiff/actions/runs/51758233209) passed Ubuntu 3.10–3.13, Windows 3.12, and macOS 3.12. |
| Wheel, sdist, fresh install, MCP, pre-commit | Verified locally on Python 3.11 | Local branch `release/v1.5.0rc1-prep` through `2d9ea3f`; both rebuilt artifacts passed `twine check`, fresh installation, CLI audit, and version check. The installed wheel passed MCP initialization and hook audit; `pre-commit try-repo` passed on the final candidate. |
| License and dependencies | Pending | `NOASSERTION` model licenses, transitive dependencies, and redistribution terms need review. |
| TestPyPI and publication | Not authorized | Prepare a plan only. Do not upload, tag, or change floating `v1` without explicit approval. |

## TestPyPI plan

Build a local `1.5.0rc1` wheel and source distribution, install each into a
fresh environment, and run CLI/MCP/pre-commit smoke tests. Review metadata,
dependencies, and license notices. Once all release gates pass, request explicit
approval for a TestPyPI upload. Use a scoped TestPyPI token in a protected
environment, upload the exact inspected artifacts, install them from TestPyPI
in a fresh environment, and record the artifact hashes and smoke-test outputs.
No upload is authorized at this stage.

## Local release-candidate artifacts

The candidate branch is a local worktree at
`/home/paneendra/projects/robotdiff-rc1`; it has not been pushed or tagged.
The final rebuilt artifacts are:

| File | SHA-256 |
|---|---|
| `dist/robotdiff-1.5.0rc1-py3-none-any.whl` | `d9b463baa0b502baab5e13398a376c29efb39734b7e2b66364e89f46bd6aa6a6` |
| `dist/robotdiff-1.5.0rc1.tar.gz` | `83ede1f8a287d2f970537cd6994616da67f3e385c8cec047b893dbaf7bfae388` |

The first candidate test run found a version mismatch between installed
metadata and a hard-coded Python constant. Commit `f5068ea` fixed that on
main; it was cherry-picked into the candidate branch, the artifacts were
rebuilt with the validation commits, and the candidate suite passed 118 tests
plus Ruff. Fresh wheel and sdist installs then reported `1.5.0rc1` correctly.
