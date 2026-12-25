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
| Hosted CI matrix | Verified on draft PR #3 at `e925e09`; latest run pending | [Six-job run 51756510797](https://github.com/paneendrakumar0/robotdiff/actions/runs/51756510797) passed Ubuntu 3.10–3.13, Windows 3.12, and macOS 3.12. The OpenUSD changes are running in [51757764521](https://github.com/paneendrakumar0/robotdiff/actions/runs/51757764521). |
| Wheel, sdist, fresh install, MCP, pre-commit | Verified locally on Python 3.11 | Local branch `release/v1.5.0rc1-prep` through `fa8f7b4`; both artifacts built, passed `twine check`, installed fresh, and completed CLI audit. Installed wheel MCP initialization, audit hook, and `pre-commit try-repo` passed. |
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
| `dist/robotdiff-1.5.0rc1-py3-none-any.whl` | `55c1b9329eccce04cf96c973eea60da283d3ea7473e58e21efe57d729897af03` |
| `dist/robotdiff-1.5.0rc1.tar.gz` | `e5d58c154b279130aaed24bb88f94429f4f85bf8217051a42f11081c0520b87f` |

The first candidate test run found a version mismatch between installed
metadata and a hard-coded Python constant. Commit `f5068ea` fixed that on
main; it was cherry-picked into the candidate branch, the artifacts were
rebuilt with the validation commits, and the candidate suite passed 117 tests
plus Ruff. Fresh wheel and
sdist installs then reported `1.5.0rc1` correctly.
