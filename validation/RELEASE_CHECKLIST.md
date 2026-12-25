# v1.5.0 release readiness

Updated: 2026-12-25. **Decision: NOT READY.** No release tag or package upload
has been created.

| Gate | Status | Evidence or remaining work |
|---|---|---|
| Baseline 100-model benchmark | Verified on current code | [`normalized_recheck.json`](normalized_recheck.json) retains the same 36/43/1/18/2 status counts as the original run. |
| Expanded standalone robots | Partial | Seven extra parse/audit/render passes; one has unresolved meshes and independent numerical checks are pending. |
| Articulated OpenUSD | Partial | Two Newton assets parse/render; joint semantics and FK lack independent verification. |
| Independent numerical checks | Partial | Six MJCF models × 100 poses passed MuJoCo checks; three URDF models × 100 poses passed Pinocchio FK/gravity and sampled workspace checks; one primitive-only robot × 100 poses passed Coal collision checks. Mesh collision and moving floating-base poses remain pending. |
| Robustness and security | Partial | XML size/depth and optional benchmark memory limits added; broader adversarial inputs and rendering memory budget pending. |
| GitHub Action on real PR | Verified for same-repository PR | [Draft PR #2](GITHUB_INTEGRATION.md) closed without merge; actual fork PR behavior pending. |
| Hosted CI matrix | Verified on `f5068ea` | [Six-job run 51368975022](https://github.com/paneendrakumar0/robotdiff/actions/runs/51368975022) passed Ubuntu 3.10–3.13, Windows 3.12, and macOS 3.12. The new numerical-report commit needs a fresh run. |
| Wheel, sdist, fresh install, MCP, pre-commit | Verified locally on Python 3.11 | Local branch `release/v1.5.0rc1-prep` at `a200f28`; both artifacts built, passed `twine check`, installed fresh, and completed CLI audit. Installed wheel MCP initialization, audit hook, and `pre-commit try-repo` passed. |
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

The version-only candidate branch is a local worktree at
`/home/paneendra/projects/robotdiff-rc1`; it has not been pushed or tagged.
The final rebuilt artifacts are:

| File | SHA-256 |
|---|---|
| `dist/robotdiff-1.5.0rc1-py3-none-any.whl` | `da1349eb82ac45d2cef2ec946ca1e1f237aea2748e99ca4e1b9d28739b24c911` |
| `dist/robotdiff-1.5.0rc1.tar.gz` | `eaa55e40a71aeaf32fa14e4a4f74ac8d160bbf10659258e3ae60b44e900a908e` |

The first candidate test run found a version mismatch between installed
metadata and a hard-coded Python constant. Commit `f5068ea` fixed that on
main; it was cherry-picked into the candidate branch, the artifacts were
rebuilt, and the candidate suite passed 113 tests plus Ruff. Fresh wheel and
sdist installs then reported `1.5.0rc1` correctly.
