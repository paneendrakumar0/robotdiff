# v1.5.0 release readiness

Date: 2026-12-23. **Decision: NOT READY.** No release tag or package upload
has been created.

| Gate | Status | Evidence or remaining work |
|---|---|---|
| Baseline 100-model benchmark | Verified on current code | [`normalized_recheck.json`](normalized_recheck.json) retains the same 36/43/1/18/2 status counts as the original run. |
| Expanded standalone robots | Partial | Seven extra parse/audit/render passes; one has unresolved meshes and independent numerical checks are pending. |
| Articulated OpenUSD | Partial | Two Newton assets parse/render; joint semantics and FK lack independent verification. |
| Independent numerical checks | Partial | One local and five pinned external MJCF robots at 100 poses each passed MuJoCo checks. Pinocchio, independent collision and workspace comparisons, and moving floating-base poses remain pending. |
| Robustness and security | Partial | XML size/depth and optional benchmark memory limits added; broader adversarial inputs and rendering memory budget pending. |
| GitHub Action on real PR | Verified for same-repository PR | [Draft PR #2](GITHUB_INTEGRATION.md) closed without merge; actual fork PR behavior pending. |
| Hosted CI matrix | Verified on `b54af23` | [Six-job run 51366113901](https://github.com/paneendrakumar0/robotdiff/actions/runs/51366113901) passed Ubuntu 3.10–3.13, Windows 3.12, and macOS 3.12. |
| Wheel, sdist, fresh install, MCP, pre-commit | Partial | Prior wheel/CLI and pre-commit checks passed; v1.5.0rc1 artifacts and installed MCP recheck pending. |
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
