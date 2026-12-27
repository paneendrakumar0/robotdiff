# v1.5.0 release readiness

Updated: 2026-12-27. **Decision: CONDITIONALLY READY — AWAITING EXPLICIT APPROVAL FOR TAG / PUBLICATION.**
No release tag (`v1.5.0`), PyPI/TestPyPI upload, or GitHub Marketplace publication has been created.

| Gate | Status | Evidence or remaining work |
|---|---|---|
| Baseline 100-model benchmark | Verified on current code | [`normalized_final.json`](normalized_final.json) retains the exact 36/43/1/18/2 status counts across all reruns. |
| Expanded standalone robots | Partial geometry support | Seven extra inputs (`manifest_extra.json`) parsed/rendered; Gen3 Lite's pinned URDF references 12 asset paths absent from its own repository, so ROS package mapping alone cannot complete its geometry. Newton four-bar's closed loop is explicitly unsupported. |
| Articulated OpenUSD | Verified on open trees; closed loop flagged | `cartpole.usda` and `examples/six_dof_arm/v1.usda` × 100 random poses match `pxr.UsdPhysics` (`<= 3.23e-8` m FK, `<= 2.18e-6` N·m gravity) and Pinocchio 4.1.0 (`<= 1.85e-11` vs `v1.urdf`); `boxes_fourbar.usda` emits `unsupported_closed_loop_articulation`. |
| Independent numerical checks | Verified across Phase 2 | Fixed-base MJCF/URDF + moving floating-base (`v1.urdf`, Go2, G1, ANYmal B, Spot × 100 random $SE(3)$ poses, all `<= 3.20e-14`), primitive & STL triangle-mesh Coal 3.0.3 checks (`<= 5.15e-5` m vs `coal.Convex`, Unitree G1 325 pairs/pose, `0` false negatives vs BVH), and OpenUSD 100-pose checks. |
| Security, limits & render memory | Verified | XML/USD/Xacro/STL/MCP/git bounds, `use_xacro_cli` fork guard, triangle rendering budgets cutting Apptronik Apollo peak RSS from `1,256,940` to `258,172` KiB (`-79.5%`) and Fourier N1 from `1,067,928` to `295,740` KiB (`-72.3%`), plus `tests/test_security_and_action.py`. |
| GitHub Action & fork PRs | Hardened; cross-account live blocker | Draft PR #2 verified gate, SARIF, sticky comment, image, and artifact; workflows enforce `contents: read`, fork PRs disable `use_xacro_cli` & asset pushes (`test_security_and_action.py`). Live cross-account fork PR blocked (`paneendrakumar0` single GitHub account). |
| Hosted CI matrix | Verified across all 6 jobs | [Run 52131347101](https://github.com/paneendrakumar0/robotdiff/actions/runs/52131347101) at `a535ded` passed Ubuntu 3.10–3.13, Windows 3.12, and `macos-15-intel` 3.12 (`130 tests + Ruff`). |
| Wheel, sdist, fresh install, MCP, pre-commit | Verified on rebuilt `1.5.0rc1` | `twine check` PASSED on both rebuilt artifacts from RC `1d094e3`; fresh venv installs tested `robotdiff --version` (`1.5.0rc1`), JSON audit, SARIF diff, `robotdiff-mcp` stdio handshake/tools, and `pre-commit try-repo` (`Passed`). |
| License and dependencies | Audited; zero copyleft | [`THIRD_PARTY_LICENSES.md`](THIRD_PARTY_LICENSES.md): MIT package + 26 permissive runtime deps; external `NOASSERTION` benchmark repos remain unbundled outside wheel/sdist. |
| TestPyPI and publication | Not authorized | Awaiting explicit release approval. Do not tag, upload to PyPI/TestPyPI, publish to Marketplace, or move `v1` without approval. |

## TestPyPI plan

Once explicit approval is granted, use a scoped TestPyPI token in a protected
environment to upload the inspected `1.5.0rc1` wheel and sdist, install each in
a clean virtual environment from TestPyPI, verify CLI/MCP smoke checks and
checksums, and only then tag/publish `v1.5.0`. No upload is authorized yet.

## Rebuilt release-candidate artifacts (`1.5.0rc1` at `1d094e3`)

Built cleanly in `/home/paneendra/projects/robotdiff-rc1` (synchronized with
`validation/final-engineering` through `35cfa5f`, keeping `1.5.0rc1` package
metadata):

| File | SHA-256 |
|---|---|
| `dist/robotdiff-1.5.0rc1-py3-none-any.whl` | `e1ccf9a1f6496473092b0f69ff4277999e2ccb551e76b129fed06f131a5bb664` |
| `dist/robotdiff-1.5.0rc1.tar.gz` | `fbebdee500ce3e7f1d7191b24cd25295f3703a0f2222e5c7c00baffca2539f32` |

Both artifacts passed `twine check`, fresh clean-venv installation on CPython
3.11.18, CLI audit/diff/SARIF checks, `robotdiff-mcp` JSON-RPC initialization and
`audit_robot` call, and `pre-commit try-repo . robotdiff-audit`, alongside 130
passing tests and `ruff check .` clean.

