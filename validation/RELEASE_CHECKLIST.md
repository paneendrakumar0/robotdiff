# v1.5.0 release readiness

Updated: 2026-12-28. **Decision: CONDITIONALLY READY — AWAITING EXPLICIT APPROVAL FOR TAG / PUBLICATION.**
No release tag (`v1.5.0`), PyPI/TestPyPI upload, or GitHub Marketplace publication has been created.

| Gate | Status | Evidence or remaining work |
|---|---|---|
| Baseline 100-model benchmark | Verified on current code | [`normalized_final.json`](normalized_final.json) retains the exact 36/43/1/18/2 status counts across all reruns. |
| Expanded standalone robots | Partial geometry support | Seven original extra inputs retain their results. The original Gen3 Lite URDF references 12 absent assets; a separately pinned official `ros2_kortex` URDF now parses/renders with zero missing meshes, but its mesh rights need review and its audit reports a zero-mass link plus self-collision. Newton four-bar's closed loop is explicitly unsupported. |
| Articulated OpenUSD | Verified on open trees; closed loop flagged | `cartpole.usda` and `examples/six_dof_arm/v1.usda` × 100 random poses match `pxr.UsdPhysics` (`<= 3.23e-8` m FK, `<= 2.18e-6` N·m gravity) and Pinocchio 4.1.0 (`<= 1.85e-11` vs `v1.urdf`); `boxes_fourbar.usda` emits `unsupported_closed_loop_articulation`. |
| Independent numerical checks | Verified within stated scope; new MJCF limits flagged | Fixed-base MJCF/URDF + moving floating-base (`v1.urdf`, Go2, G1, ANYmal B, Spot × 100 random $SE(3)$ poses, all `<= 3.20e-14`), primitive & STL triangle-mesh Coal 3.0.3 checks (`<= 5.15e-5` m vs `coal.Convex`, Unitree G1 325 pairs/pose, `0` false negatives vs BVH), and OpenUSD 100-pose checks. Additional pinned MJCF checks: 12/15 pass; Cassie equality constraints and Flexiv/FR3 implicit geometry mass are warned as unsupported/partial for affected quantities. |
| Security, limits & render memory | Verified | XML/USD/Xacro/STL/MCP/git bounds, `use_xacro_cli` fork guard, triangle rendering budgets cutting Apptronik Apollo peak RSS from `1,256,940` to `258,172` KiB (`-79.5%`) and Fourier N1 from `1,067,928` to `295,740` KiB (`-72.3%`), plus `tests/test_security_and_action.py`. |
| GitHub Action & fork PRs | Hardened; cross-account live blocker | Draft PR #2 verified gate, SARIF, sticky comment, image, and artifact; workflows enforce `contents: read`, fork PRs disable `use_xacro_cli` & asset pushes (`test_security_and_action.py`). Live cross-account fork PR blocked (`paneendrakumar0` single GitHub account). |
| Hosted CI matrix | Verified on earlier commit; latest commit pending | [Run 52214559543](https://github.com/paneendrakumar0/robotdiff/actions/runs/52214559543) passed all six jobs: Ubuntu 3.10–3.13, Windows 3.12, and `macos-15-intel` 3.12. Latest local suite: `135 passed` + Ruff; hosted rerun is pending. |
| Wheel, sdist, fresh install, MCP, pre-commit | Rebuilt and checked locally | Updated RC `7831040` built both artifacts; `twine check` passed; clean wheel/sdist installs report `1.5.0rc1`; installed wheel JSON audit and MCP initialize/tools/audit passed; `pre-commit try-repo` passed. |
| License and dependencies | Audited; zero copyleft | [`THIRD_PARTY_LICENSES.md`](THIRD_PARTY_LICENSES.md): MIT package + 26 permissive runtime deps; external `NOASSERTION` benchmark repos remain unbundled outside wheel/sdist. |
| TestPyPI and publication | Not authorized | Awaiting explicit release approval. Do not tag, upload to PyPI/TestPyPI, publish to Marketplace, or move `v1` without approval. |

## TestPyPI plan

Once explicit approval is granted, use a scoped TestPyPI token in a protected
environment to upload the inspected `1.5.0rc1` wheel and sdist, install each in
a clean virtual environment from TestPyPI, verify CLI/MCP smoke checks and
checksums, and only then tag/publish `v1.5.0`. No upload is authorized yet.

## Rebuilt release-candidate artifacts (`1.5.0rc1` at `7831040`)

Built cleanly in `/home/paneendra/projects/robotdiff-rc1` (including the
`validation/final-engineering` MJCF parser correction `1fbc74f`, keeping
`1.5.0rc1` package metadata):

| File | SHA-256 |
|---|---|
| `dist/robotdiff-1.5.0rc1-py3-none-any.whl` | `5ed5bea00927cd416b614cef6a4686fde6c7208dec59c79b0d50c0ee76af10e4` |
| `dist/robotdiff-1.5.0rc1.tar.gz` | `152cd6d3078c5859035829611c9fe5a21559a846805f0ff621cb88a1b82d2b4b` |

Both artifacts passed `twine check` and fresh clean-venv installation on CPython
3.11.18. The installed wheel passed CLI JSON audit and `robotdiff-mcp` JSON-RPC
initialization, `tools/list`, and `audit_robot`. The RC source passed 134 tests
and `ruff check .`; `pre-commit try-repo` passed.

