# RobotDiff Compatibility Matrix & Known Limitations

> **Historical evidence:** The corpus and cross-format measurements below cite
> commits `2971c4258fce` and `594a154381b4`. Neither is the v1.5.1 candidate.
> Format capability descriptions remain useful, but outcome counts are not
> candidate-specific measurements until rerun.

Updated: 2026-12-30. Combines the Core PR #3 capability baseline ([`manifest.json`](manifest.json), [`manifest_extra.json`](manifest_extra.json)) with the Model Zoo **645-representation full-corpus evaluation** (commit `2971c42`, cross-format commit `594a154`).

---

## 1. Unified Capability & Core Matrix

| Capability | Status | Evidence and limit |
|---|---|---|
| URDF standalone parsing/rendering | Verified | Core baseline + **189 / 225 (`84.0%`)** Zoo representations working (`142` passed, `47` partial); remaining `33` unresolved are >`250 MiB` monoliths, timeouts, or symlinks/submodules. |
| Xacro standalone parsing/rendering | Supported via ROS CLI or built-in fallback | Pure-Python AST evaluator supports `insert_block` forwarding, `load_yaml`, namespaced includes, slices, `math.*`, and string methods. **219 / 259 (`84.6%`)** Zoo Xacros work (`80` passed, `139` fallback/partial); `14` zero-link macro fragments are classified `unsupported`; external cross-repo ROS pkgs (`13`) remain `unresolved`. |
| MJCF standalone parsing/rendering | Verified for open trees + mesh/capsule inertia | **79 / 109 (`72.5%`)** Zoo MJCFs work (`74` passed, `5` partial) including mesh/capsule/joint-pivot inertia (`float32` vertex fidelity). **29** closed-loop `<equality>` models stay explicitly `unsupported`. |
| Single-model & Multi-model SDF | Partial (`65.3%` single-model) | **32 / 49 (`65.3%`)** Zoo SDFs work (`16` passed, `16` partial). `17` Core + `3` Zoo multi-model worlds emit `unsupported_multi_model_world`; `3` PR2 SDF `screw` joints remain `unsupported`; `10` Zoo + `2` Core upstream XML/float syntax errors rejected as `upstream_invalid`. |
| Articulated OpenUSD | Partial on open trees; closed loop unsupported | Newton `cartpole.usda` & `examples/six_dof_arm/v1.usda` (`100` poses) match `pxr.UsdPhysics` (`<= 3.23e-8` m FK, `<= 2.18e-6` N·m gravity) and Pinocchio (`<= 1.85e-11` on `v1.urdf`); `boxes_fourbar.usda` emits `unsupported_closed_loop_articulation`. Zoo includes `2` partially supported and `1` upstream-invalid `.usda` (`66.7%`); arbitrary binary `.usd`/`.usdc` remains outside verified open-tree scope. |
| Kinematics, Jacobian, inertia, gravity | Verified across `124` Zoo robots + Core sets | See [`NUMERICAL_REPORT.md`](NUMERICAL_REPORT.md) and [`NUMERICAL_REPORT_100.md`](NUMERICAL_REPORT_100.md): `111 / 124` robots pass every applicable check (`<= 1e-8` kinematics/inertia/gravity; `<= 2e-4` m Coal clearance), including `57` moving floating-base $SE(3)$ robots. |
| Collision and clearance (GJK) | Verified for primitives & mesh convex hulls | Core convex/mixed/L-bracket/Unitree G1 (`325` pairs/pose, `<= 5.15e-5` m vs `coal.Convex`, `0` false negatives vs `coal.BVHModelOBBRSS`) plus **`152 / 152` Coal clearance** and **`143 / 152` collision agreement** across Zoo targets (`<= 5.56e-5` m). Concave STLs use conservative convex hulls. |
| GitHub Action, SARIF & Pre-commit | Verified (same-repo PR #2 + external fork PR #8) | Draft PR #2 verified failure gate, SARIF upload, sticky comment, inline image, artifact. External fork PR #8 (`paneendrakumar976` -> `paneendrakumar0`) verified `Contents: read`, skipped asset push/PR comment HTTP 403, and `robotdiff-report` artifact ([52784924246](https://github.com/paneendrakumar0/robotdiff/actions/runs/52784924246)) plus fail-closed `use_xacro_cli=False` rejection on out-of-workspace `xacro.load_yaml` ([52785969972](https://github.com/paneendrakumar0/robotdiff/actions/runs/52785969972)). |
| Linux / Windows / macOS CI | Verified across 6-job matrix | Core `9ba1493` passed [Run 52252213107](https://github.com/paneendrakumar0/robotdiff/actions/runs/52252213107) (`ubuntu` 3.10–3.13, `windows` 3.12, `macos-15-intel` 3.12); Phase 6 re-verifies PR #4 and PR #5 after integration. |

---

## 2. Explicit Scope Boundaries (`645`-Representation Corpus)

RobotDiff rejects or flags unsupported constructs rather than silently mis-modeling dynamics:

1. **MJCF Closed-Loop Equality Constraints (`29` Zoo `unsupported`):** Models using `<equality>` constraints emit `unsupported_mjcf_equality_constraints`.
2. **Zero-Link Xacro Macro Fragments (`14` Zoo `unsupported`):** Standalone macro libraries without instantiated links are classified `unsupported`, never counted as instantiated robots.
3. **SDF `screw` Joints (`3` Zoo `unsupported`):** `PR2`, `PR2_SDF17`, and `PR2_Gripper` fail cleanly with `Unsupported SDF joint type 'screw'`.
4. **Multi-Model SDF Worlds (`3` Zoo `unsupported`, `17` Core baseline):** Emit `unsupported_multi_model_world`.
5. **External Cross-Repo ROS Packages (`13` Zoo `unresolved`):** Uninstalled `summit_xl_description`, `robotnik_sensors`, `pal_urdf_utils`, `realsense2_description`, `irobot_create_description`, `ros_components_description`, `staubli_rx160_support`, plus 4 cross-repo `neobotix` includes remain `unresolved` offline.
6. **Storage Security / Timeout Limits (`35` Zoo `unresolved`):** `17` `elephantrobotics/mycobot_ros` `120 s` timeouts (`>250 MiB` archive), `12` >`250 MiB` / cache budget rejections (`doosan`, `unitree_ros`/`pal`, `rubicon`), and `6` Git submodule/symlink blocks.
7. **Upstream Source Defects (`15` Zoo `upstream_invalid`, `2` Core `FAIL`):** Unmodified upstream malformed XML comments, undeclared prefixes, 3-float RGBA/diffuse, trailing commas/quotes, empty models, or cyclic transforms.
8. **OpenUSD Articulation Scope:** Validated on specific ASCII `.usda` & Newton examples rather than arbitrary USD simulation graphs.
