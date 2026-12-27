# Compatibility matrix

Updated: 2026-12-25. Counts refer only to the pinned corpus in
[`manifest.json`](manifest.json) and [`manifest_extra.json`](manifest_extra.json).
`PASS` in the benchmark means parsed, audited, and rendered; it does not mean
the numerical output or all mesh paths were independently validated.

| Capability | Status | Evidence and limit |
|---|---|---|
| URDF standalone parsing/rendering | Verified on sampled models | 3 baseline plus Unitree Go2/G1 and two Kinova models parsed/rendered. Gen3 Lite emitted 12 missing-mesh warnings. |
| Xacro standalone parsing/rendering | Partially supported | 2 baseline models and the extra UR10 passed using the built-in fallback. ROS package-dependent CLI expansion and all Xacro constructs are not established. |
| MJCF standalone parsing/rendering | Verified on sampled models | 28 baseline passes; some upstream fragments are non-standalone. |
| Single-model SDF | Verified on sampled models | 3 baseline passes. |
| Multi-model SDF world analysis | Unsupported | 17 baseline worlds emit `unsupported_multi_model_world`; only one model is analyzed. |
| Articulated OpenUSD | Partial on open trees; closed loop unsupported | Newton cartpole (100 poses) & `six_dof_arm/v1.usda` (100 poses) match `pxr.UsdPhysics` (<= `3.23e-8` m FK, <= `2.18e-6` N·m gravity) and Pinocchio (<= `1.85e-11` on `v1.urdf`); cartpole rail lacks authored mass/inertia. Closed loops emit `unsupported_closed_loop_articulation`. |
| URDF joint counts, limits, axes and transforms | Verified on three sampled models | Pinocchio agreed on 41 actuated joint counts/limits; all link transforms and one chain Jacobian per model agreed across 100 poses. Other formats need equivalent structural reference checks. |
| Mesh resolution | Partial | Gen3 Lite's pinned standalone URDF refers to `package://kortex_description/gen3_lite/meshes/ARM.STL` and related uppercase files. The pinned repository instead contains `arms/gen3_lite/6dof/meshes/arm_link.STL` and related lowercase files. Its 12 unresolved references prevent full geometry validation; they cannot be resolved by adding a ROS package root alone. |
| FK, Jacobian, inertia, gravity | Verified on sampled MJCF, URDF, and OpenUSD models | 1 local + 5 external MJCF robots (fixed base), 3 URDF (Pinocchio) + 2 MJCF (MuJoCo) models across 100 random $SE(3)$ floating-base poses (all <= `3.20e-14`), and 100 articulated poses each for `cartpole.usda` and `v1.usda`. |
| Collision and clearance | Verified for convex hulls & mixed primitives | Primitive arm (100 poses, <= `0.032` mm), convex STLs (`1.11e-16` m), mixed primitives+STL (`2.72e-5` m), concave L-bracket vs `coal.Convex` (`2.78e-17` m), and Unitree G1 (`50` poses, `325` pairs/pose, <= `5.15e-5` m vs `coal.Convex`). Concave STLs use conservative convex hulls (0 false negatives vs BVH; up to `0.102` m / `0.047` m delta). |
| Sampled workspace/torque | Verified on three sampled URDF models | Identical 100 seeded poses compared with Pinocchio for bounding box, hull volume, reach, and sampled gravity peaks. No global-extremum guarantee. |
| GitHub Action and code scanning | Hardened for forks; verified on same-repo PR | Draft PR #2 tested failure gate, SARIF, sticky comment, image, artifact. Workflows enforce `contents: read`; fork PRs disable `use_xacro_cli` and token pushes (verified by unit tests). Cross-account live fork PR blocked on single GitHub account. |
| Linux/Windows/macOS package CI | Verified on draft PR #3 at `4bf2012` | Six hosted jobs passed in [run 51758233209](https://github.com/paneendrakumar0/robotdiff/actions/runs/51758233209): Ubuntu 3.10–3.13, Windows 3.12, and macOS 3.12. |

The original 100-entry corpus has 36 passes, 43 expected non-standalone inputs,
18 unsupported entries, two malformed upstream SDF failures, and one Xacro
argument dependency. The seven-entry expansion rerun has six parse/audit/render
passes and one unsupported closed loop; Gen3 Lite also has partial geometry.
Neither count is an estimate
of overall format compatibility.
