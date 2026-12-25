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
| Articulated OpenUSD | Partial on cartpole; closed loop unsupported | Newton cartpole (5 links/4 joints) static FK, graph, axes, limits and explicit inertials matched OpenUSD 26.11. Its rail has unspecified mass/inertia. Four-bar (4/4) parses/renders but emits an unsupported closed-loop warning; its tree FK is not validated. |
| URDF joint counts, limits, axes and transforms | Verified on three sampled models | Pinocchio agreed on 41 actuated joint counts/limits; all link transforms and one chain Jacobian per model agreed across 100 poses. Other formats need equivalent structural reference checks. |
| Mesh resolution | Partial | Gen3 Lite's 12 unresolved `package://` mesh paths prevent full geometry validation. |
| FK, Jacobian, inertia, gravity | Verified on sampled MJCF and URDF models | One local and five external MJCF robots at 100 poses each versus MuJoCo; three URDF robots at 100 poses each versus Pinocchio. Floating bases held fixed. |
| Collision and clearance | Verified for sampled primitives | Local URDF arm, 100 poses, compared with Coal: collision pairs matched; max clearance error 0.032 mm. Meshes and other robots untested. |
| Sampled workspace/torque | Verified on three sampled URDF models | Identical 100 seeded poses compared with Pinocchio for bounding box, hull volume, reach, and sampled gravity peaks. No global-extremum guarantee. |
| GitHub Action and code scanning | Verified on same-repository PR | Draft PR #2 tested the failure gate, SARIF, sticky comment, image, artifact; actual fork PR untested. |
| Linux/Windows/macOS package CI | Verified on draft PR #3 at `e925e09`; latest pending | Six hosted jobs passed in [run 51756510797](https://github.com/paneendrakumar0/robotdiff/actions/runs/51756510797); OpenUSD changes are running in [51757764521](https://github.com/paneendrakumar0/robotdiff/actions/runs/51757764521). |

The original 100-entry corpus has 36 passes, 43 expected non-standalone inputs,
18 unsupported entries, two malformed upstream SDF failures, and one Xacro
argument dependency. The seven-entry expansion rerun has six parse/audit/render
passes and one unsupported closed loop; Gen3 Lite also has partial geometry.
Neither count is an estimate
of overall format compatibility.
