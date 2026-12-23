# Compatibility matrix

Date: 2026-12-23. Counts refer only to the pinned corpus in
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
| Articulated OpenUSD | Verified on two assets | Newton cartpole (5 links/4 joints) and four-bar (4/4) parsed/rendered. General composition, references, and broad articulation compatibility are untested. |
| Mesh resolution | Partial | Gen3 Lite's 12 unresolved `package://` mesh paths prevent full geometry validation. |
| FK, Jacobian, inertia, gravity | Verified on sampled MJCF models | One local and five pinned external robots, 100 poses each, compared with MuJoCo. Floating base held fixed. |
| Collision and clearance | Untested independently | No equivalent independent collision library comparison. |
| Sampled workspace/torque | Approximation | No global-extremum guarantee; independent workspace sampling comparison pending. |
| GitHub Action and code scanning | Verified on same-repository PR | Draft PR #2 tested the failure gate, SARIF, sticky comment, image, artifact; actual fork PR untested. |
| Linux/Windows/macOS package CI | Verified on current pushed main | Six hosted jobs passed in [run 51366113901](https://github.com/paneendrakumar0/robotdiff/actions/runs/51366113901) at `b54af23`. |

The original 100-entry corpus has 36 passes, 43 expected non-standalone inputs,
18 unsupported entries, two malformed upstream SDF failures, and one Xacro
argument dependency. The seven-entry expansion has seven parse/audit/render
passes, including partial geometry on Gen3 Lite. Neither count is an estimate
of overall format compatibility.
