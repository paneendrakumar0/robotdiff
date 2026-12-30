# RobotDiff Compatibility Matrix & Known Limitations

This document summarizes supported features, verified real-robot format coverage across **645 Model Zoo descriptions**, and remaining documented boundaries as of commit `594a154` (benchmark evidence `2971c42`).

---

## 1. Format Support Matrix

| Capability | URDF (`225`) | Xacro (`259`) | MJCF (`109`) | SDF (`49`) | OpenUSD (`3` Zoo + `7` Core) |
|---|---|---|---|---|---|
| Tree Kinematics (`FIXED`, `REVOLUTE`, `CONTINUOUS`, `PRISMATIC`, `FLOATING`, `BALL`, `PLANAR`, `UNIVERSAL`) | Yes | Yes | Yes | Yes | Partial (ASCII `.usda`; binary via `pxr`) |
| Inertial & Composite CoM/Inertia Tensor | Yes | Yes | Yes (analytic + mesh `legacy\|exact\|convex\|shell` + `fromto`) | Yes | Partial (when `PhysicsMassAPI` authored) |
| Parent `package://` / Relative Mesh Resolution | Yes (recursive workspace climb) | Yes (`$(find ...)` + workspace climb) | Yes (`compiler meshdir` / `<asset>`) | Yes (`model://` resolution) | Limited |
| Zero-ROS Fallback Expansion | N/A | Yes (AST whitelist: `insert_block`, `load_yaml`, namespaced includes, slices, `math.*`) | N/A | N/A | N/A |
| Tree Self-Collision & GJK Clearance | Yes | Yes | Yes | Yes | Partial |
| Full-Corpus Working Rate (`passed` + `partially_supported`) | **189 / 225** (`84.0%`) | **219 / 259** (`84.6%`) | **79 / 109** (`72.5%`) | **32 / 49** (`65.3%`) | **2 / 3** Zoo (`66.7%`); `+2` Core articulations |

---

## 2. Explicit Scope Boundaries & Unresolved Causes

RobotDiff rejects or flags unsupported constructs rather than silently mis-modeling dynamics:

1. **MJCF Closed-Loop Equality Constraints (`29` models `unsupported`):**
   Models using `<equality>` constraints (e.g., `franka_emika_panda@mjcf` gripper finger coupling, four-bar parallel linkages, closed-chain quadrupeds/humanoids) emit `unsupported_mjcf_equality_constraints` and are classified `unsupported` because loop constraints exceed open-tree kinematics.
2. **Zero-Link Xacro Macro Fragments (`14` entries `unsupported`):**
   Reusable helper `.xacro` files defining `<xacro:macro>` templates without an instantiated `<link>` are explicitly classified `unsupported` so dependency libraries do not inflate pass counts.
3. **SDF `screw` Joints (`3` entries `unsupported`):**
   `PR2`, `PR2_SDF17`, and `PR2_Gripper` expose SDF `screw` joints, which remain explicitly rejected (`ParseError: Unsupported SDF joint type 'screw'`).
4. **Multi-Model SDF Worlds (`3` Zoo entries `unsupported`, `17` Core `REPORT.md` entries):**
   Worlds containing multiple top-level models/includes emit `unsupported_multi_model_world` because multi-body simulation interaction exceeds single-robot tree analysis.
5. **External Cross-Repo ROS Package Dependencies (`13` Xacro entries `unresolved`):**
   Descriptions referencing uninstalled external ROS packages outside the pinned repository (e.g., `summit_xl_description`, `robotnik_sensors`, `pal_urdf_utils`, `realsense2_description`, `irobot_create_description`, `ros_components_description`, `staubli_rx160_support`, plus 4 `neobotix` models with missing cross-repo macros) remain `unresolved` under zero-ROS operation.
6. **Storage Security / Timeout Limits (`35` entries `unresolved`):**
   - `17` `elephantrobotics/mycobot_ros` models exceed the `120 s` worker Git checkout timeout (streamed archive verification exceeds `250 MiB`: `251.9 MB`).
   - `12` oversized monolithic repos (`doosan_robots` 9x `373 MB` + 1x cache ceiling, `2` x `280.9 MB` `unitree_ros`/`pal` entries, `1` `rubicon@sdf` >`250 MiB` archive) are cleanly blocked by the `250 MiB` / cache storage safety budget.
   - `6` repos containing Git submodules (`2`) or symlinks (`3` `solo`/`nextage` + tree links) are rejected by `ModelCache` security preflight.
7. **Upstream Source Defects (`15` entries `upstream_invalid`):**
   Malformed comments (`--`), undeclared `drake:` XML prefixes, 3-float `<color rgba>`/`<diffuse>`, dangling commas/quotes (`0.707107,`, `0.1"`), missing `<model>` blocks, empty SDF/URDF files, and cyclic/non-finite transforms are left unmodified and reported verbatim.
8. **OpenUSD Articulated Coverage (`3` Zoo + `2` Core models):**
   Articulated USD support is validated on specific `.usda` scenes and Newton assets (`cartpole`, `fourbar` in Core `results_extra.json`; `2` partially supported and `1` syntax-invalid in Zoo) rather than arbitrary binary `.usd`/`.usdc` simulation graphs.
