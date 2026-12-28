# Independent numerical validation

Updated: 2026-12-25. Machine-readable measurements are in
[`numerical_results.json`](numerical_results.json),
[`numerical_external_results.json`](numerical_external_results.json),
[`numerical_pinocchio_results.json`](numerical_pinocchio_results.json),
[`numerical_collision_results.json`](numerical_collision_results.json),
[`numerical_workspace_results.json`](numerical_workspace_results.json),
[`numerical_usd_results.json`](numerical_usd_results.json),
[`numerical_floating_base_results.json`](numerical_floating_base_results.json), and
[`numerical_mesh_collision_results.json`](numerical_mesh_collision_results.json).

## Verified comparison

The MuJoCo comparison uses the equivalent local six-joint MJCF arm at
100 deterministic valid configurations (seed 20261223, uniform within 80% of
each declared joint range). It aligns joint names and positions,
world-frame link transforms, a world-frame geometric Jacobian, and gravity
`[0, 0, -9.80665]` m/s². RobotDiff's gravity load is compared with the
negative of MuJoCo's compensation torque. The recorded absolute tolerance is
`1e-9` for every measured quantity, with units in the JSON keys. All recorded
mass, center of mass, forward-kinematic position/rotation, Jacobian, composite
inertia, and gravity-torque errors are below that tolerance. The largest
gravity-torque error was `2.85e-14` N·m; the machine-readable result records
maximum, mean, and RMS error for each quantity.

The 1e-9 threshold is a strict floating-point consistency check for these
equivalent local models; it is not a justified tolerance for dissimilar
upstream descriptions or approximate collision geometry.

## Required expansion

An additional [pinned external comparison](numerical_external_results.json)
ran 100 deterministic configurations each for Dynamixel 2R, Fanuc CRX5iA,
Franka Panda, AgileX Piper, and ANYmal B from MuJoCo Menagerie commit
`c78175e250ba36b0c131b8886bdce64eb77bb22a`. The models cover short and
long serial chains, branched structures, prismatic gripper joints, and a
floating-base quadruped. The free base stayed at its MuJoCo default pose;
moving-base dynamics and six-degree-of-freedom Jacobian columns were not
tested. Each result records maximum, mean, and RMS errors for mass, center of
mass, all link positions and rotations, one body geometric Jacobian, composite
inertia, and static gravity loads. The largest measured gravity-load error
across the five models was `6.40e-14` in the corresponding N or N·m unit.
All metrics passed the `1e-8` absolute consistency tolerance, chosen for
equivalent MJCF inputs and double-precision calculations. The comparison
samples joint positions inside 80% of declared finite ranges; unbounded
revolute joints use ±π/2 and unbounded prismatic joints use ±0.1 m.

The [Pinocchio comparison](numerical_pinocchio_results.json) adds a second
reference implementation and a second format: the local six-DOF URDF arm,
Unitree Go2, and Unitree G1 at 100 seeded valid poses each. A neutral
free-flyer root preserves the URDF root body's inertia in Pinocchio. Both
systems use gravity `[0, 0, -9.80665]` m/s². Link FK position/rotation, a
world-aligned geometric Jacobian, total mass, CoM, and gravity loads passed
`1e-8` absolute tolerance. Maximum, mean, and RMS errors are recorded in the
JSON. The largest observed gravity-load error was `3.56e-14` N·m. The
comparison also checks actuated joint counts and every finite lower/upper
limit against Pinocchio; all 41 sampled actuated joints across the three
models had zero limit error. The Jacobian and link-transform comparisons
exercise joint axes and transform composition over the sampled poses. The
initial unadjusted Pinocchio run differed by up to 0.017 N·m because its default
gravity magnitude is 9.81 m/s²; this was a reference convention mismatch,
not a changed reference result. The final comparison records the explicit
gravity setting and uses an actuated end link for each robot.

An independent [Coal comparison](numerical_collision_results.json) checked
the local URDF arm's cylinder and box collision primitives at 100 seeded
poses. All 15 non-adjacent link pairs were checked at each pose with the same
adjacency/fixed-cluster exclusion convention. The collision-pair sets matched
at every pose, including 28 poses with at least one collision. The maximum
global minimum-clearance difference was `3.18e-5` m (0.032 mm), below the
`1e-4` m tolerance chosen for numerical GJK versus Coal primitive distance
calculations. Mean and RMS errors and per-pose collision pairs are recorded.
Mesh collision geometry and additional robot structures still need independent
collision checks.

The [workspace comparison](numerical_workspace_results.json) reproduced
RobotDiff's 100 seeded joint configurations for the local URDF arm, Unitree
Go2, and Unitree G1, then calculated the same end-link points and joint
gravity loads in Pinocchio. Bounding-box extrema/volume, convex-hull volume,
maximum sampled link reach, and maximum sampled gravity-load magnitudes all
passed the recorded tolerances. The largest hull-volume difference was
`4.45e-16` m³ and the largest sampled gravity-peak difference was
`7.11e-15` in the applicable N or N·m unit. The comparison uses the same
declared bounds, seed, and topological sample order; the FK and gravity
calculations are independent. These are sampled estimates, not guaranteed
global extrema.

The MuJoCo comparisons use equivalent MJCF
files, and the Pinocchio comparisons use equivalent URDF files, so these tests
do not establish arbitrary cross-format equivalence without explicit model
correspondence.

## OpenUSD structural and articulated reference

OpenUSD 26.11 independently validated both the pinned Newton assets and articulated
configurations in [`numerical_usd_results.json`](numerical_usd_results.json):

- **Static & topology checks:** Cartpole's four joint body relationships, axes,
  authored limits, zero-pose positions (`<= 5.96e-10` m), and explicit mass/inertia
  (`<= 4.62e-10`) matched `usd-core`. Its fixed rail omits mass/inertia, triggering
  explicit warnings rather than unverified claims. Four-bar's loop is detected and
  flagged `unsupported_closed_loop_articulation`.
- **Articulated 100-pose sweep (`cartpole.usda`):** [`compare_usd_core.py`](compare_usd_core.py)
  uncovered a kinematic pivot defect where `usd_parser.py` had folded `physics:localPos1` /
  `physics:localRot1` into pre-motion `origin_xyz`/`origin_rpy` instead of applying it
  post-motion. Adding `child_origin_xyz`/`child_origin_rpy` on `Joint` reduced articulated
  error across 100 random poses (including non-unit `cart` scale) to `4.02e-9` m FK
  position, `9.99e-16` FK rotation, `1.11e-15` Jacobian, `1.34e-9` m CoM, `1.34e-9` kg·m²
  composite inertia, and `3.11e-15` N/N·m gravity load against independent `pxr.UsdPhysics`
  traversal (tolerance `1e-5` for IEEE-754 float32 stage attributes).
- **Cross-validated articulated arm (`examples/six_dof_arm/v1.usda`, 100 poses):**
  Matched `pxr.UsdPhysics` within `3.23e-8` m FK, `3.15e-8` Jacobian, and
  `2.18e-6` N·m gravity (float32 USD stage attr precision), and matched Pinocchio 4.1.0
  on the companion `v1.urdf` within `4.60e-13` m FK, `8.67e-13` Jacobian, `9.47e-14` m CoM,
  `1.06e-12` kg·m² inertia, and `1.85e-11` N·m gravity (tolerance `1e-10`).

## Moving floating-base poses (Pinocchio 4.1.0 & MuJoCo 4.2.0)

[`numerical_floating_base_results.json`](numerical_floating_base_results.json) records
100 deterministic randomized $SE(3)$ floating-base plus joint poses per model across
five robots (seed `20261225`, tolerance `1e-8`, world gravity `[0, 0, -9.80665]` m/s²):

| Model | Reference | Velocity frame | Max FK pos (m) | Max FK rot | Max Inertia (kg·m²) | Max Floating Jac | Max Gravity (N·m) |
|---|---|---|---:|---:|---:|---:|---:|
| `six_dof_arm/v1.urdf` | Pinocchio 4.1.0 | `body` | `1.14e-15` | `8.88e-16` | `4.44e-15` | `1.11e-15` | `3.20e-14` |
| `unitree_ros/go2_description.urdf` | Pinocchio 4.1.0 | `body` | `7.11e-16` | `1.22e-15` | `1.11e-15` | `9.99e-16` | `3.00e-15` |
| `unitree_ros/g1_23dof.urdf` | Pinocchio 4.1.0 | `body` | `8.17e-16` | `1.22e-15` | `7.55e-15` | `1.33e-15` | `2.84e-14` |
| `anybotics_anymal_b/anymal_b.xml` | MuJoCo 4.2.0 | `mixed` | `7.29e-16` | `8.88e-16` | `4.88e-15` | `7.22e-16` | `7.99e-15` |
| `boston_dynamics_spot/spot.xml` | MuJoCo 4.2.0 | `mixed` | `6.21e-16` | `7.77e-16` | `2.66e-15` | `9.99e-16` | `8.88e-15` |

Mean and RMS errors are recorded in JSON. During MuJoCo validation, `compute_jacobian` was
updated so floating-base twist columns anchor at the chain's `JointType.FLOATING` child
body (`base` / `body`) rather than `world` when MJCF `<freejoint/>` defines a static root
offset.

## Triangle-mesh and mixed-geometry collision vs. Coal 3.0.3

[`numerical_mesh_collision_results.json`](numerical_mesh_collision_results.json) checks
mesh and mixed primitive+mesh collision detection and per-pair minimum clearance
(`pair_distances`, convex tolerance `1e-4` m):

| Scenario | Poses | Link-pair evals | Max err vs `coal.Convex` (m) | Max delta vs `coal.BVHModelOBBRSS` (m) | False negatives vs BVH |
|---|---:|---:|---:|---:|---:|
| `synthetic/convex_stl_meshes` | 100 | 100 | `1.11e-16` | `1.11e-16` | `0` |
| `synthetic/mixed_primitive_and_mesh_arm` | 100 | 300 | `2.72e-05` | `2.72e-05` | `0` |
| `synthetic/concave_l_bracket_vs_box` | 100 | 100 | `2.78e-17` | `1.02e-01` | `0` |
| `unitree_ros/g1_23dof.urdf` | 50 | 16,250 | `5.15e-05` | `4.70e-02` | `0` |

Unitree G1 contributes 33 Pinocchio explicit collision geometries (`BVHModelOBBRSS` STLs,
spheres, and cylinders; 325 explicit-collision pairs/pose). Note two documented modeling
behaviors: (1) RobotDiff's GJK engine operates on convex hulls of triangle meshes, producing
zero false negatives (`0` misses) and conservative pocket/concavity clearances up to
`0.102` m (synthetic L-bracket) and `0.047` m (G1 concave STLs); (2) `check_self_collisions`
falls back per link to visual geometry when a link omits `<collision>` tags (e.g., G1
`pelvis` / `waist_yaw_fixed_link`), yielding `2,350` visual fallback pair evaluations in
addition to the `16,250` explicit-collision pairs.

RobotDiff's sampled maximum torque and workspace estimates are numerical
samples, not mathematically guaranteed global extrema or reachability proofs.

## Additional pinned MJCF checks (2026-12-28)

The separate Model Zoo branch compared 15 pinned MuJoCo Menagerie MJCF
representations against MuJoCo 4.2.0 at 25 deterministic configurations each.
After correcting the transform of a nonidentity MJCF root body, XArm7 and
LEAP hand passed the same recheck with FK position errors below `1.3e-15` m.
Twelve of 15 MuJoCo comparisons pass. Three remain discrepant: Cassie has
equality constraints outside RobotDiff's tree scope (up to `0.479` m FK and
`6.293` N·m gravity error); Flexiv Rizon4 and Franka FR3 use implicit geometry
mass (up to `1.875` kg and `2.821` kg mass error). The parser now emits explicit
warnings for equality constraints and implicit geometry mass. These inputs
must not be treated as fully supported for the affected calculations. Original
results and targeted rechecks are preserved in the Model Zoo branch under
`validation/zoo_cross_format_results.json` and
`validation/zoo_mjcf_numerical_recheck.json`.

