# Independent numerical validation

Updated: 2026-12-25. Machine-readable measurements are in
[`numerical_results.json`](numerical_results.json),
[`numerical_external_results.json`](numerical_external_results.json),
[`numerical_pinocchio_results.json`](numerical_pinocchio_results.json), and
[`numerical_collision_results.json`](numerical_collision_results.json), and
[`numerical_workspace_results.json`](numerical_workspace_results.json), and
[`numerical_usd_results.json`](numerical_usd_results.json).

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

Moving floating-base poses and workspace comparisons on other formats remain open.
The MuJoCo comparisons use equivalent MJCF
files, and the Pinocchio comparisons use equivalent URDF files, so these tests
do not establish arbitrary cross-format equivalence or geometry resolution.

## OpenUSD structural and static reference

OpenUSD 26.11 independently read the two pinned Newton assets in
[`numerical_usd_results.json`](numerical_usd_results.json). Cartpole's four
joint body relationships, axes and authored limits matched; its four rigid
body stage positions at zero pose matched RobotDiff within `6e-10` m after
correcting a scaled-parent joint anchor. Explicit mass and inertia fields
matched within `5e-10` in their units. The fixed rail has no authored mass or
inertia, so RobotDiff's zero placeholders are warned and total physical mass
or inertia cannot be claimed verified. The four-bar's four-joint cycle was
confirmed against OpenUSD; RobotDiff now labels its tree-based kinematics
unsupported. The `passed` flag for four-bar means that detection and
classification matched the reference, not that its FK is correct. These
assets have inline primitives and do not test external mesh resolution.

RobotDiff's sampled maximum torque and workspace estimates are numerical
samples, not mathematically guaranteed global extrema or reachability proofs.
The current numerical evidence is insufficient to establish broad engineering
correctness.
