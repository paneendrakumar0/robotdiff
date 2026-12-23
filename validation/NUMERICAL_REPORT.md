# Independent numerical validation

Date: 2026-12-23. Machine-readable measurements are in
[`numerical_results.json`](numerical_results.json).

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

Pinocchio and independent collision checks have not been run. Moving
floating-base poses and independent workspace sampling remain open. The
comparison uses equivalent MJCF files, so it does not validate cross-format
equivalence or geometry resolution for all formats.

RobotDiff's sampled maximum torque and workspace estimates are numerical
samples, not mathematically guaranteed global extrema or reachability proofs.
The current numerical evidence is insufficient to establish broad engineering
correctness.
