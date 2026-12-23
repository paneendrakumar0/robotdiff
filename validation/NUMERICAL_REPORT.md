# Independent numerical validation

Date: 2026-12-23. Machine-readable measurements are in
[`numerical_results.json`](numerical_results.json).

## Verified comparison

The existing MuJoCo comparison uses the equivalent local six-joint MJCF arm at
three deterministic configurations. It aligns joint names and positions,
world-frame link transforms, a world-frame geometric Jacobian, and gravity
`[0, 0, -9.80665]` m/s². RobotDiff's gravity load is compared with the
negative of MuJoCo's compensation torque. The recorded absolute tolerance is
`1e-9` for every measured quantity, with units in the JSON keys. All recorded
mass, center of mass, forward-kinematic position/rotation, Jacobian, composite
inertia, and gravity-torque errors are below that tolerance.

The 1e-9 threshold is a strict floating-point consistency check for these
equivalent local models; it is not a justified tolerance for dissimilar
upstream descriptions or approximate collision geometry.

## Required expansion

The requested five structurally different robots and 100 valid configurations
per robot have **not** been compared. Pinocchio and independent collision
checks have not been run. Prismatic, continuous, branched, and floating-base
cases have no completed independent reference comparison. No independent
workspace sampling comparison exists. Maximum, mean, and RMS errors across
the requested model set cannot yet be reported.

RobotDiff's sampled maximum torque and workspace estimates are numerical
samples, not mathematically guaranteed global extrema or reachability proofs.
The current numerical evidence is insufficient to establish broad engineering
correctness.
