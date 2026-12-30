# MJCF mesh mass precision recheck

The original 100-configuration comparison against MuJoCo 4.2.0 used an
absolute `1e-8` threshold for every reported quantity. It failed total mass
for Flexiv Rizon4 (`5.695793348081679e-8 kg`) and Franka FR3
(`2.0623364349603435e-8 kg`); Wonik Allegro Hand passed. The complete
original max, mean, and RMS errors are preserved in
[`zoo_mjcf_strict_probe.json`](zoo_mjcf_strict_probe.json).

MuJoCo's compiled `mesh_vert` array is `float32` on both pinned models,
while `body_mass` is `float64`. The two errors each localized to one body:
Flexiv `base` and FR3 `fr3_link0`. Reintegrating the *same upstream mesh*
after converting its vertices through `float32` changed those body masses by
`5.695792570925562e-8 kg` and `2.0623354135551608e-8 kg`, respectively.
The remaining differences from MuJoCo were below `1e-14 kg`. This directly
identifies vertex storage precision as the cause; no upstream model or
reference result was edited.

RobotDiff now applies the compiled mesh vertex precision before integrating
MJCF mesh-derived inertials and retains `float64` for the integration itself.
The new 100-configuration comparison uses the **unchanged** `1e-8` threshold.
All three robots pass. Maximum mass error is `1.0658141036401503e-14 kg`
for Flexiv and FR3 and `2.220446049250313e-16 kg` for Wonik. Maximum
position, rotation, Jacobian, CoM, and gravity-load errors are recorded with
mean and RMS values in
[`zoo_mjcf_strict_recheck_after_float32.json`](zoo_mjcf_strict_recheck_after_float32.json).

These checks cover three distinct physical robots, and Flexiv and FR3 were
already among the earlier independent-reference cohort. They must not be
added to that cohort as new robot identities. The check does not establish
correctness of arbitrary MJCF mesh modes or closed-loop articulation.
