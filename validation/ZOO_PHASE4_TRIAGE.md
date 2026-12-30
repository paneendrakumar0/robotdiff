# Model Zoo Phase 4 Compatibility Recovery and Triage

Evaluated 105 targeted representations against commit `cd20ec3fac09085fde3376c02c2d5161227e9ebf` (baseline triage preserved unchanged in `validation/ZOO_FAILURE_TRIAGE.md`).

- **Updated registry physical-robot statuses:** `{'partially_supported': 194, 'passed': 255, 'unresolved': 23, 'unsupported': 17, 'upstream_invalid': 11}`
- **MJCF mesh/capsule inertia rechecks:** 20 representations (`flybody@mjcf` MuJoCo row rechecked after the `kinematics.py` mesh LRU cache optimization; other 19 rows measured at `cd20ec3fac09085fde3376c02c2d5161227e9ebf`)

## Flexiv Rizon4, Franka FR3, and MJCF Mesh/Capsule Inertia Recheck (100 poses vs MuJoCo)

| Representation | Before | After | Mass (kg) | Max Mass Err (kg) | Max CoM Err (m) | MuJoCo Pass |
|---|---|---|---:|---:|---:|:---:|
| `isaac_isaacgym_ant@mjcf` | partial (0.0) | passed (0.91088) | 0.91088 | 3.33e-16 | 4.45e-16 | True |
| `isaac_isaacgym_humanoid@mjcf` | partial (0.0) | partial (40.844021) | 40.844021 | - | - | False |
| `mujoco_humanoid@mjcf` | partial (0.0) | partial (40.844021) | 40.844021 | 7.11e-15 | 4.48e-16 | True |
| `rainbow_robotics_rby1@mjcf_2` | partial (127.565444) | partial (131.270269) | 131.270269 | - | - | False |
| `unitree_h2@mjcf` | partial (67.039757) | passed (71.28785) | 71.28785 | 1.42e-14 | 8.89e-16 | True |
| `flexiv_rizon4@mjcf` | partial (16.295) | passed (18.169882) | 18.169882 | 1.07e-14 | 5.77e-16 | True |
| `flybody@mjcf` | failed (0.000356) | failed (0.000985) | 0.000985 | 8.67e-19 | 6.74e-17 | True |
| `franka_fr3@mjcf` | partial (15.494813) | passed (18.315485) | 18.315485 | 1.07e-14 | 6.74e-16 | True |
| `google_robot@mjcf` | failed (8.855866) | passed (152.75302) | 152.75302 | 9.41e-05 | 8.13e-07 | False |
| `hello_robot_stretch@mjcf` | failed (22.793677) | partial (22.793677) | 22.793677 | 3.55e-15 | 4.94e-16 | True |
| `hello_robot_stretch_3@mjcf` | failed (23.695021) | partial (23.695021) | 23.695021 | 7.11e-15 | 2.80e-07 | False |
| `iit_softfoot@mjcf` | partial (0.937152) | partial (0.937152) | 0.937152 | 1.33e-15 | 9.82e-17 | True |
| `ms_human_700@mjcf` | partial (57.792) | partial (57.792) | 57.792 | 2.43e+00 | 1.34e-02 | False |
| `shadow_dexee@mjcf` | failed (4.139471) | passed (4.139471) | 4.139471 | 8.88e-16 | 9.73e-17 | True |
| `sharpa_wave@mjcf` | failed (1.31511) | passed (1.31511) | 1.31511 | 4.44e-16 | 1.40e-16 | True |
| `stanford_tidybot@mjcf` | failed (69.0879) | partial (69.090505) | 69.090505 | 0.00e+00 | 3.94e-16 | True |
| `the_robot_studio_so101@mjcf` | failed (0.644006) | passed (0.64545) | 0.64545 | 0.00e+00 | 1.27e-16 | True |
| `ufactory_lite6@mjcf` | failed (7.57594) | failed (7.57594) | 7.57594 | 0.00e+00 | 2.29e-16 | True |
| `umi_gripper@mjcf` | partial (0.160162) | partial (1.720288) | 1.720288 | 2.66e-15 | 1.24e-15 | True |
| `wonik_allegro_hand@mjcf` | failed (0.0) | passed (0.644496) | 0.644496 | 2.22e-16 | 8.02e-17 | True |

## Status transitions

| Transition | Count |
|---|---:|
| `partially_supported->partially_supported` | 5 |
| `partially_supported->passed` | 9 |
| `partially_supported->unsupported` | 6 |
| `unresolved->partially_supported` | 12 |
| `unresolved->passed` | 9 |
| `unresolved->unresolved` | 25 |
| `unresolved->unsupported` | 11 |
| `unresolved->upstream_invalid` | 1 |
| `unsupported->unsupported` | 5 |
| `upstream_invalid->passed` | 1 |
| `upstream_invalid->unresolved` | 1 |
| `upstream_invalid->unsupported` | 5 |
| `upstream_invalid->upstream_invalid` | 15 |

