# Model Zoo License and Asset Rights Audit

Reviewed all **85** previously flagged physical robots (**100** representations across **34** pinned upstream repositories) at description, visual mesh, collision mesh, texture, and manufacturer-terms level.

## Governance policy

- **Metadata indexing:** Registry identifiers, revisions, and license metadata remain searchable offline (`robotdiff models list/search/info`).
- **Automatic upstream download:** Blocked (`auto_download_allowed: false`) wherever upstream rights are uncertain (`TODO`/`NOASSERTION`/missing `LICENSE`), non-commercial (`CC-BY-NC*`), no-derivatives (`CC-BY-ND*`), or governed by restrictive manufacturer CAD/graphical terms (`Universal Robots Graphical T&Cs`, `KHI CAD Data Disclaimer`, mixed OEM provenance).
- **Asset redistribution:** Disabled (`redistribution_allowed: false`) on all restricted/uncertain models; zero third-party meshes or descriptions are bundled into `robotdiff` wheels or source distributions.

## Audit summary

| Disposition | Physical robots (of 85) | Reps (of 100) | Auto-download | Redistribution |
|---|---:|---:|---|---|
| Cleared permissive/copyleft after pinned evidence | 44 | 50 | Allowed | Permitted with attribution/sharealike |
| Restricted (NC / ND / OEM T&Cs / uncertain) | 41 | 50 | Blocked (`--accept-restricted-license` opt-in) | Prohibited (`false`) |

## Per-robot disposition (all 85 reviewed robots)

| Physical robot | Description | Visual/Collision/Texture | Auto-dl | Redist | Note |
|---|---|---|---|---|---|
| `kuka_iiwa_14` | BSD-3-Clause (Drake/CSAIL per-folder LICENSE.TXT) | Mixed OEM CAD provenance (NOASSERTION at OEM level) | **blocked** | **no** | Mixed OEM mesh provenance; auto-download blocked pending opt-in |
| `pal_tiago` | Apache-2.0 | Apache-2.0 | yes | yes | PAL Robotics S.L. (Apache License 2.0) |
| `ufactory_xarm7` | BSD-3-Clause | BSD-3-Clause | yes | yes | Copyright (c) 2023 Trossen Robotics (root LICENSE BSD-3-Clause) |
| `universal_robots_ur10` | BSD-3-Clause | Universal Robots A/S Graphical Documentation T&Cs | **blocked** | **no** | Manufacturer UR Graphical T&Cs prohibit unrestricted auto-download |
| `wonik_allegro_hand` | BSD-3-Clause (Drake/CSAIL per-folder LICENSE.TXT) | Mixed OEM CAD provenance (NOASSERTION at OEM level) | **blocked** | **no** | Mixed OEM mesh provenance; auto-download blocked pending opt-in |
| `hello_robot_stretch` | CC-BY-NC-SA-4.0 | CC-BY-NC-SA-4.0 | **blocked** | **no** | Non-commercial CC-BY-NC-SA-4.0 terms; auto-download disabled |
| `uc_berkeley_humanoid` | BSD-3-Clause (declared in README/package.xml; LICENSE missing) | Uncertain (no LICENSE file in repo) | **blocked** | **no** | Automatic download blocked: LICENSE text missing at pinned commit |
| `ufactory_lite6` | BSD-3-Clause | BSD-3-Clause | yes | yes | Copyright (c) 2018 UFACTORY Inc. (root LICENSE BSD-3-Clause) |
| `unitree_a1` | BSD-3-Clause | BSD-3-Clause | yes | yes | HangZhou YuShu TECHNOLOGY CO.,LTD. (Unitree Robotics, BSD-3-Clause) |
| `unitree_go1` | BSD-3-Clause | BSD-3-Clause | yes | yes | HangZhou YuShu TECHNOLOGY CO.,LTD. (Unitree Robotics, BSD-3-Clause) |
| `unitree_h1` | BSD-3-Clause | BSD-3-Clause | yes | yes | HangZhou YuShu TECHNOLOGY CO.,LTD. (Unitree Robotics, BSD-3-Clause) |
| `unitree_z1` | BSD-3-Clause | BSD-3-Clause | yes | yes | HangZhou YuShu TECHNOLOGY CO.,LTD. (Unitree Robotics, BSD-3-Clause) |
| `universal_robots_ur10e` | BSD-3-Clause | Universal Robots A/S Graphical Documentation T&Cs | **blocked** | **no** | Manufacturer UR Graphical T&Cs prohibit unrestricted auto-download |
| `universal_robots_ur3` | BSD-3-Clause | Universal Robots A/S Graphical Documentation T&Cs | **blocked** | **no** | Manufacturer UR Graphical T&Cs prohibit unrestricted auto-download |
| `universal_robots_ur3e` | BSD-3-Clause | Universal Robots A/S Graphical Documentation T&Cs | **blocked** | **no** | Manufacturer UR Graphical T&Cs prohibit unrestricted auto-download |
| `universal_robots_ur5` | BSD-3-Clause | Universal Robots A/S Graphical Documentation T&Cs | **blocked** | **no** | Manufacturer UR Graphical T&Cs prohibit unrestricted auto-download |
| `universal_robots_ur5e` | BSD-3-Clause | Universal Robots A/S Graphical Documentation T&Cs | **blocked** | **no** | Manufacturer UR Graphical T&Cs prohibit unrestricted auto-download |
| `willow_garage_pr2` | NOASSERTION (unlicensed aggregator) | NOASSERTION | **blocked** | **no** | Unlicensed third-party aggregator; auto-download blocked |
| `unitree_aliengo` | BSD-3-Clause | BSD-3-Clause | yes | yes | HangZhou YuShu TECHNOLOGY CO.,LTD. (Unitree Robotics, BSD-3-Clause) |
| `unitree_b1` | BSD-3-Clause | BSD-3-Clause | yes | yes | HangZhou YuShu TECHNOLOGY CO.,LTD. (Unitree Robotics, BSD-3-Clause) |
| `unitree_laikago` | BSD-3-Clause | BSD-3-Clause | yes | yes | HangZhou YuShu TECHNOLOGY CO.,LTD. (Unitree Robotics, BSD-3-Clause) |
| `universal_ur12e` | BSD-3-Clause | Universal Robots A/S Graphical Documentation T&Cs | **blocked** | **no** | Manufacturer UR Graphical T&Cs prohibit unrestricted auto-download |
| `universal_ur15` | BSD-3-Clause | Universal Robots A/S Graphical Documentation T&Cs | **blocked** | **no** | Manufacturer UR Graphical T&Cs prohibit unrestricted auto-download |
| `universal_ur16e` | BSD-3-Clause | Universal Robots A/S Graphical Documentation T&Cs | **blocked** | **no** | Manufacturer UR Graphical T&Cs prohibit unrestricted auto-download |
| `universal_ur18` | BSD-3-Clause | Universal Robots A/S Graphical Documentation T&Cs | **blocked** | **no** | Manufacturer UR Graphical T&Cs prohibit unrestricted auto-download |
| `universal_ur20` | BSD-3-Clause | Universal Robots A/S Graphical Documentation T&Cs | **blocked** | **no** | Manufacturer UR Graphical T&Cs prohibit unrestricted auto-download |
| `universal_ur30` | BSD-3-Clause | Universal Robots A/S Graphical Documentation T&Cs | **blocked** | **no** | Manufacturer UR Graphical T&Cs prohibit unrestricted auto-download |
| `universal_ur7e` | BSD-3-Clause | Universal Robots A/S Graphical Documentation T&Cs | **blocked** | **no** | Manufacturer UR Graphical T&Cs prohibit unrestricted auto-download |
| `fetch_robotics_fetch` | CC-BY-NC-SA-4.0 | CC-BY-NC-SA-4.0 | **blocked** | **no** | Non-commercial CC-BY-NC-SA-4.0 terms; auto-download disabled |
| `oli` | Apache-2.0 | Apache-2.0 | yes | yes | LimX Dynamics (root Apache-2.0 LICENSE; package.xml left TODO) |
| `nasa_valkyrie` | NOASSERTION | NOASSERTION | **blocked** | **no** | Missing LICENSE text in mirror repository; auto-download blocked |
| `abb_yumi_irb14000` | NOASSERTION (unlicensed aggregator) | NOASSERTION | **blocked** | **no** | Unlicensed third-party aggregator; auto-download blocked |
| `barrett_hand` | NOASSERTION | NOASSERTION | **blocked** | **no** | Unlicensed archive repository; auto-download blocked |
| `boston_dynamics_atlas` | BSD-3-Clause (Drake/CSAIL per-folder LICENSE.TXT) | Mixed OEM CAD provenance (NOASSERTION at OEM level) | **blocked** | **no** | Mixed OEM mesh provenance; auto-download blocked pending opt-in |
| `gene01` | CC-BY-NC-4.0 | CC-BY-NC-4.0 | **blocked** | **no** | Non-commercial CC-BY-NC-4.0 terms; auto-download disabled |
| `hsrb` | BSD-3-Clause-Clear | BSD-3-Clause-Clear | yes | yes | Copyright (c) 2025 TOYOTA MOTOR CORPORATION (BSD-3-Clause-Clear) |
| `hsrc` | BSD-3-Clause-Clear | BSD-3-Clause-Clear | yes | yes | Copyright (c) 2025 TOYOTA MOTOR CORPORATION (BSD-3-Clause-Clear) |
| `jsk_jaxon` | CC-BY-SA-4.0 | CC-BY-SA-4.0 | yes | yes | JSK Lab / robot-descriptions (CC-BY-SA-4.0) |
| `microban` | GPL-3.0 | CC-BY-NC-SA-4.0 | **blocked** | **no** | Non-commercial CC-BY-NC-SA-4.0 mesh terms; auto-download disabled |
| `minitaur` | BSD-3-Clause | BSD-3-Clause | yes | yes | Copyright (c) 2017 Erwin Coumans / Google Inc. (data/quadruped/license.txt, Zlib) |
| `pal_ari` | CC-BY-NC-ND-3.0 | CC-BY-NC-ND-3.0 | **blocked** | **no** | Non-commercial / No-Derivatives CC-BY-NC-ND-3.0; auto-dl disabled |
| `poppy_torso` | GPL-3.0 | GPL-3.0 | yes | yes | Poppy Project (package.xml GPL3) |
| `dual_iiwa14_polytope_collision` | BSD-3-Clause (Drake/CSAIL per-folder LICENSE.TXT) | Mixed OEM CAD provenance (NOASSERTION at OEM level) | **blocked** | **no** | Mixed OEM mesh provenance; auto-download blocked pending opt-in |
| `fetch_robotics_freight` | CC-BY-NC-SA-4.0 | CC-BY-NC-SA-4.0 | **blocked** | **no** | Non-commercial CC-BY-NC-SA-4.0 terms; auto-download disabled |
| `iiwa7_no_collision` | BSD-3-Clause (Drake/CSAIL per-folder LICENSE.TXT) | Mixed OEM CAD provenance (NOASSERTION at OEM level) | **blocked** | **no** | Mixed OEM mesh provenance; auto-download blocked pending opt-in |
| `ufactory_uf850` | BSD-3-Clause | BSD-3-Clause | yes | yes | Copyright (c) 2018 UFACTORY Inc. (root LICENSE BSD-3-Clause) |
| `ufactory_xarm5` | BSD-3-Clause | BSD-3-Clause | yes | yes | Copyright (c) 2023 Trossen Robotics (root LICENSE BSD-3-Clause) |
| `ufactory_xarm6` | BSD-3-Clause | BSD-3-Clause | yes | yes | Copyright (c) 2023 Trossen Robotics (root LICENSE BSD-3-Clause) |
| `pal_pmb2` | Apache-2.0 | Apache-2.0 | yes | yes | PAL Robotics S.L. (Apache License 2.0) |
| `robonaut_2b` | NOASSERTION | NOASSERTION | **blocked** | **no** | Missing LICENSE text in mirror repository; auto-download blocked |
| `agilex_bunker` | TODO (unlicensed) | NOASSERTION | **blocked** | **no** | Uncertain/unlicensed upstream repo (no LICENSE file, TODO) |
| `agilex_limo_s2` | TODO (unlicensed) | NOASSERTION | **blocked** | **no** | Uncertain/unlicensed upstream repo (no LICENSE file, TODO) |
| `doosan_a0509` | Apache-2.0 | Apache-2.0 | yes | yes | Doosan Robotics (Apache-2.0) + gripper/NOTICE (PickNik/ROS-Industrial BSD-3-Clause) |
| `doosan_a0912` | Apache-2.0 | Apache-2.0 | yes | yes | Doosan Robotics (Apache-2.0) + gripper/NOTICE (PickNik/ROS-Industrial BSD-3-Clause) |
| `doosan_e0509` | Apache-2.0 | Apache-2.0 | yes | yes | Doosan Robotics (Apache-2.0) + gripper/NOTICE (PickNik/ROS-Industrial BSD-3-Clause) |
| `doosan_h2017` | Apache-2.0 | Apache-2.0 | yes | yes | Doosan Robotics (Apache-2.0) + gripper/NOTICE (PickNik/ROS-Industrial BSD-3-Clause) |
| `doosan_h2515` | Apache-2.0 | Apache-2.0 | yes | yes | Doosan Robotics (Apache-2.0) + gripper/NOTICE (PickNik/ROS-Industrial BSD-3-Clause) |
| `doosan_m0609` | Apache-2.0 | Apache-2.0 | yes | yes | Doosan Robotics (Apache-2.0) + gripper/NOTICE (PickNik/ROS-Industrial BSD-3-Clause) |
| `doosan_m0617` | Apache-2.0 | Apache-2.0 | yes | yes | Doosan Robotics (Apache-2.0) + gripper/NOTICE (PickNik/ROS-Industrial BSD-3-Clause) |
| `doosan_m1013` | Apache-2.0 | Apache-2.0 | yes | yes | Doosan Robotics (Apache-2.0) + gripper/NOTICE (PickNik/ROS-Industrial BSD-3-Clause) |
| `doosan_m1509` | Apache-2.0 | Apache-2.0 | yes | yes | Doosan Robotics (Apache-2.0) + gripper/NOTICE (PickNik/ROS-Industrial BSD-3-Clause) |
| `doosan_p3020` | Apache-2.0 | Apache-2.0 | yes | yes | Doosan Robotics (Apache-2.0) + gripper/NOTICE (PickNik/ROS-Industrial BSD-3-Clause) |
| `husarion_rosbot_xl` | Apache-2.0 | Apache-2.0 | yes | yes | Copyright (c) 2024 Husarion sp. z o.o. (Apache-2.0 / MIT) |
| `robonaut_2c5` | NOASSERTION | NOASSERTION | **blocked** | **no** | Missing LICENSE text in mirror repository; auto-download blocked |
| `kawasaki_duaro` | BSD-3-Clause | KHI CAD Data Disclaimer | **blocked** | **no** | Manufacturer KHI CAD Terms apply to meshes; explicit opt-in required |
| `kawasaki_rs007l` | BSD-3-Clause | KHI CAD Data Disclaimer | **blocked** | **no** | Manufacturer KHI CAD Terms apply to meshes; explicit opt-in required |
| `kawasaki_rs007n` | BSD-3-Clause | KHI CAD Data Disclaimer | **blocked** | **no** | Manufacturer KHI CAD Terms apply to meshes; explicit opt-in required |
| `kawasaki_rs013n` | BSD-3-Clause | KHI CAD Data Disclaimer | **blocked** | **no** | Manufacturer KHI CAD Terms apply to meshes; explicit opt-in required |
| `kawasaki_rs020n` | BSD-3-Clause | KHI CAD Data Disclaimer | **blocked** | **no** | Manufacturer KHI CAD Terms apply to meshes; explicit opt-in required |
| `kawasaki_rs025n` | BSD-3-Clause | KHI CAD Data Disclaimer | **blocked** | **no** | Manufacturer KHI CAD Terms apply to meshes; explicit opt-in required |
| `kawasaki_rs030n` | BSD-3-Clause | KHI CAD Data Disclaimer | **blocked** | **no** | Manufacturer KHI CAD Terms apply to meshes; explicit opt-in required |
| `kawasaki_rs080n` | BSD-3-Clause | KHI CAD Data Disclaimer | **blocked** | **no** | Manufacturer KHI CAD Terms apply to meshes; explicit opt-in required |
| `staubli_rx160` | Apache-2.0 | Apache-2.0 | yes | yes | ROS-Industrial / Staubli (root LICENSE Apache-2.0) |
| `staubli_rx160l` | Apache-2.0 | Apache-2.0 | yes | yes | ROS-Industrial / Staubli (root LICENSE Apache-2.0) |
| `flexiv_enlight_l` | Apache-2.0 | Apache-2.0 | yes | yes | Flexiv Robotics (Apache License 2.0) |
| `flexiv_rizon10` | Apache-2.0 | Apache-2.0 | yes | yes | Flexiv Robotics (Apache License 2.0) |
| `galaxea_r1_pro` | Apache-2.0 | Apache-2.0 | yes | yes | Copyright 2025 Galaxea (Apache-2.0) + NOTICE (MIT derived) |
| `i2rt_big_yam` | MIT | MIT | yes | yes | Copyright (c) I2RT Robotics (MIT) |
| `i2rt_yam_pro` | MIT | MIT | yes | yes | Copyright (c) I2RT Robotics (MIT) |
| `i2rt_yam_ultra_v1` | MIT | MIT | yes | yes | Copyright (c) I2RT Robotics (MIT) |
| `i2rt_yam_ultra_v2` | MIT | MIT | yes | yes | Copyright (c) I2RT Robotics (MIT) |
| `meta_trifinger_edu` | MIT | MIT | yes | yes | Copyright (c) Facebook, Inc. and its affiliates (MIT) |
| `poppy_humanoid` | GPL-3.0 | CC-BY-SA-4.0 | yes | yes | Poppy Project (software GPL-3.0; hardware/LICENSE.md CC-BY-SA-4.0) |
| `psyonic_ability_hand` | MIT | MIT | yes | yes | Copyright (c) 2024 PSYONIC, Inc. (MIT) |
| `upkie_cookie` | Apache-2.0 | Apache-2.0 | yes | yes | NOTICE: mjbots / Luxonis / M. Mathieu / S. Caron (Apache-2.0) |
