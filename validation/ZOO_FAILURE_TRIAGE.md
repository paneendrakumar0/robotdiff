# Baseline Zoo failure triage

This inventory preserves all 53 unresolved and 13 upstream-invalid physical
robots from the original curated 489-model benchmark. Categories are
diagnostic leads, not claims that a source has been fixed or revalidated.
Full errors, pinned revisions, and actions are in `zoo_failure_triage.json`.

| Model | Status | Category | Pinned entry |
|---|---|---|---|
| `clearpath_husky_a200` | unresolved | ros_package_lookup | `clearpath_platform_description/urdf/a200/a200.urdf.xacro` |
| `clearpath_husky_a200` | unresolved | fuel_http_5xx | `model.sdf` |
| `isaac_isaaclab_tendon_hand` | upstream_invalid | usd_syntax | `source/isaaclab_newton/test/assets/data/fixed_tendon_hand.usda` |
| `costar_husky_sensor_config_1` | unresolved | fuel_http_5xx | `model.sdf` |
| `costar_shafter_sensor_config_1` | unresolved | fuel_http_5xx | `model.sdf` |
| `ctu_cras_norlab_x500_sensor_config_1` | unresolved | fuel_http_5xx | `model.sdf` |
| `irobot_create` | unresolved | fuel_http_5xx | `model.sdf` |
| `kuka_youbot` | unresolved | fuel_http_5xx | `model.sdf` |
| `marble_husky_sensor_config_1` | unresolved | fuel_http_5xx | `model.sdf` |
| `open_robotics_iris` | upstream_invalid | color_arity | `models/iris_with_ardupilot/model.sdf` |
| `open_robotics_iris` | upstream_invalid | color_arity | `models/iris_with_standoffs/model.sdf` |
| `open_robotics_turtlebot2` | unresolved | fuel_http_5xx | `model.sdf` |
| `pioneer_2dx` | unresolved | fuel_http_5xx | `model.sdf` |
| `pioneer_3at` | unresolved | fuel_http_5xx | `model.sdf` |
| `polaris_ranger_ev` | unresolved | fuel_http_5xx | `model.sdf` |
| `pr2_gripper` | unresolved | fuel_http_5xx | `model.sdf` |
| `prius_hybrid` | unresolved | fuel_http_5xx | `model.sdf` |
| `rubicon` | unresolved | fuel_http_5xx | `model.sdf` |
| `simple_arm` | unresolved | fuel_http_5xx | `model.sdf` |
| `wam_v` | unresolved | fuel_http_5xx | `model.sdf` |
| `clearpath_a300` | unresolved | ros_package_lookup | `clearpath_platform_description/urdf/a300/a300.urdf.xacro` |
| `clearpath_dd100` | unresolved | ros_package_lookup | `clearpath_platform_description/urdf/dd100/dd100.urdf.xacro` |
| `clearpath_dd150` | unresolved | ros_package_lookup | `clearpath_platform_description/urdf/dd150/dd150.urdf.xacro` |
| `clearpath_do100` | unresolved | ros_package_lookup | `clearpath_platform_description/urdf/do100/do100.urdf.xacro` |
| `clearpath_do150` | unresolved | ros_package_lookup | `clearpath_platform_description/urdf/do150/do150.urdf.xacro` |
| `clearpath_j100` | unresolved | ros_package_lookup | `clearpath_platform_description/urdf/j100/j100.urdf.xacro` |
| `clearpath_r100` | unresolved | ros_package_lookup | `clearpath_platform_description/urdf/r100/r100.urdf.xacro` |
| `clearpath_w200` | unresolved | ros_package_lookup | `clearpath_platform_description/urdf/w200/w200.urdf.xacro` |
| `hello_robot_stretch_4` | unresolved | missing_xacro_include | `stretch4_urdf/SE4.xacro` |
| `hsrb` | unresolved | ros_package_lookup | `hsrb_description/robots/hsrb4s.urdf.xacro` |
| `hsrc` | unresolved | ros_package_lookup | `hsrc_description/robots/hsrc1s.urdf.xacro` |
| `pal_ari` | unresolved | ros_package_lookup | `ari_description/robots/ari.urdf.xacro` |
| `gzsim_auv_controls` | upstream_invalid | world_without_model | `examples/worlds/auv_controls.sdf` |
| `gzsim_quadcopter` | upstream_invalid | xml_syntax | `examples/worlds/quadcopter.sdf` |
| `iiwa7_no_collision` | upstream_invalid | xml_syntax | `iiwa_description/sdf/iiwa7_no_collision.sdf` |
| `ufactory_uf850` | upstream_invalid | nonstandalone_fragment | `xarm_description/urdf/uf850/uf850.urdf.xacro` |
| `clearpath_turtlebot_4` | unresolved | ros_package_lookup | `turtlebot4_description/urdf/standard/turtlebot4.urdf.xacro` |
| `pal_pmb2` | unresolved | ros_package_lookup | `pmb2_description/robots/pmb2.urdf.xacro` |
| `agilex_tracer2_description` | upstream_invalid | invalid_hierarchy | `tracer/tracer2_description/urdf/tracer2_description.urdf` |
| `zephyr` | upstream_invalid | color_arity | `models/zephyr/model.sdf` |
| `zephyr_with_ardupilot` | upstream_invalid | color_arity | `models/zephyr_with_ardupilot/model.sdf` |
| `zephyr_with_parachute` | upstream_invalid | color_arity | `models/zephyr_with_parachute/model.sdf` |
| `husarion_panther` | upstream_invalid | xacro_expansion | `urdf/panther.urdf.xacro` |
| `husarion_rosbot_xl` | unresolved | ros_package_lookup | `rosbot_xl_description/urdf/rosbot_xl.urdf.xacro` |
| `aubo_i5l` | upstream_invalid | color_arity | `aubo_robot/aubo_description/urdf/aubo_i5L.urdf` |
| `elephant_mycobot_pro_450` | upstream_invalid | xml_syntax | `mycobot_description/urdf/mycobot_pro_450/mycobot_pro_450.urdf` |
| `eth_neo9` | unresolved | xacro_expansion | `rotors_description/urdf/neo9_base.xacro` |
| `eth_omav` | unresolved | xacro_expansion | `rotors_description/urdf/omav_base.xacro` |
| `eth_techpod` | unresolved | xacro_expansion | `rotors_description/urdf/techpod_base.xacro` |
| `yaskawa_es165` | unresolved | xacro_expansion | `motoman_es_support/urdf/es165.xacro` |
| `yaskawa_es200_120` | unresolved | xacro_expansion | `motoman_es_support/urdf/es200_120.xacro` |
| `neobotix_mp_400` | unresolved | missing_xacro_include | `robots/mp_400/mp_400.urdf.xacro` |
| `neobotix_mp_500` | unresolved | missing_xacro_include | `robots/mp_500/mp_500.urdf.xacro` |
| `neobotix_mpo_500` | unresolved | missing_xacro_include | `robots/mpo_500/mpo_500.urdf.xacro` |
| `neobotix_mpo_700` | unresolved | missing_xacro_include | `robots/mpo_700/mpo_700.urdf.xacro` |
| `robotnik_rb1_base` | unresolved | ros_package_lookup | `rb1_base_description/robots/rb1_base.urdf.xacro` |
| `robotnik_rb1_base_elevator` | unresolved | ros_package_lookup | `rb1_base_description/robots/rb1_base_elevator.urdf.xacro` |
| `robotnik_rb1_dual_ur3` | unresolved | ros_package_lookup | `rb1_base_description/robots/rb1_dual_ur3.urdf.xacro` |
| `robotnik_rbkairos_base` | unresolved | ros_package_lookup | `rbkairos_description/robots/rbkairos_base.urdf.xacro` |
| `robotnik_rbkairos_extension_ur16` | unresolved | ros_package_lookup | `rbkairos_description/robots/rbkairos_extension_ur16.urdf.xacro` |
| `robotnik_rbkairos_franka` | unresolved | ros_package_lookup | `rbkairos_description/robots/rbkairos_franka.urdf.xacro` |
| `robotnik_rbkairos_iiwa_plus` | unresolved | ros_package_lookup | `rbkairos_description/robots/rbkairos_iiwa_plus.urdf.xacro` |
| `robotnik_rbkairos_two_ur5` | unresolved | ros_package_lookup | `rbkairos_description/robots/rbkairos_two_ur5.urdf.xacro` |
| `robotnik_rbkairos_ur10` | unresolved | ros_package_lookup | `rbkairos_description/robots/rbkairos_ur10.urdf.xacro` |
| `robotnik_rbkairos_ur10e_plus` | unresolved | ros_package_lookup | `rbkairos_description/robots/rbkairos_ur10e_plus.urdf.xacro` |
| `robotnik_rbkairos_ur16` | unresolved | ros_package_lookup | `rbkairos_description/robots/rbkairos_ur16.urdf.xacro` |
| `robotnik_rbkairos_ur5` | unresolved | ros_package_lookup | `rbkairos_description/robots/rbkairos_ur5.urdf.xacro` |
| `robotnik_rbkairos_ur5e_plus` | unresolved | ros_package_lookup | `rbkairos_description/robots/rbkairos_ur5e_plus.urdf.xacro` |
