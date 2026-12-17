# Changelog

All notable changes to `robotdiff` are documented in this file.

## [0.2.0] - 2026-12-17

### Added
- Gazebo SDF parser (`src/robotdiff/parsers/sdf_parser.py`) supporting SDF 1.6 through 1.10 (`<sdf><model>`, `<pose relative_to>`, `<inertial>`, `<visual>`, `<collision>`, `model://` meshes, and `revolute`, `continuous`, `prismatic`, `fixed`, `ball`, `universal` joints) with auto-detection in `loader.py` and `robotdiff.ci`.
- Non-zero joint pose evaluation via `--pose` and `--pose-file` (JSON or YAML) wired into kinematics, diffing, and 3D rendering.
- Static gravity torque/force computation (`g = [0, 0, -9.80665]`) and effort utilization percentage reporting across terminal, Markdown, and JSON formatters.
- Gravity effort regression checks: `high_gravity_torque_utilization` (`Severity.WARNING` > 85%) and `gravity_torque_exceeds_effort_limit` (`Severity.ERROR` > 100%).
- SDF fixture (`tests/fixtures/arm_v1.sdf`) and unit tests in `tests/test_sdf_and_gravity.py`.

## [0.1.0] - 2026-12-17

### Added
- Unified robot IR (`RobotModel`, `Link`, `Geometry`, `Joint`) with zero-ROS parsers for URDF, Xacro (CLI + AST-safe fallback), and MuJoCo MJCF.
- $SE(3)$ forward kinematics, world Center of Mass, Parallel Axis Theorem $3 \times 3$ inertia tensor, workspace reach, and physical regression checks.
- Rich terminal, GitHub-flavored Markdown, and JSON report formatters.
- Headless `1600x900` 3D ghost-diff PNG and SVG renderer (`trimesh` + `matplotlib`).
- Composite GitHub Action (`action.yml`) and `robotdiff.ci` bot posting sticky PR comments with optional orphan-branch image hosting.
