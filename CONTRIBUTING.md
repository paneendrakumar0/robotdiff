# Contributing to robotdiff

Thank you for contributing to `robotdiff`. Every parser and analysis pass must remain zero-ROS (pure Python/NumPy/SciPy/trimesh/lxml without requiring `rclpy` or sourced ROS workspaces).

## Development Setup

```bash
git clone https://github.com/paneendrakumar0/robotdiff.git
cd robotdiff
uv sync
```

## Verification Checks

Run linting, the test suite, and package build before opening a pull request:

```bash
uv run ruff check .
uv run pytest -v
uv build
```

You can also inspect rendered visuals locally:

```bash
uv run robotdiff examples/six_dof_arm/v1.urdf examples/six_dof_arm/v2.urdf --views quad --render /tmp/quad.png --render-html /tmp/diff.html
```

## Architecture Overview

- `src/robotdiff/models.py`: Format-agnostic IR dataclasses (`RobotModel`, `Link`, `Geometry`, `Joint`).
- `src/robotdiff/parsers/`: Format parsers (`urdf_parser.py`, `xacro_parser.py`, `mjcf_parser.py`, `sdf_parser.py`, `_xml_utils.py`, `loader.py`).
- `src/robotdiff/kinematics.py`: $SE(3)$ forward kinematics, CoM, Parallel Axis Theorem $3 \times 3$ inertia, workspace reach, and static gravity loads.
- `src/robotdiff/collision.py`: Pure-Python convex GJK pairwise self-collision and clearance checker.
- `src/robotdiff/diff_engine.py`: Semantic/physical diffing and regression rules.
- `src/robotdiff/config.py` & `src/robotdiff/git_refs.py`: `.robotdiff.yml` policy gates and `ref:path` git resolution.
- `src/robotdiff/renderer.py` & `src/robotdiff/html_renderer.py`: Headless PNG/SVG isometric/quad rendering and standalone Three.js HTML export.
- `src/robotdiff/ci.py`: Git diff auto-detection and sticky GitHub PR comments.

## Adding a New Robot Format Parser

1. Create `src/robotdiff/parsers/<format>_parser.py` returning a `RobotModel` with `SourceFormat.<FORMAT>`.
2. Always raise `ParseError(..., file_path=..., line=elem.sourceline)` on malformed XML or missing required attributes; emit `ParseWarning` only for non-fatal conditions such as missing mesh files.
3. Register extension and root-tag detection in `src/robotdiff/parsers/loader.py` and `src/robotdiff/ci.py` if needed.
4. Add fixture files under `tests/fixtures/` and cross-format equivalence tests verifying zero physical delta against an identical URDF model.
5. Keep code concise, strictly type-annotated (Python 3.10+), and ruff-clean (`line-length = 100`).

See [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) for layer responsibilities and [`docs/MODEL_ZOO.md#contributing-models`](docs/MODEL_ZOO.md#contributing-models) for adding entries to the Model Zoo index.
