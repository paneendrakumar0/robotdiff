# GitHub Marketplace Listing Draft (`paneendrakumar0/robotdiff`)

> Prepare only — do **not** publish to GitHub Marketplace without explicit owner authorization.

## Marketplace Metadata (`action.yml`)

- **Action Name:** `RobotDiff — 3D & Physical PR Diff`
- **Short Description (`109` chars <= `125` limit):**
  `Zero-ROS 3D ghost diffs, CoM shifts, inertia checks, and PR comments for URDF, Xacro, MJCF, SDF, and OpenUSD.`
- **Primary Category:** `Code quality` (Secondary: `Continuous integration`)
- **Branding:** `icon: git-pull-request`, `color: green`

## Listing Overview Text

Catch mechanical, inertial, kinematic, self-collision, and `ros2_control` regressions automatically on every robot-description pull request—without installing ROS or Gazebo in CI runners.

### Features

- Computes mass, CoM shift, reach, composite inertia, static gravity torque utilization, and analytical GJK self-collision deltas across modified `.urdf`, `.xacro`, `.xml`/`.mjcf`, `.sdf`, `.usda`, and sibling `.srdf` files.
- Enforces team-defined engineering budgets in `.robotdiff.yml` and fails CI cleanly (`exit 1`) on `Severity.ERROR` regressions when `fail-on-regression: "true"`.
- Generates **2x2 / isometric PNG & SVG ghost diffs** (`robotdiff-report` artifact) and **SARIF 2.1.0** annotations compatible with GitHub Code Scanning.
- Posts one idempotent sticky PR Markdown summary comment (`comment-on-pr: "true"`).

### Fork-Safe Usage Snippet

```yaml
on:
  pull_request:
    paths: ["**.urdf", "**.xacro", "**.sdf", "**.xml", "**.mjcf", "**.usda", ".robotdiff.yml"]

jobs:
  robotdiff:
    if: github.event.pull_request.head.repo.full_name == github.repository
    runs-on: ubuntu-latest
    permissions:
      contents: write
      pull-requests: write
      security-events: write
    steps:
      - uses: actions/checkout@v4
        with:
          fetch-depth: 0
      - uses: paneendrakumar0/robotdiff@v1
        with:
          config: ".robotdiff.yml"
          sarif-output: "robotdiff.sarif"
          upload-images-branch: "robotdiff-assets"
          fail-on-regression: "true"
      - if: always() && hashFiles('robotdiff.sarif') != ''
        uses: github/codeql-action/upload-sarif@v4
        with:
          sarif_file: robotdiff.sarif
```

---

## GitHub Repository Metadata (Prepared — Not Applied Yet)

- **Repository Description:**
  `Zero-ROS semantic diff, kinematics/inertia/collision audit, 3D ghost viewer, CI Action, MCP server, and Model Zoo for URDF, Xacro, MJCF, SDF, and OpenUSD.`
- **Repository Topics (`18` / `20` GitHub max):**
  `robotics`, `ros2`, `urdf`, `xacro`, `mjcf`, `mujoco`, `sdf`, `openusd`, `gazebo`, `kinematics`, `simulation`, `self-collision`, `github-action`, `pre-commit`, `mcp`, `sarif`, `ci-cd`, `python`

