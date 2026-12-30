# GitHub Action, SARIF, and Pre-commit Integration

RobotDiff integrates directly into GitHub Pull Requests (`action.yml`, `robotdiff-ci`) and local developer workflows (`.pre-commit-hooks.yaml`, `robotdiff-hook`).

## GitHub Action Configuration (`action.yml`)

| Input | Default | Purpose |
|---|---|---|
| `files` | `""` | Space- or comma-separated glob filters for changed robot description files. |
| `fail-on-regression` | `"false"` | Exit non-zero when any `Severity.ERROR` regression or `.robotdiff.yml` budget breach occurs. |
| `comment-on-pr` | `"true"` | Create or update one sticky Markdown PR summary comment (`robotdiff-comment`). |
| `upload-images-branch` | `""` | Orphan git branch (e.g. `robotdiff-assets`) used to host rendered PNG ghost diffs inline in PR comments. |
| `config` | `""` | Path to `.robotdiff.yml` (auto-discovered from repo root when omitted). |
| `sarif-output` | `""` | Workspace-relative path (e.g. `robotdiff.sarif`) for SARIF 2.1.0 annotations compatible with `github/codeql-action/upload-sarif@v4`. |
| `github-token` | `${{ github.token }}` | Token for PR comments and orphan asset pushes. |

Rendered PNGs, SVGs, and Markdown reports are uploaded as the `robotdiff-report` workflow artifact from `robotdiff-out/`.

### Recommended Workflow

Pin an immutable commit SHA (or review the floating tag) when referencing the action. Split same-repository write-enabled reporting from read-only external fork checks (see also [`.github/workflows/pr-robotdiff.yml`](../.github/workflows/pr-robotdiff.yml) in this repository):

```yaml
name: RobotDiff PR Review

on:
  pull_request:
    paths:
      - "**.urdf"
      - "**.xacro"
      - "**.sdf"
      - "**.xml"
      - "**.mjcf"
      - "**.usda"
      - ".robotdiff.yml"

permissions:
  contents: read

jobs:
  robotdiff-trusted:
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

  robotdiff-fork:
    if: github.event.pull_request.head.repo.full_name != github.repository
    runs-on: ubuntu-latest
    permissions:
      contents: read
    steps:
      - uses: actions/checkout@v4
        with:
          fetch-depth: 0
      - uses: paneendrakumar0/robotdiff@v1
        with:
          config: ".robotdiff.yml"
          comment-on-pr: "true"
          upload-images-branch: "robotdiff-assets"
          sarif-output: "robotdiff-out/robotdiff.sarif"
          fail-on-regression: "true"
```

### Security Boundary for Pull Requests from Forks

- Use `pull_request`, **never** `pull_request_target`, when checking out and parsing modified repository files from untrusted forks.
- Keep `contents: write`, `pull-requests: write`, and `security-events: write` guarded to same-repository branches (`github.event.pull_request.head.repo.full_name == github.repository`), or run read-only artifact generation in a `contents: read` job for external forks.
- **Verified Cross-Account Status ([PR #8](https://github.com/paneendrakumar0/robotdiff/pull/8)):** Closed unmerged external fork PR #8 (`paneendrakumar976/robotdiff` -> `paneendrakumar0/robotdiff:main`) verified end-to-end isolation under [`.github/workflows/pr-robotdiff.yml`](../.github/workflows/pr-robotdiff.yml):
  - **Positive fork run ([52784924246](https://github.com/paneendrakumar0/robotdiff/actions/runs/52784924246)):** `robotdiff-fork-check` ran with `GITHUB_TOKEN Permissions: Contents: read` (no secrets exposed), logged `Skipping asset-branch push on fork PR (read-only token scope); using workflow artifacts instead.` and `Skipping PR comment update on fork PR (GitHub API HTTP 403).`, left upstream `robotdiff-assets` untouched (`0` bot PR comments), and uploaded workflow artifact `robotdiff-report` (`120,650` B containing PNG, SVG, `pr_comment.md`, and `robotdiff.sarif`).
  - **Negative fork run ([52785969972](https://github.com/paneendrakumar0/robotdiff/actions/runs/52785969972)):** Ran with `Contents: read` and `use_xacro_cli=False`, failing closed with exit code `2` on out-of-workspace `xacro.load_yaml('../../../../robotdiff-test-canary.yaml')` (`XacroExpansionError: xacro.load_yaml path escapes workspace or package root`).

#### Reproducing External-Fork Verification (`.github/workflows/pr-robotdiff.yml`)

1. Have an independent GitHub account fork `paneendrakumar0/robotdiff`, add an isolated synthetic robot file under `examples/` (without mutating reference models such as `examples/six_dof_arm/v1.urdf` or editing `.github/workflows/`), and open a PR against `main`.
2. Approve the first-time contributor workflow run in the PR **Actions** tab and verify `robotdiff-fork-check` runs under `Contents: read`, skips branch pushes/comments, and uploads `robotdiff-report`.
3. Push a follow-up commit adding an untrusted `.xacro` under `examples/` referencing `../../../../outside.yaml`, approve the workflow run, confirm `XacroExpansionError` exit code `2`, and close the test PR without merging.

## Policy Budgets (`.robotdiff.yml`)

See [`.robotdiff.example.yml`](../.robotdiff.example.yml) for all supported fields:

- `budgets`: `max_mass_delta_kg`, `max_mass_delta_pct`, `max_com_shift_mm`, `max_reach_delta_mm`, `max_gravity_torque_utilization_pct`.
- `checks`: `fail_on_new_self_collision`, `ignore_links` (globs), `ignore_collision_pairs`.
- `poses`: named joint configurations evaluated during audits and diffs.
- `sweep_samples`: seeded Monte Carlo sample count (`0` disables).

## Pre-commit Hooks (`.pre-commit-hooks.yaml`)

```yaml
repos:
  - repo: https://github.com/paneendrakumar0/robotdiff
    rev: <pinned-commit-sha>
    hooks:
      - id: robotdiff-audit
      # - id: robotdiff-head-diff
```

Non-robot XML files such as ROS `package.xml` and launch files are automatically ignored by `robotdiff-hook`.

## ROS 2, MoveIt & Xacro CI Usage

RobotDiff runs in headless CI containers without a sourced ROS installation:

- **Control & Transmissions:** Diffs `<ros2_control>` hardware plugins, command/state interfaces, parameters, and ROS 1 `<transmission>` blocks, flagging missing joints (`control_joint_not_found`) or removed interfaces (`control_interface_removed`).
- **MoveIt SRDF (`--srdf`):** Pass explicit `--srdf OLD.srdf NEW.srdf` paths or place sibling `.srdf` files next to robot descriptions for auto-detection, catching stale planning group links/joints (`stale_srdf_reference`) and changed `<disable_collisions>` pairs.
- **Zero-ROS Package Lookup:** `$(find pkg)` and `$(find-pkg-share pkg)` climb parent workspace folders for `package.xml`/`model.config`, or accept explicit JSON mappings via `ROBOTDIFF_PACKAGE_MAP` and caller args via `--xacro-arg`.

