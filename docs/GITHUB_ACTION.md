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
- **Status:** Actual external cross-account fork execution remains **UNVERIFIED / BLOCKED** in repository CI history ([`validation/GITHUB_INTEGRATION.md`](../validation/GITHUB_INTEGRATION.md)) because an independent second GitHub account was not available; same-repository PR validation (Draft PR #2) and unit-mocked fork tests (`tests/test_security_and_action.py`) are verified.

#### Owner / Authorized Collaborator External-Fork Verification Steps

1. Have an independent authorized GitHub account fork `paneendrakumar0/robotdiff`.
2. In the fork, create a branch modifying `examples/six_dof_arm/v1.urdf` (benign physical regression plus a sample `.xacro` file) and open a draft Pull Request against `main` (`pull_request` event).
3. Verify in the resulting GitHub Actions log that:
   - Workflow runs with a read-only `GITHUB_TOKEN` and zero repository secrets exposed.
   - `upload-images-branch` logs `Skipping asset-branch push on fork PR (read-only token scope); using workflow artifacts instead.` and leaves `robotdiff-assets` untouched.
   - `comment-on-pr: true` handles `HTTP 403` without failing the job (`Skipping PR comment update on fork PR`) or `github.event.pull_request.head.repo.full_name == github.repository` skips write steps cleanly.
   - `use_xacro_cli` stays disabled (`use_xacro_cli=False`) and built-in AST fallback evaluation runs instead.
   - Read-only `robotdiff-report` artifact and `robotdiff.sarif` generate safely without `pull-requests: write` or `security-events: write`.
4. Submit a second negative test fork PR with a `../` path escape or symlink and confirm fail-closed `RobotDiffError` confinement before disk writes.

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

### External-Fork Verification Checklist (`.github/workflows/pr-robotdiff.yml`)

An independent collaborator with a separate GitHub account can verify real external-fork isolation against `paneendrakumar0/robotdiff` cleanly (repository maintainers must approve first-time contributor workflow runs in the PR **Actions** tab):

1. Fork `paneendrakumar0/robotdiff` on GitHub and clone your fork (`branch: test/fork-security-check` from `main`).
2. **Test 1 (Benign diff + read-only isolation):** Edit `examples/six_dof_arm/v1.urdf` (for example, increase link mass by `+0.5` kg), commit, push to your fork, and open a PR against `paneendrakumar0/robotdiff:main` without editing `.github/workflows/`.
   - Confirm `robotdiff-fork-check` runs under `pull_request` (while `robotdiff-same-repo-check` stays skipped).
   - Check the **`Set up job` -> `GITHUB_TOKEN Permissions`** step shows read-only scope (`Contents: read`, no `write` grants) and secret masking/absence.
   - Check logs report `Skipping asset-branch push on fork PR` and `Skipping PR comment update on fork PR` (no `robotdiff-assets` push, no upstream PR comment, no SARIF code-scanning alert upload).
   - Download the **`robotdiff-report`** workflow artifact and verify it contains `pr_comment.md`, PNG/SVG ghost diffs, and `robotdiff.sarif`.
3. **Test 2 (Unsafe Xacro & path confinement):** Add a temporary malicious test file `examples/six_dof_arm/malicious_fork_test.urdf.xacro` containing `${xacro.load_yaml('../../../../outside.yaml')}` or `${2**(10**7)}` and push a second commit to the fork PR.
   - Confirm external ROS `xacro` CLI execution is disabled on fork PRs (`use_xacro_cli=False`) and the run fails closed with `XacroExpansionError` without leaking host files or credentials.
4. Close the test fork PR without merging once verified.

## ROS 2, MoveIt & Xacro CI Usage

RobotDiff runs in headless CI containers without a sourced ROS installation:

- **Control & Transmissions:** Diffs `<ros2_control>` hardware plugins, command/state interfaces, parameters, and ROS 1 `<transmission>` blocks, flagging missing joints (`control_joint_not_found`) or removed interfaces (`control_interface_removed`).
- **MoveIt SRDF (`--srdf`):** Pass explicit `--srdf OLD.srdf NEW.srdf` paths or place sibling `.srdf` files next to robot descriptions for auto-detection, catching stale planning group links/joints (`stale_srdf_reference`) and changed `<disable_collisions>` pairs.
- **Zero-ROS Package Lookup:** `$(find pkg)` and `$(find-pkg-share pkg)` climb parent workspace folders for `package.xml`/`model.config`, or accept explicit JSON mappings via `ROBOTDIFF_PACKAGE_MAP` and caller args via `--xacro-arg`.

