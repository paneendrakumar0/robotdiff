# GitHub Action validation — draft PR #2

Date: 2026-12-23. [Draft PR #2](https://github.com/paneendrakumar0/robotdiff/pull/2) was created from `validation/engineering-rc`, exercised, then closed without merging the intentionally changed robot model.

## Controlled input and expected gate

The branch changed `examples/six_dof_arm/v2.urdf` base mass from 6.0 kg to 9.0 kg, then 9.2 kg. A PR-only policy set `max_mass_delta_kg: 0.5`. The reported mass deltas were +3.0 kg and +3.2 kg. Both PR Action runs failed on `policy_budget_exceeded` as expected, while the ordinary six-job CI matrix passed on the second PR revision: [CI run 51362110131](https://github.com/paneendrakumar0/robotdiff/actions/runs/51362110131).

## Observed Action behavior

| Check | Evidence | Result |
|---|---|---|
| Regression gate | [First Action run](https://github.com/paneendrakumar0/robotdiff/actions/runs/51361678681), [updated Action run](https://github.com/paneendrakumar0/robotdiff/actions/runs/51362110182) | Both failed as intended; one policy error |
| SARIF upload | Updated run, code-scanning analysis `2473206411` | Upload step passed; `robotdiff` analysis has one result |
| Code-scanning result | [PR alert 2](https://github.com/paneendrakumar0/robotdiff/security/code-scanning/2) | `policy_budget_exceeded` mapped to `examples/six_dof_arm/v2.urdf:3` |
| Sticky comment | PR comment ID `IC_kwDOWWw2W88AAAAB3KrHRA` | The same comment changed from +3.0 kg to +3.2 kg after the follow-up push |
| Inline render | [PNG on validation asset branch](https://raw.githubusercontent.com/paneendrakumar0/robotdiff/robotdiff-validation-assets/pr-assets/5a0e18f/examples_six_dof_arm_v2.urdf.png) | Comment included an image; asset branch exists |
| Report artifact | Updated Action run, `robotdiff-report` artifact | Downloaded and inspected PNG, SVG, and Markdown; 209,755-byte archive |
| Fork guard | PR-only workflow `fork_safety` job | Skipped on same-repository PR as expected; an actual fork PR was **not** run |

The first Action run exposed an artifact packaging defect: `actions/upload-artifact` did not include the hidden `.robotdiff-out` directory. The Action now writes to visible `robotdiff-out`, and the second run uploaded the artifact successfully. The validation workflow used CodeQL upload-sarif v4. The Action output directory fix and README v4 example were carried onto `main`; the controlled model change and PR-only workflow were not merged.

## Permission boundary and fork-PR hardening

- [`ci.yml`](../.github/workflows/ci.yml) declares top-level
  `permissions: contents: read`, and the release verification job in
  [`release.yml`](../.github/workflows/release.yml) explicitly restricts itself
  to `contents: read`.
- [`ci.py`](../src/robotdiff/ci.py) detects fork PRs (`_is_fork_pr` inspecting
  `head.repo.fork` or mismatched `head.repo.full_name`), disables
  `use_xacro_cli` on untrusted fork PRs (using only the pure-Python expander),
  skips `upload_images_branch` git pushes on fork PRs, writes SARIF, Markdown
  summary, and `GITHUB_STEP_SUMMARY` before any token-gated API upload, validates
  `GITHUB_API_URL` (`_validate_github_base_url`), escapes Markdown metacharacters,
  and treats HTTP 401/403/404 from `post_or_update_pr_comment` gracefully.
- [`tests/test_security_and_action.py`](../tests/test_security_and_action.py)
  verifies fork-PR detection, disabled CLI execution, skipped asset pushes,
  and intact SARIF/artifact generation under simulated restricted fork tokens.

### External cross-account fork-PR verification (PR #8)

Live cross-account external fork execution was verified on 2026-12-30 via closed unmerged [PR #8](https://github.com/paneendrakumar0/robotdiff/pull/8) (`paneendrakumar976/robotdiff` -> `paneendrakumar0/robotdiff:main`) under [`.github/workflows/pr-robotdiff.yml`](../.github/workflows/pr-robotdiff.yml):

- **Positive fork check ([run 52784924246](https://github.com/paneendrakumar0/robotdiff/actions/runs/52784924246)):** `robotdiff-fork-check` passed (`robotdiff-same-repo-check` skipped) with `GITHUB_TOKEN Permissions: Contents: read`, logged `Skipping asset-branch push on fork PR (read-only token scope); using workflow artifacts instead.` and `Skipping PR comment update on fork PR (GitHub API HTTP 403).`, left `robotdiff-assets` untouched (`6d59cc8`, 2026-12-17) and `0` bot comments on PR #8, and uploaded `robotdiff-report` (`120,650` B containing PNG, SVG, `pr_comment.md`, and `robotdiff.sarif`). Sibling CI run [52784924251](https://github.com/paneendrakumar0/robotdiff/actions/runs/52784924251) passed all `6/6` cross-platform jobs.
- **Negative fork check ([run 52785969972](https://github.com/paneendrakumar0/robotdiff/actions/runs/52785969972)):** With `use_xacro_cli=False` and `Contents: read`, submitting out-of-workspace `xacro.load_yaml('../../../../robotdiff-test-canary.yaml')` failed closed with exit code `2` (`XacroExpansionError: xacro.load_yaml path escapes workspace or package root`). Sibling CI run [52785969970](https://github.com/paneendrakumar0/robotdiff/actions/runs/52785969970) passed all `6/6` jobs including `macos-15-intel`.

