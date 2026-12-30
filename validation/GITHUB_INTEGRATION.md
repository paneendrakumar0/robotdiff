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

### External fork-PR blocker

A genuine cross-account external fork PR was **not** executed live because
`gh auth status` in this environment has credentials only for the repository
owner (`paneendrakumar0`), with no independent second GitHub account available.
This remains an explicit external environment blocker rather than an unverified
claim.

