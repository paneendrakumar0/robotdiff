# Draft publication content — unpublished

Updated: 2026-12-25. The local candidate is `1.5.0rc1`; these texts are drafts.
The PyPI JSON endpoint for `robotdiff` and the expected GitHub Marketplace
`/marketplace/actions/robotdiff` URL both returned HTTP 404 during this audit.
No package or Marketplace listing was published.

## PyPI metadata draft

- **Name:** robotdiff
- **Summary:** Review structural and calculated physical changes in robot descriptions.
- **Python:** 3.10+
- **Formats:** URDF, Xacro, MJCF, single-model SDF, and a limited OpenUSD subset.
- **Project links:** repository, issue tracker, validation reports.
- **Long description:** Lead with payload, center-of-mass, joint-limit, and PR
  review problems. Link to the [compatibility matrix](../validation/COMPATIBILITY.md)
  and [numerical report](../validation/NUMERICAL_REPORT.md). State that collision
  and workspace calculations are estimates and do not certify safety.

## GitHub Marketplace listing draft

**Title:** RobotDiff — robot description change review

**Short description:** Flag structural and calculated physical regressions in
URDF, Xacro, MJCF, SDF, and supported OpenUSD changes in GitHub pull requests.

**What it shows:** Mass and center-of-mass deltas, joint changes, configurable
budgets, SARIF code-scanning results, a sticky PR comment, and a rendered
overlay. The [same-repository PR validation](../validation/GITHUB_INTEGRATION.md)
demonstrates these paths. An actual fork PR has not been tested; the draft
listing must disclose that limit and show a safe permissions pattern.

**Categories:** Code quality, Continuous integration, Pull requests.

## Release notes draft for `v1.5.0rc1`

- Added caller-supplied Xacro arguments and validated a pinned Universal Robots
  UR10 top-level description.
- Added two articulated OpenUSD assets, Unitree Go2/G1, and Kinova Gen3 models
  to a separate pinned benchmark while preserving the original 100 entries.
  The four-bar exposed an unsupported closed loop; cartpole exposed a scaled
  joint-anchor error and unspecified rail inertials. The anchor is corrected
  and both limitations now produce explicit benchmark evidence.
- Compared one local and five external MJCF robots with MuJoCo at 100 seeded
  configurations each, recording maximum, mean, and RMS numerical errors.
- Compared three URDF robots with Pinocchio at 100 seeded configurations each,
  with aligned gravity and root-frame conventions.
- Compared primitive collision pairs and minimum clearance against Coal at 100
  seeded poses of the local URDF arm.
- Compared sampled workspace bounds, hull volume, reach, and gravity peaks
  against Pinocchio at the same 100 poses for three URDF robots.
- Verified SARIF, sticky comment updates, rendered images, artifacts, and a
  regression failure gate on a real draft PR, then closed it without merge.
- Added XML depth/element/URI/STL-header bounds, Xacro expression/include
  confinement, OpenUSD finite/size limits, MCP framing bounds, rendering
  triangle budgets (cutting peak Linux render RSS by ~80%), and fork-PR Action
  permission isolation.
- Validated 100 randomized floating-base SE(3) poses against Pinocchio 4.1.0 and
  MuJoCo 4.2.0 (`<= 3.20e-14`), triangle-mesh and mixed-geometry collision pairs
  against Coal 3.0.3 (including Unitree G1 325 pairs/pose), and 100 articulated
  poses each on OpenUSD `cartpole.usda` and `six_dof_arm/v1.usda`.

**Known limits & release gates:** Multi-model SDF world analysis and closed-loop
OpenUSD kinematics remain explicitly unsupported (`unsupported_multi_model_world`,
`unsupported_closed_loop_articulation`); concave mesh collision uses conservative
convex hulls (`0` false negatives vs exact BVH); `NOASSERTION` benchmark repos are
unbundled; cross-account external fork-PR live testing is blocked by single-account
access. See [release checklist](../validation/RELEASE_CHECKLIST.md).

## Short demonstration script

Use [the three reproducible reviews](VALIDATION_DEMOS.md): show the 2.2 kg
modeled mass change and inertia tensor, narrow the elbow upper limit in a
temporary copy, then open [draft PR #2](https://github.com/paneendrakumar0/robotdiff/pull/2)
to show the real Action failure, SARIF alert, sticky comment, image, and report
artifact. Describe the calculations as model-derived evidence, not hardware
guarantees.
