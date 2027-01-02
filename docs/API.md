# Python API Reference

RobotDiff exposes two primary Python namespaces without requiring ROS:

- `robotdiff`: loading, kinematics, Jacobian, workspace sweeps, self-collision, SRDF validation, diffs/audits, policy evaluation, rendering, and SARIF/Markdown/JSON formatting.
- `robotdiff.zoo`: offline Model Zoo registry queries, on-demand bounded caching, validation workers, cross-format comparisons, and MuJoCo/Pinocchio adapters.

All exported functions and dataclasses below match [`src/robotdiff/__init__.py`](../src/robotdiff/__init__.py) and [`src/robotdiff/zoo/__init__.py`](../src/robotdiff/zoo/__init__.py).

## Loading and Format Detection

```python
from robotdiff import detect_format, load_robot, resolve_robot_input
from contextlib import ExitStack

fmt = detect_format("examples/six_dof_arm/v1.urdf")
model = load_robot("examples/six_dof_arm/v1.urdf")
# Or for Xacro with arguments:
# model = load_robot("robot.xacro", use_xacro_cli=True, xacro_args={"name": "arm"})

# Resolve local paths, file:// URIs, or git ref specs (e.g. HEAD~1:robot.urdf):
with ExitStack() as stack:
    path, label = resolve_robot_input("examples/six_dof_arm/v2.urdf", stack=stack)
    updated = load_robot(path)
```

Direct format parsers are also exported (`parse_urdf`, `parse_xacro`, `parse_mjcf`, `parse_sdf`, `parse_usd`, `parse_usd_string`).

## Kinematics, Jacobians, Workspace, and Collision

```python
from robotdiff import (
    compute_kinematics,
    compute_jacobian,
    sweep_workspace,
    check_self_collisions,
    find_default_ee_link,
)

pose = {"j2_shoulder_lift": 0.6, "j3_elbow": -0.4}
kin = compute_kinematics(model, joint_positions=pose)
print(kin.total_mass_kg, kin.com_world_m, kin.reach_mm)

ee = find_default_ee_link(model)
jac = compute_jacobian(model, ee_link=ee, kinematics=kin)
if jac is not None:
    print(jac.ee_link, jac.manipulability_trans, jac.condition_number)

sweep = sweep_workspace(model, samples=200, seed=42, ee_link=ee)
print(sweep.hull_volume_m3, sweep.max_reach_mm)

col = check_self_collisions(model, kinematics=kin, compute_clearance=True)
print(len(col.colliding_pairs), col.min_clearance_m)
```

> **Note:** `sweep_workspace` estimates reach and peak gravity torques using deterministic pseudo-random sampling (`seed=42` by default). Treat sampled maxima as numerical estimates rather than global extrema proofs.

For supported one-degree-of-freedom URDF mimic joints, supply positions for independent
master joints. A follower uses its multiplier and offset, including nested mimic chains.
An explicit follower position must agree with the derived value or evaluation raises an
error. Revolute/continuous joints may mimic one another; prismatic joints may mimic
prismatic joints. Missing references, cycles, and mixed linear/rotary mimic mechanisms
raise an error rather than producing numerical results. `jac.active_joints`, master
gravity loads, workspace peaks, and master effort utilization use independent coordinates.
The physical follower's gravity load remains available in `kin.gravity_loads` for API
compatibility, but it has no independent effort-limit utilization.

## Auditing, Diffing, and Policy Gates

```python
from robotdiff import (
    audit_model,
    audit_policy,
    diff_models,
    evaluate_policy,
    load_config,
    format_json,
    format_markdown,
    format_sarif,
)

audit = audit_model(model, sweep_samples=100)
report = diff_models(model, updated, joint_positions=pose, sweep_samples=100)

cfg = load_config(".robotdiff.example.yml")
gated = evaluate_policy(model, updated, config=cfg)

md_text = format_markdown(gated)
json_text = format_json(gated)
sarif_text = format_sarif(gated, artifact_uri="examples/six_dof_arm/v2.urdf")
```

For MoveIt SRDF files, use `parse_srdf`, `find_sibling_srdf`, `validate_srdf`, and `diff_srdf`.

## Rendering (PNG, SVG, and Interactive HTML)

```python
from robotdiff import RenderViews, render_ghost_diff, render_html_diff

render_ghost_diff(
    model,
    updated,
    "diff-quad.png",
    report=report,
    joint_positions=pose,
    views=RenderViews.QUAD,
)
render_html_diff(model, updated, "diff.html", report=report, joint_positions=pose)
```

## Model Zoo API (`robotdiff.zoo`)

```python
from robotdiff.zoo import (
    load_registry,
    search_models,
    get_model,
    ModelCache,
    load_cached_robot,
    compare_cached_representations,
    validate_representation,
)

reg = load_registry()  # Offline bundled registry index (500 models / 645 representations)
hits = search_models(reg, "panda", redistribution_only=True)
entry, rep = get_model(reg, "zoo:franka_emika_panda@urdf")

cache = ModelCache(
    max_cache_mb=4096,
    max_model_mb=250,
    strict_storage_limit=False,
    allow_restricted_downloads=False,  # Keep restricted OEM/NC/uncertain downloads gated
)
cached = cache.fetch(entry, rep, offline=False, verify_integrity=True)
panda = load_cached_robot(cached)

# Cross-format comparison on dual-format robots:
m_mjcf, r_mjcf = get_model(reg, "zoo:franka_emika_panda@mjcf")
cached_mjcf = cache.fetch(m_mjcf, r_mjcf, offline=False, verify_integrity=True)
cmp_dict = compare_cached_representations(cached, cached_mjcf, robot_id=entry.id)
```

> **Licensing note:** Indexing metadata with `load_registry()` works completely offline without fetching upstream assets. Downloading models whose upstream rights are restricted or uncertain requires explicit user confirmation (`--accept-restricted-license` on the CLI or `allow_restricted_downloads=True` in `ModelCache`).
