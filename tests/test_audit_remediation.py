"""Regression cases established by the independent v1.5.0 audit."""

from __future__ import annotations

import json
import math
import os
import re
import runpy
import subprocess
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

from robotdiff.analysis import compute_jacobian, sweep_workspace
from robotdiff.coordinates import build_joint_coordinate_map
from robotdiff.diff_engine import audit_model, diff_models
from robotdiff.exceptions import RobotDiffError
from robotdiff.impact import engineering_impact
from robotdiff.kinematics import compute_kinematics
from robotdiff.models import JointType
from robotdiff.parsers import load_robot
from robotdiff.zoo.cache import ModelCache
from robotdiff.zoo.cross_format import (
    _project_reference_gravity,
    _project_reference_jacobian,
    compare_robot_models,
)
from robotdiff.zoo.schema import ModelRepresentation, ZooModelEntry

ROOT = Path(__file__).resolve().parents[1]
MIMIC = ROOT / "tests" / "fixtures" / "audit_mimic_chain.urdf"


def test_independent_pinocchio_projection_avoids_double_counting() -> None:
    """The external reference has physical columns; RobotDiff exposes independent ones."""
    namespace = runpy.run_path(str(ROOT / "scripts" / "validate_zoo_100_worker.py"))
    robot = load_robot(MIMIC)
    names = list(robot.joints)
    fake_pin = SimpleNamespace(
        idx_vs=list(range(len(names))),
        existJointName=lambda name: name in names,
        getJointId=lambda name: names.index(name),
    )
    physical_jacobian = np.zeros((6, len(names)))
    physical_gravity = np.zeros(len(names))
    physical_jacobian[2, names.index("j1")] = -2.0
    physical_jacobian[2, names.index("j2")] = -1.0
    physical_gravity[names.index("j1")] = -19.6133
    physical_gravity[names.index("j2")] = -9.80665
    projected = namespace["_project_pin_jacobian"](
        robot, fake_pin, physical_jacobian, ["j1"]
    )
    assert projected[2, 0] == pytest.approx(-4.0)
    assert namespace["_pin_gravity_load"](
        robot, fake_pin, physical_gravity, "j1"
    ) == pytest.approx(39.2266)
    assert namespace["_pin_gravity_load"](
        robot, fake_pin, physical_gravity, "j2"
    ) == pytest.approx(9.80665)


def test_cross_format_mimic_pose_uses_independent_coordinates() -> None:
    robot = load_robot(MIMIC)
    compared = compare_robot_models(
        robot, robot, robot_id="audit_mimic", rep_a_id="a", rep_b_id="b"
    )
    physical = compared["physical_comparison"]
    assert physical["matched_actuated_joints"] == 2
    assert physical["sampled_independent_joint_pairs"] == 1
    assert physical["fk_sampled_pose_max_pos_diff_m"] == 0.0
    assert physical["gravity_torque_max_diff_nm"] == 0.0


def test_cross_format_reference_projection_applies_virtual_work_once() -> None:
    robot = load_robot(MIMIC)
    mapping = build_joint_coordinate_map(robot, {"j1": 0.0})
    physical_jacobian = np.zeros((6, 2))
    physical_jacobian[2] = [-2.0, -1.0]
    projected = _project_reference_jacobian(
        physical_jacobian, ["j1"], mapping, {"j1": 0, "j2": 1}
    )
    assert projected[2, 0] == pytest.approx(-4.0)
    physical_gravity = np.array([-19.6133, -9.80665])
    assert _project_reference_gravity(
        "j1", mapping, {"j1": 0, "j2": 1}, physical_gravity
    ) == pytest.approx(-39.2266)
    assert _project_reference_gravity(
        "j2", mapping, {"j1": 0, "j2": 1}, physical_gravity
    ) == pytest.approx(-9.80665)


def test_auditor_mimic_jacobian_and_effort_at_100_poses() -> None:
    model = load_robot(MIMIC)
    rng = np.random.default_rng(20270101)
    for q in rng.uniform(-0.6, 0.6, 100):
        pose = {"j1": float(q)}
        metrics = compute_jacobian(model, ee_link="ee", joint_positions=pose)
        assert metrics is not None
        assert metrics.active_joints == ["j1"]
        expected = np.array(
            [-math.sin(q) - 3 * math.sin(3 * q), 0, -math.cos(q) - 3 * math.cos(3 * q)]
        )
        assert np.allclose(metrics.jacobian[:3, 0], expected, atol=1e-9, rtol=0)
        epsilon = 1e-6
        plus = compute_kinematics(model, joint_positions={"j1": float(q + epsilon)})
        minus = compute_kinematics(model, joint_positions={"j1": float(q - epsilon)})
        finite_difference = (
            plus.link_transforms["ee"][:3, 3] - minus.link_transforms["ee"][:3, 3]
        ) / (2 * epsilon)
        assert np.allclose(metrics.jacobian[:3, 0], finite_difference, atol=1e-8, rtol=0)

    zero = compute_kinematics(model, joint_positions={"j1": 0.0})
    assert zero.gravity_loads["j1"].torque_nm == pytest.approx(39.2266, abs=1e-6)
    assert zero.gravity_loads["j1"].utilization_pct == pytest.approx(130.7553333333)
    report = audit_model(model, joint_positions={"j1": 0.0})
    assert any(r.code == "gravity_torque_exceeds_effort_limit" for r in report.regressions)


@pytest.mark.parametrize(
    ("multiplier", "offset", "nested", "branched", "joint_type"),
    [
        (2.0, 0.0, False, False, "revolute"),
        (-1.5, 0.25, False, False, "revolute"),
        (0.0, -0.2, False, False, "revolute"),
        (1.5, 0.1, True, False, "revolute"),
        (-2.0, 0.2, False, True, "revolute"),
        (2.0, 0.05, False, False, "prismatic"),
    ],
)
def test_mimic_mapping_jacobian_and_virtual_work_100_poses(
    tmp_path: Path, multiplier: float, offset: float, nested: bool,
    branched: bool, joint_type: str,
) -> None:
    axis = "0 0 1" if joint_type == "prismatic" else "0 1 0"
    j2_parent = "base" if branched else "l1"
    links = ['<link name="base"/>']
    for name in ("l1", "l2", "l3"):
        links.append(
            f'<link name="{name}"><inertial><mass value="1"/>'
            '<inertia ixx="0.01" iyy="0.01" izz="0.01" '
            'ixy="0" ixz="0" iyz="0"/></inertial></link>'
        )
    joints = [
        f'<joint name="j1" type="{joint_type}"><parent link="base"/>'
        f'<child link="l1"/><axis xyz="{axis}"/>'
        '<limit lower="-1" upper="1" effort="100" velocity="1"/></joint>',
        f'<joint name="j2" type="{joint_type}"><parent link="{j2_parent}"/>'
        f'<child link="l2"/><origin xyz="1 0 0"/><axis xyz="{axis}"/>'
        f'<mimic joint="j1" multiplier="{multiplier}" offset="{offset}"/></joint>',
    ]
    if nested:
        joints.append(
            f'<joint name="j3" type="{joint_type}"><parent link="l2"/>'
            f'<child link="l3"/><origin xyz="1 0 0"/><axis xyz="{axis}"/>'
            '<mimic joint="j2" multiplier="-0.5" offset="0.3"/></joint>'
        )
    else:
        joints.append('<joint name="j3" type="fixed"><parent link="l2"/>'
                      '<child link="l3"/><origin xyz="1 0 0"/></joint>')
    path = tmp_path / "coupled.urdf"
    path.write_text('<robot name="coupled">' + "".join(links + joints) + '</robot>')
    model = load_robot(path)
    end = "l3"
    rng = np.random.default_rng(20270101)
    eps = 1e-6
    gravity = np.array([0.0, 0.0, -9.80665])
    for q in rng.uniform(-0.7, 0.7, 100):
        pose = {"j1": float(q)}
        mapping = build_joint_coordinate_map(model, pose)
        assert mapping.positions["j2"] == pytest.approx(multiplier * q + offset)
        if nested:
            assert mapping.positions["j3"] == pytest.approx(
                -0.5 * (multiplier * q + offset) + 0.3
            )
        plus = compute_kinematics(model, joint_positions={"j1": float(q + eps)})
        minus = compute_kinematics(model, joint_positions={"j1": float(q - eps)})
        metrics = compute_jacobian(model, ee_link=end, joint_positions=pose)
        assert metrics is not None and metrics.active_joints == ["j1"]
        derivative = (
            plus.link_transforms[end][:3, 3] - minus.link_transforms[end][:3, 3]
        ) / (2 * eps)
        assert np.allclose(metrics.jacobian[:3, 0], derivative, atol=1e-8, rtol=0)
        virtual_work = sum(
            model.links[name].mass
            * float(np.dot(gravity, (plus.link_com_world[name] - minus.link_com_world[name])))
            / (2 * eps)
            for name in model.links
        )
        center = compute_kinematics(model, joint_positions=pose)
        assert center.gravity_loads["j1"].torque_nm == pytest.approx(
            virtual_work, abs=1e-7
        )
        assert center.gravity_loads["j2"].effort_limit is None

    compared = compare_robot_models(
        model, model, robot_id="coupled", rep_a_id="a", rep_b_id="b"
    )
    assert compared["physical_comparison"]["sampled_independent_joint_pairs"] == 1
    assert compared["physical_comparison"]["fk_sampled_pose_max_pos_diff_m"] == 0.0


def test_mimic_invalid_graphs_and_overrides() -> None:
    model = load_robot(MIMIC)
    model.joints["j2"].mimic_joint = "missing"
    with pytest.raises(RobotDiffError, match="missing master"):
        compute_kinematics(model)
    model.joints["j2"].mimic_joint = "j1"
    model.joints["j1"].mimic_joint = "j2"
    with pytest.raises(RobotDiffError, match="Cyclic mimic"):
        compute_kinematics(model)
    model.joints["j1"].mimic_joint = None
    model.joints["j2"].joint_type = JointType.PRISMATIC
    with pytest.raises(RobotDiffError, match="incompatible types"):
        compute_kinematics(model)
    model.joints["j2"].joint_type = JointType.REVOLUTE
    with pytest.raises(RobotDiffError, match="override conflicts"):
        compute_kinematics(model, joint_positions={"j1": 0.2, "j2": 0.0})
    valid = compute_kinematics(model, joint_positions={"j1": 0.2, "j2": 0.4})
    assert valid.link_transforms["ee"].shape == (4, 4)


def test_mimic_workspace_peak_uses_master_effort() -> None:
    model = load_robot(MIMIC)
    samples = 100
    sweep = sweep_workspace(model, samples=samples, seed=20270101, ee_link="ee")
    draws = np.random.default_rng(20270101).uniform(-1, 1, size=(samples, 1))
    reference = max(
        abs(compute_kinematics(model, joint_positions={"j1": float(q[0])})
            .gravity_loads["j1"].torque_nm)
        for q in draws
    )
    assert sweep.joint_peaks["j1"].peak_abs_torque == pytest.approx(reference, abs=1e-8)


def test_branch_master_without_direct_payload_still_reports_coupled_load() -> None:
    model = load_robot(MIMIC)
    model.joints["j2"].parent = "base"
    model.links["arm"].mass = 0.0
    pose = {"j1": 0.0}
    kin = compute_kinematics(model, joint_positions=pose)
    assert kin.gravity_loads["j1"].downstream_mass_kg == 0.0
    assert kin.gravity_loads["j1"].torque_nm == pytest.approx(19.6133, abs=1e-6)
    jac = compute_jacobian(model, ee_link="ee", joint_positions=pose)
    assert jac is not None and jac.active_joints == ["j1"]
    assert jac.jacobian[2, 0] == pytest.approx(-2.0)
    audit = audit_model(model, joint_positions=pose)
    assert any(load.joint_name == "j1" for load in audit.gravity_loads)
    sweep = sweep_workspace(model, samples=100, seed=20270101, ee_link="ee")
    assert sweep.joint_peaks["j1"].peak_abs_torque > 0


def test_mimic_manipulability_matches_finite_difference_100_poses() -> None:
    model = load_robot(ROOT / "tests" / "fixtures" / "audit_mimic_manipulability.urdf")
    rng = np.random.default_rng(20270103)
    observed: list[float] = []
    eps = 1e-6
    for values in rng.uniform(-0.5, 0.5, size=(100, 3)):
        pose = dict(zip(("j1", "j2", "j3"), map(float, values), strict=True))
        metrics = compute_jacobian(model, ee_link="ee", joint_positions=pose)
        assert metrics is not None and metrics.active_joints == ["j1", "j2", "j3"]
        columns = []
        for name in metrics.active_joints:
            plus = {**pose, name: pose[name] + eps}
            minus = {**pose, name: pose[name] - eps}
            p_plus = compute_kinematics(model, joint_positions=plus).link_transforms["ee"][:3, 3]
            p_minus = compute_kinematics(model, joint_positions=minus).link_transforms["ee"][:3, 3]
            columns.append((p_plus - p_minus) / (2 * eps))
        reference = np.column_stack(columns)
        reference_manipulability = math.sqrt(
            max(0.0, float(np.linalg.det(reference @ reference.T)))
        )
        assert np.allclose(metrics.jacobian[:3], reference, atol=1e-8, rtol=0)
        assert metrics.manipulability_trans == pytest.approx(
            reference_manipulability, abs=1e-8
        )
        observed.append(reference_manipulability)
    assert max(observed) > 0.01


def test_engineering_impact_keeps_mimic_change_as_review_prompt() -> None:
    import copy

    old = load_robot(MIMIC)
    new = copy.deepcopy(old)
    new.joints["j2"].mimic_multiplier = 1.0
    report = diff_models(old, new, joint_positions={"j1": 0.0})
    master = next(d for d in report.gravity_diffs if d.joint_name == "j1")
    assert master.torque_old == pytest.approx(39.2266)
    assert master.torque_new == pytest.approx(29.41995)
    impact = engineering_impact(report)
    assert "j2" in impact["verified_structural_changes"]["modified_joints"]
    assert impact["potential_engineering_consequences"]
    assert "Physical safety has not been established." in impact["unsupported_conclusions"]


def _restricted_entry() -> tuple[ZooModelEntry, ModelRepresentation]:
    rep = ModelRepresentation(
        id="audit_dummy@urdf",
        format="urdf",
        source_ecosystem="audit_fixture",
        source_type="git",
        repository="https://example.invalid/dummy.git",
        revision="0" * 40,
        entry_point="robot.urdf",
        license="LicenseRef-Review",
        auto_download_allowed=False,
    )
    entry = ZooModelEntry(
        id="audit_dummy", name="Audit dummy", manufacturer="Audit", category="manipulator",
        dof=0, variants=[], primary_format="urdf", representations=[rep],
    )
    return entry, rep


def test_restricted_cache_is_gated_in_online_and_offline_modes(tmp_path: Path) -> None:
    entry, rep = _restricted_entry()
    cache = ModelCache(cache_dir=tmp_path)
    _, slot_root = cache._slot_dir_and_key(rep)
    slot_root.mkdir(parents=True)
    (slot_root / "robot.urdf").write_text('<robot name="dummy"><link name="base"/></robot>')
    for offline in (False, True):
        with pytest.raises(RobotDiffError, match="^Automatic download blocked"):
            cache.fetch(entry, rep, offline=offline)
    assert (slot_root / "robot.urdf").is_file()
    authorized = ModelCache(cache_dir=tmp_path, allow_restricted_downloads=True)
    assert authorized.fetch(entry, rep, offline=True).entry_path == slot_root / "robot.urdf"


def test_full_corpus_runner_does_not_override_restricted_gate() -> None:
    source = (ROOT / "scripts" / "run_zoo_full_645.py").read_text(encoding="utf-8")
    assert not re.search(r"allow_restricted_downloads\s*=\s*True", source)


def test_full_corpus_resume_rejects_foreign_commit(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch,
) -> None:
    checkpoint = tmp_path / "checkpoint.json"
    checkpoint.write_text(json.dumps({
        "summary": {"git_commit": "unrelated-commit"}, "results": [],
    }), encoding="utf-8")
    monkeypatch.syspath_prepend(str(ROOT / "scripts"))
    runner = runpy.run_path(str(ROOT / "scripts" / "run_zoo_full_645.py"))
    main = runner["main"]
    monkeypatch.setitem(
        main.__globals__, "_acquire_batch_lock", lambda _root: SimpleNamespace(close=lambda: None)
    )
    monkeypatch.setattr(sys, "argv", [
        "run_zoo_full_645.py", "--resume", "--cache-dir", str(tmp_path / "cache"),
        "--output", str(checkpoint),
    ])
    with pytest.raises(ValueError, match="different commit"):
        main()


def test_full_corpus_equivalent_checkpoint_requires_real_ancestor(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.syspath_prepend(str(ROOT / "scripts"))
    runner = runpy.run_path(str(ROOT / "scripts" / "run_zoo_full_645.py"))
    equivalent = runner["_equivalent_packaged_source"]
    head = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
    assert equivalent(head, head)
    assert not equivalent("not-a-commit", head)


def test_full_corpus_labels_license_block_separately(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.syspath_prepend(str(ROOT / "scripts"))
    runner = runpy.run_path(str(ROOT / "scripts" / "run_zoo_full_645.py"))
    classify = runner["_classify_download_error"]
    assert classify(RobotDiffError("Automatic download blocked for 'dummy'")) == (
        "blocked_restricted_license"
    )
    assert classify(RobotDiffError("model exceeds byte budget")) == "blocked_security_or_budget"
    assert classify(TimeoutError("fetch timed out")) == "fetch_timeout"


@pytest.mark.skipif(os.name != "posix", reason="full-corpus runner requires POSIX timers")
def test_full_corpus_fetch_has_wall_clock_limit(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.syspath_prepend(str(ROOT / "scripts"))
    runner = runpy.run_path(str(ROOT / "scripts" / "run_zoo_full_645.py"))
    slow_cache = SimpleNamespace(fetch=lambda *_args, **_kwargs: time.sleep(0.2))
    started = time.monotonic()
    with pytest.raises(TimeoutError, match="wall-clock fetch limit"):
        runner["_fetch_with_deadline"](slow_cache, None, None, 0.02)
    assert time.monotonic() - started < 0.15


def test_full_corpus_reuses_pinned_source_timeout(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.syspath_prepend(str(ROOT / "scripts"))
    runner = runpy.run_path(str(ROOT / "scripts" / "run_zoo_full_645.py"))
    evaluate = runner["_evaluate_cached_batch"]
    entry, rep = _restricted_entry()
    calls = 0

    def timed_out(*_args: object) -> None:
        nonlocal calls
        calls += 1
        raise TimeoutError("dummy source exceeded wall-clock fetch limit")

    monkeypatch.setitem(evaluate.__globals__, "_fetch_with_deadline", timed_out)
    source_timeouts: dict[str, str] = {}
    rows = evaluate(
        [(entry, rep), (entry, rep)], cache=ModelCache(cache_dir=tmp_path),
        timeout_seconds=1, fetch_timeout_seconds=1, memory_mib=128, workers=1,
        render_enabled=False, phase3_cov={}, source_timeouts=source_timeouts,
    )
    assert calls == 1
    assert [r["download_status"] for r in rows] == [
        "fetch_timeout", "source_fetch_timeout_inherited",
    ]
    assert all(r["status"] == "unresolved" for r in rows)


def test_stage_prefetch_never_retrieves_restricted_entry(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    entry, rep = _restricted_entry()

    def forbidden(*args: object, **kwargs: object) -> None:
        raise AssertionError("restricted upstream fetch was attempted")

    runner = runpy.run_path(str(ROOT / "scripts" / "run_zoo_stages.py"))
    prefetch = runner["_prefetch_stage_sources"]
    monkeypatch.setitem(prefetch.__globals__, "_prefetch_git_slot", forbidden)
    cache = ModelCache(cache_dir=tmp_path)
    errors = prefetch([entry], cache=cache, all_formats=True, fetch_workers=1)
    assert "Restricted asset" in errors[rep.id]


def test_release_claims_identify_historical_evidence() -> None:
    full = json.loads((ROOT / "validation" / "zoo_full_645_results.json").read_text())
    numerical = json.loads((ROOT / "validation" / "zoo_numerical_100_results.json").read_text())
    assert full["summary"]["git_commit"] != numerical["git_commit"]
    readme = (ROOT / "README.md").read_text(encoding="utf-8")
    assert "historical benchmark" in readme.lower()
    assert full["summary"]["git_commit"][:12] in readme
    assert numerical["git_commit"][:12] in readme
    for name in (
        "REPORT.md", "COMPATIBILITY.md", "ZOO_REPORT.md", "NUMERICAL_REPORT_100.md",
        "NUMERICAL_REPORT.md",
    ):
        report = (ROOT / "validation" / name).read_text(encoding="utf-8")
        assert "**Historical evidence:**" in report


def test_candidate_citation_version_has_no_unpublished_release_date() -> None:
    citation = yaml.safe_load((ROOT / "CITATION.cff").read_text(encoding="utf-8"))
    assert citation["version"] == "1.5.1"
    assert "date-released" not in citation


def test_package_only_quickstart_is_self_contained(tmp_path: Path) -> None:
    readme = (ROOT / "README.md").read_text(encoding="utf-8")
    if os.name == "nt":
        match = re.search(
            r"<!-- package-only-quickstart-windows -->\n```powershell\n(.*?)\n```",
            readme,
            re.S,
        )
        command = ["pwsh", "-NoProfile", "-NonInteractive", "-Command"]
    else:
        match = re.search(r"<!-- package-only-quickstart -->\n```bash\n(.*?)\n```", readme, re.S)
        command = ["bash", "-e", "-c"]
    assert match, "README lacks a marked package-only quickstart"
    env = {**os.environ, "PATH": str(Path(sys.executable).parent) + os.pathsep + os.environ["PATH"]}
    result = subprocess.run(
        [*command, match.group(1)],
        cwd=tmp_path,
        capture_output=True,
        text=True,
        timeout=30,
        env=env,
    )
    assert result.returncode == 0, result.stderr
    assert "example" in result.stdout.lower()
