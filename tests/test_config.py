"""Unit tests for `.robotdiff.yml` policy gates, budgets, ignores, and multi-pose checks."""

from __future__ import annotations

import json
import subprocess
from pathlib import Path

import pytest
from typer.testing import CliRunner

from robotdiff.ci import run_ci
from robotdiff.cli import app
from robotdiff.config import evaluate_policy, load_config
from robotdiff.diff_engine import Severity
from robotdiff.exceptions import RobotDiffError
from robotdiff.parsers import load_robot

FIXTURES = Path(__file__).parent / "fixtures"
runner = CliRunner()


def _write_test_arm(path: Path, *, payload_mass: float = 1.0, forearm_z: float = 0.0) -> None:
    inertial = (
        '<inertial><mass value="{m}"/>'
        '<inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial>'
    )
    xml = f"""<robot name="policy_arm">
  <link name="base">
    {inertial.format(m="3.0")}
    <collision><geometry><box size="0.2 0.2 0.2"/></geometry></collision>
  </link>
  <link name="upper">
    {inertial.format(m="1.5")}
    <collision>
      <origin xyz="0 0 0.2"/>
      <geometry><cylinder radius="0.04" length="0.4"/></geometry>
    </collision>
  </link>
  <link name="forearm">
    {inertial.format(m=payload_mass)}
    <collision>
      <origin xyz="0.2 0 {forearm_z}"/>
      <geometry><box size="0.4 0.06 0.06"/></geometry>
    </collision>
  </link>
  <link name="cam_optical_frame">
    <inertial>
      <mass value="-1.0"/>
      <inertia ixx="0" iyy="0" izz="0" ixy="0" ixz="0" iyz="0"/>
    </inertial>
    <visual><geometry><mesh filename="missing_cam.stl"/></geometry></visual>
  </link>
  <joint name="shoulder_joint" type="revolute">
    <parent link="base"/><child link="upper"/>
    <origin xyz="0 0 0.1"/><axis xyz="0 1 0"/>
    <limit lower="-2.0" upper="2.0" effort="20.0" velocity="2.0"/>
  </joint>
  <joint name="elbow_joint" type="revolute">
    <parent link="upper"/><child link="forearm"/>
    <origin xyz="0 0 0.4"/><axis xyz="0 1 0"/>
    <limit lower="-3.0" upper="3.0" effort="10.0" velocity="2.0"/>
  </joint>
  <joint name="cam_joint" type="fixed">
    <parent link="forearm"/><child link="cam_optical_frame"/>
    <origin xyz="0.4 0 0"/>
  </joint>
</robot>
"""
    path.write_text(xml, encoding="utf-8")


def test_budget_gates_pass_and_fail(tmp_path: Path) -> None:
    cfg_file = tmp_path / ".robotdiff.yml"
    cfg_file.write_text(
        """budgets:
  max_mass_delta_kg: 1.0
  max_mass_delta_pct: 12.0
  max_com_shift_mm: 40.0
  max_reach_delta_mm: 50.0
  max_gravity_torque_utilization_pct: 40.0
""",
        encoding="utf-8",
    )
    cfg = load_config(cfg_file)
    v1 = load_robot(FIXTURES / "arm_v1.urdf")
    v2 = load_robot(FIXTURES / "arm_v2.urdf")

    # arm_v1 -> arm_v2 breaches every tight budget
    # (+1.8 kg, +18.75%, 87.4mm CoM, +87.2mm reach, 56.6% torque).
    report = evaluate_policy(v1, v2, config=cfg)
    budget_errors = [r for r in report.regressions if r.code == "policy_budget_exceeded"]
    assert len(budget_errors) == 5
    assert all(r.severity == Severity.ERROR for r in budget_errors)

    # Identical model passes cleanly.
    clean_rep = evaluate_policy(v1, v1, config=cfg)
    assert not any(r.code == "policy_budget_exceeded" for r in clean_rep.regressions)


def test_ignore_links_and_multi_pose_policy_evaluation(tmp_path: Path) -> None:
    old_urdf = tmp_path / "old.urdf"
    new_urdf = tmp_path / "new.urdf"
    _write_test_arm(old_urdf, payload_mass=1.0)
    _write_test_arm(new_urdf, payload_mass=3.0)

    cfg_file = tmp_path / ".robotdiff.yml"
    cfg_file.write_text(
        """budgets:
  max_gravity_torque_utilization_pct: 35.0
checks:
  fail_on_new_self_collision: true
  ignore_links:
    - "*_optical_frame"
poses:
  horizontal_reach:
    shoulder_joint: 1.5707963
""",
        encoding="utf-8",
    )

    # Ignored *_optical_frame skips bad mass/missing mesh while horizontal_reach flags torque.
    res = runner.invoke(
        app,
        [
            str(old_urdf),
            str(new_urdf),
            "--config",
            str(cfg_file),
            "--format",
            "json",
            "--fail-on-regression",
        ],
    )
    assert res.exit_code == 1
    payload = json.loads(res.stdout)
    codes = [r["code"] for r in payload["regressions"]]
    msgs = [r["message"] for r in payload["regressions"]]
    assert "negative_mass" not in codes
    assert "missing_mesh" not in codes
    assert "policy_budget_exceeded" in codes
    assert any("[pose 'horizontal_reach']" in m for m in msgs)


def test_auto_discovery_and_ci_integration(tmp_path: Path) -> None:
    repo = tmp_path / "repo"
    repo.mkdir()
    subprocess.run(["git", "init", "-b", "main"], cwd=repo, check=True, capture_output=True)
    subprocess.run(["git", "config", "user.name", "Test User"], cwd=repo, check=True)
    subprocess.run(["git", "config", "user.email", "test@example.com"], cwd=repo, check=True)

    (repo / "robot.urdf").write_text((FIXTURES / "arm_v1.urdf").read_text(), encoding="utf-8")
    (repo / ".robotdiff.yml").write_text(
        "budgets:\n  max_com_shift_mm: 20.0\n",
        encoding="utf-8",
    )
    subprocess.run(["git", "add", "."], cwd=repo, check=True)
    subprocess.run(["git", "commit", "-m", "v1"], cwd=repo, check=True, capture_output=True)

    (repo / "robot.urdf").write_text((FIXTURES / "arm_v2.urdf").read_text(), encoding="utf-8")
    subprocess.run(["git", "add", "robot.urdf"], cwd=repo, check=True)
    subprocess.run(["git", "commit", "-m", "v2"], cwd=repo, check=True, capture_output=True)

    entries, comment_path, should_fail = run_ci(
        repo_root=repo,
        base_ref="HEAD~1",
        head_ref="HEAD",
        output_dir=repo / ".out",
        fail_on_regression=True,
    )
    assert should_fail is True
    assert len(entries) == 1
    assert any(r.code == "policy_budget_exceeded" for r in entries[0].report.regressions)
    md = comment_path.read_text(encoding="utf-8")
    assert "policy_budget_exceeded" in md
    assert "Policy (`.robotdiff.yml`): FAIL" in md
    assert "Self-collisions: PASS" in md


def test_invalid_config_raises_robotdiff_error(tmp_path: Path) -> None:
    with pytest.raises(RobotDiffError, match="not found"):
        load_config(tmp_path / "missing.yml")

    bad = tmp_path / "bad.yml"
    bad.write_text("budgets:\n  max_mass_delta_kg: -5\n", encoding="utf-8")
    with pytest.raises(RobotDiffError, match="non-negative"):
        load_config(bad)
