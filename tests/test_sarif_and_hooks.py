"""Tests for source line tracking, SARIF 2.1.0 output, CI sanitization, and pre-commit hooks."""

from __future__ import annotations

import json
import subprocess
from pathlib import Path

import pytest
import yaml
from typer.testing import CliRunner

from robotdiff.ci import run_ci
from robotdiff.cli import app
from robotdiff.exceptions import RobotDiffError
from robotdiff.hooks import app as hook_app
from robotdiff.hooks import is_robot_description_file

FIXTURES = Path(__file__).parent / "fixtures"
REPO_ROOT = Path(__file__).resolve().parent.parent
cli_runner = CliRunner()


def _line_containing(path: Path, needle: str) -> int:
    for idx, line in enumerate(path.read_text(encoding="utf-8").splitlines(), start=1):
        if needle in line:
            return idx
    raise AssertionError(f"Pattern {needle!r} not found in {path}")


def _git(repo: Path, *args: str) -> str:
    proc = subprocess.run(
        ["git", *args],
        cwd=str(repo),
        capture_output=True,
        text=True,
        check=True,
    )
    return proc.stdout.strip()


def _init_git_repo(repo: Path) -> None:
    _git(repo, "init", "-b", "main")
    _git(repo, "config", "user.name", "Test Bot")
    _git(repo, "config", "user.email", "test@example.com")


def test_sarif_210_structure_and_exact_source_lines_across_formats(tmp_path: Path) -> None:
    bad_urdf = FIXTURES / "arm_v2_bad_inertia.urdf"
    link2_line = _line_containing(bad_urdf, '<link name="link2">')
    link3_line = _line_containing(bad_urdf, '<link name="link3">')

    res = cli_runner.invoke(app, [str(bad_urdf), "--format", "sarif"])
    assert res.exit_code == 0, res.output
    sarif = json.loads(res.stdout)

    assert sarif["version"] == "2.1.0"
    assert "sarif-2.1.0.json" in sarif["$schema"]
    assert len(sarif["runs"]) == 1
    run = sarif["runs"][0]
    assert run["tool"]["driver"]["name"] == "robotdiff"
    rule_ids = {r["id"] for r in run["tool"]["driver"]["rules"]}
    assert {"non_positive_definite_inertia", "triangle_inequality_violation"} <= rule_ids

    by_rule = [
        (item["ruleId"], item["level"], item["locations"][0]["physicalLocation"])
        for item in run["results"]
    ]
    lines_by_rule = {
        (rid, loc["region"]["startLine"]): loc["artifactLocation"]["uri"]
        for rid, _, loc in by_rule
    }
    assert lines_by_rule[("non_positive_definite_inertia", link2_line)] == (
        "tests/fixtures/arm_v2_bad_inertia.urdf"
    )
    assert lines_by_rule[("triangle_inequality_violation", link3_line)] == (
        "tests/fixtures/arm_v2_bad_inertia.urdf"
    )
    assert by_rule[0][2]["artifactLocation"]["uriBaseId"] == "%SRCROOT%"

    # Verify SDF inverted limits, USDA negative mass, and MJCF missing mesh line numbers.
    sdf_file = tmp_path / "bad_joint.sdf"
    sdf_file.write_text(
        """<?xml version="1.0"?>
<sdf version="1.8">
  <model name="bad_sdf">
    <link name="base">
      <inertial><mass>2.0</mass><inertia><ixx>0.1</ixx><iyy>0.1</iyy><izz>0.1</izz></inertia></inertial>
    </link>
    <link name="arm">
      <inertial><mass>1.0</mass><inertia><ixx>0.05</ixx><iyy>0.05</iyy><izz>0.05</izz></inertia></inertial>
    </link>
    <joint name="j_bad" type="revolute">
      <parent>base</parent>
      <child>arm</child>
      <axis><xyz>0 0 1</xyz><limit><lower>1.0</lower><upper>-1.0</upper></limit></axis>
    </joint>
  </model>
</sdf>
""",
        encoding="utf-8",
    )
    sdf_res = cli_runner.invoke(app, [str(sdf_file), "--format", "sarif"])
    assert sdf_res.exit_code == 0, sdf_res.output
    sdf_sarif = json.loads(sdf_res.stdout)["runs"][0]["results"]
    inv = next(r for r in sdf_sarif if r["ruleId"] == "inverted_joint_limits")
    assert inv["level"] == "error"
    assert inv["locations"][0]["physicalLocation"]["region"]["startLine"] == _line_containing(
        sdf_file, '<joint name="j_bad"'
    )

    usda_file = tmp_path / "bad_usd.usda"
    usda_file.write_text(
        """#usda 1.0
(
  upAxis = "Z"
)
def Xform "robot"
{
  def Xform "base" (
    prepend apiSchemas = ["PhysicsMassAPI"]
  )
  {
    float physics:mass = -2.5
    float3 physics:diagonalInertia = (0.1, 0.1, 0.1)
  }
}
""",
        encoding="utf-8",
    )
    usda_res = cli_runner.invoke(app, [str(usda_file), "--format", "sarif"])
    assert usda_res.exit_code == 0, usda_res.output
    usda_results = json.loads(usda_res.stdout)["runs"][0]["results"]
    neg_mass = next(r for r in usda_results if r["ruleId"] == "negative_mass")
    assert neg_mass["locations"][0]["physicalLocation"]["region"]["startLine"] == _line_containing(
        usda_file, 'def Xform "base"'
    )

    mjcf_file = tmp_path / "missing_mesh.xml"
    mjcf_file.write_text(
        """<mujoco model="mesh_test">
  <asset>
    <mesh name="missing" file="does_not_exist.stl"/>
  </asset>
  <worldbody>
    <body name="link1">
      <inertial pos="0 0 0" mass="1.0" diaginertia="0.01 0.01 0.01"/>
      <geom type="mesh" mesh="missing"/>
    </body>
  </worldbody>
</mujoco>
""",
        encoding="utf-8",
    )
    mjcf_res = cli_runner.invoke(app, [str(mjcf_file), "--format", "sarif"])
    assert mjcf_res.exit_code == 0, mjcf_res.output
    mjcf_results = json.loads(mjcf_res.stdout)["runs"][0]["results"]
    miss = next(r for r in mjcf_results if r["ruleId"] == "missing_mesh")
    assert miss["level"] == "warning"
    assert miss["locations"][0]["physicalLocation"]["region"]["startLine"] == _line_containing(
        mjcf_file, '<geom type="mesh" mesh="missing"/>'
    )


def test_ci_sarif_output_and_path_sanitization(tmp_path: Path) -> None:
    repo = tmp_path / "repo"
    repo.mkdir()
    _init_git_repo(repo)
    (repo / "robots").mkdir()
    urdf = repo / "robots" / "arm.urdf"
    urdf.write_text((FIXTURES / "arm_v1.urdf").read_text(encoding="utf-8"), encoding="utf-8")
    _git(repo, "add", ".")
    _git(repo, "commit", "-m", "v1")
    base_sha = _git(repo, "rev-parse", "HEAD")

    bad_text = (FIXTURES / "arm_v2_bad_inertia.urdf").read_text(encoding="utf-8")
    urdf.write_text(bad_text, encoding="utf-8")
    _git(repo, "add", ".")
    _git(repo, "commit", "-m", "introduce bad inertia")
    head_sha = _git(repo, "rev-parse", "HEAD")

    _, _, should_fail = run_ci(
        repo_root=repo,
        base_ref=base_sha,
        head_ref=head_sha,
        fail_on_regression=True,
        sarif_output="reports/robotdiff.sarif",
    )
    assert should_fail is True
    sarif_path = repo / "reports" / "robotdiff.sarif"
    assert sarif_path.is_file()
    sarif = json.loads(sarif_path.read_text(encoding="utf-8"))
    results = sarif["runs"][0]["results"]
    assert len(results) >= 3
    loc = results[0]["locations"][0]["physicalLocation"]
    assert loc["artifactLocation"]["uri"] == "robots/arm.urdf"
    assert loc["artifactLocation"]["uriBaseId"] == "%SRCROOT%"
    assert loc["region"]["startLine"] == _line_containing(urdf, '<link name="link2">')

    # Reject traversal and workflow-command injection in sarif_output and branch names.
    with pytest.raises(RobotDiffError):
        run_ci(repo_root=repo, base_ref=base_sha, head_ref=head_sha, sarif_output="../escape.sarif")
    with pytest.raises(RobotDiffError):
        run_ci(
            repo_root=repo,
            base_ref=base_sha,
            head_ref=head_sha,
            sarif_output=str(tmp_path / "outside.sarif"),
        )
    with pytest.raises(RobotDiffError):
        run_ci(
            repo_root=repo,
            base_ref=base_sha,
            head_ref=head_sha,
            sarif_output="bad\n::error::inject",
        )
    with pytest.raises(RobotDiffError):
        run_ci(
            repo_root=repo,
            base_ref=base_sha,
            head_ref=head_sha,
            upload_images_branch="main\n::set-output name=x::1",
        )


def test_pre_commit_hooks_yaml_and_cli_behavior(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    hooks_cfg = yaml.safe_load((REPO_ROOT / ".pre-commit-hooks.yaml").read_text(encoding="utf-8"))
    assert [h["id"] for h in hooks_cfg] == ["robotdiff-audit", "robotdiff-head-diff"]
    for h in hooks_cfg:
        assert h["language"] == "python"
        assert h["entry"].startswith("robotdiff-hook ")

    pkg_xml = tmp_path / "package.xml"
    pkg_xml.write_text(
        '<package format="3"><name>my_bot</name><version>0.1.0</version></package>',
        encoding="utf-8",
    )
    launch_xml = tmp_path / "bringup.launch.xml"
    launch_xml.write_text("<launch><node pkg=\"rviz2\"/></launch>", encoding="utf-8")
    mjcf_xml = tmp_path / "arm.xml"
    mjcf_xml.write_text((FIXTURES / "arm_v1.xml").read_text(encoding="utf-8"), encoding="utf-8")

    assert is_robot_description_file(pkg_xml) is False
    assert is_robot_description_file(launch_xml) is False
    assert is_robot_description_file(mjcf_xml) is True

    # Audit skips non-robot XMLs cleanly and passes on valid models.
    res_ok = cli_runner.invoke(
        hook_app,
        ["audit", str(pkg_xml), str(launch_xml), str(mjcf_xml), str(FIXTURES / "arm_v1.urdf")],
    )
    assert res_ok.exit_code == 0, res_ok.output

    # Bad inertia fails even when mixed with package.xml.
    res_bad = cli_runner.invoke(
        hook_app,
        ["audit", str(pkg_xml), str(FIXTURES / "arm_v2_bad_inertia.urdf")],
    )
    assert res_bad.exit_code == 1

    # Test head-diff against HEAD and .robotdiff.yml inside a git repository.
    repo = tmp_path / "hook_repo"
    repo.mkdir()
    _init_git_repo(repo)
    (repo / ".robotdiff.yml").write_text("budgets:\n  max_mass_delta_kg: 0.4\n", encoding="utf-8")
    arm = repo / "arm.urdf"
    arm.write_text((FIXTURES / "arm_v1.urdf").read_text(encoding="utf-8"), encoding="utf-8")
    _git(repo, "add", ".")
    _git(repo, "commit", "-m", "initial")

    monkeypatch.chdir(repo)
    assert cli_runner.invoke(hook_app, ["head-diff", "arm.urdf"]).exit_code == 0

    # Modify arm cleanly -> delta mass > 0.4 kg violates .robotdiff.yml budget and exits 1.
    arm.write_text((FIXTURES / "arm_v2.urdf").read_text(encoding="utf-8"), encoding="utf-8")
    res_budget = cli_runner.invoke(hook_app, ["head-diff", "arm.urdf"])
    assert res_budget.exit_code == 1
    assert "policy_budget_exceeded" in res_budget.output
