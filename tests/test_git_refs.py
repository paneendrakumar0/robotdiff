"""Unit tests for git rev-spec (`ref:path`) resolution and CLI integration."""

from __future__ import annotations

import json
import os
import subprocess
from contextlib import ExitStack
from pathlib import Path

import pytest
import trimesh
from typer.testing import CliRunner

from robotdiff.cli import app
from robotdiff.exceptions import RobotDiffError
from robotdiff.git_refs import is_windows_drive_path, resolve_robot_input

runner = CliRunner()


def _git(repo: Path, *args: str) -> str:
    env = os.environ.copy()
    env.setdefault("GIT_AUTHOR_NAME", "Test User")
    env.setdefault("GIT_AUTHOR_EMAIL", "test@example.com")
    env.setdefault("GIT_COMMITTER_NAME", "Test User")
    env.setdefault("GIT_COMMITTER_EMAIL", "test@example.com")
    proc = subprocess.run(
        ["git", *args],
        cwd=str(repo),
        env=env,
        capture_output=True,
        text=True,
        check=True,
    )
    return proc.stdout.strip()


def _init_repo_with_arm(tmp_path: Path) -> Path:
    repo = tmp_path / "repo"
    (repo / "robots" / "meshes").mkdir(parents=True)
    _git(repo, "init", "-b", "main")
    _git(repo, "config", "user.name", "Test User")
    _git(repo, "config", "user.email", "test@example.com")

    mesh_v1 = trimesh.creation.box(extents=(0.2, 0.05, 0.05))
    mesh_v1.export(repo / "robots" / "meshes" / "forearm.stl")

    inertial = '<inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/>'
    urdf_template = f"""<robot name="git_arm">
  <link name="base">
    <inertial><mass value="2.0"/>{inertial}</inertial>
    <visual><geometry><box size="0.1 0.1 0.1"/></geometry></visual>
  </link>
  <link name="forearm">
    <inertial><mass value="{{mass}}"/>{inertial}</inertial>
    <visual>
      <origin xyz="0.1 0 0"/>
      <geometry><mesh filename="meshes/forearm.stl"/></geometry>
    </visual>
  </link>
  <joint name="j1" type="revolute">
    <parent link="base"/><child link="forearm"/>
    <origin xyz="0 0 0.1"/><axis xyz="0 1 0"/>
    <limit lower="-1.5" upper="1.5" effort="50" velocity="2"/>
  </joint>
</robot>
"""
    (repo / "robots" / "arm.urdf").write_text(urdf_template.format(mass="1.0"), encoding="utf-8")
    _git(repo, "add", ".")
    _git(repo, "commit", "-m", "Initial robot v1")

    # v2 on main: heavier mass + larger sibling mesh
    mesh_v2 = trimesh.creation.box(extents=(0.4, 0.05, 0.05))
    mesh_v2.export(repo / "robots" / "meshes" / "forearm.stl")
    (repo / "robots" / "arm.urdf").write_text(urdf_template.format(mass="2.5"), encoding="utf-8")
    _git(repo, "add", ".")
    _git(repo, "commit", "-m", "Heavy forearm v2")

    return repo


def test_head_tilde_vs_working_tree_and_branch_vs_branch(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    repo = _init_repo_with_arm(tmp_path)

    # Create feature branch with yet another mass + modified working tree
    _git(repo, "checkout", "-b", "feature")
    p = repo / "robots" / "arm.urdf"
    txt_v3 = p.read_text(encoding="utf-8").replace('value="2.5"', 'value="4.0"')
    p.write_text(txt_v3, encoding="utf-8")
    _git(repo, "add", "robots/arm.urdf")
    _git(repo, "commit", "-m", "Feature payload v3")

    # Local uncommitted edit on feature
    txt_wt = p.read_text(encoding="utf-8").replace('value="4.0"', 'value="5.5"')
    p.write_text(txt_wt, encoding="utf-8")

    monkeypatch.chdir(repo)

    # HEAD~1:robots/arm.urdf (2.5 kg) vs working tree robots/arm.urdf (5.5 kg)
    res_head = runner.invoke(
        app,
        ["HEAD~1:robots/arm.urdf", "robots/arm.urdf", "--format", "json"],
    )
    assert res_head.exit_code == 0
    payload_head = json.loads(res_head.stdout)
    assert payload_head["summary"]["mass_old_kg"] == pytest.approx(4.5)
    assert payload_head["summary"]["mass_new_kg"] == pytest.approx(7.5)
    assert payload_head["summary"]["mass_delta_kg"] == pytest.approx(3.0)

    # Ensure sibling mesh at HEAD~2 (0.2m box) vs main (0.4m box) produces accurate reach delta
    res_branches = runner.invoke(
        app,
        ["main~1:robots/arm.urdf", "feature:robots/arm.urdf", "--format", "json"],
    )
    assert res_branches.exit_code == 0
    payload_br = json.loads(res_branches.stdout)
    assert payload_br["summary"]["reach_delta_mm"] > 50.0
    assert not any(w["code"] == "missing_mesh" for w in payload_br["warnings"]["old"])


def test_windows_drive_and_file_url_not_misread_as_git_ref(tmp_path: Path) -> None:
    assert is_windows_drive_path(r"C:\robots\arm.urdf")
    assert is_windows_drive_path("D:/robots/arm.urdf")
    assert not is_windows_drive_path("main:robots/arm.urdf")

    repo = _init_repo_with_arm(tmp_path)

    with ExitStack() as stack:
        win_resolved, _ = resolve_robot_input(r"C:\robots\arm.urdf", cwd=repo, stack=stack)
        assert "C:" in str(win_resolved)

        local_arm = repo / "robots" / "arm.urdf"
        file_uri = local_arm.as_uri()
        uri_resolved, _ = resolve_robot_input(file_uri, cwd=repo, stack=stack)
        assert uri_resolved.resolve() == local_arm.resolve()

        missing_uri = (tmp_path / "missing.urdf").as_uri()
        miss_resolved, _ = resolve_robot_input(missing_uri, cwd=repo, stack=stack)
        assert not miss_resolved.exists()

        with pytest.raises(RobotDiffError, match="not found in git ref"):
            resolve_robot_input("main:robots/does_not_exist.urdf", cwd=repo, stack=stack)

        with pytest.raises(RobotDiffError, match="could not be resolved"):
            resolve_robot_input("no_such_branch:robots/arm.urdf", cwd=repo, stack=stack)
