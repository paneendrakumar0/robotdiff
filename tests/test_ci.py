"""Unit tests for the git-based CI diff runner and sticky PR comment bot."""

from __future__ import annotations

import json
import subprocess
import urllib.request
from pathlib import Path
from typing import Any

import pytest
import trimesh
from typer.testing import CliRunner

from robotdiff.ci import (
    COMMENT_MARKER,
    app,
    detect_changed_robot_files,
    post_or_update_pr_comment,
    run_ci,
)

FIXTURES = Path(__file__).parent / "fixtures"
runner = CliRunner()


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


_GITHUB_ENV_VARS = (
    "GITHUB_EVENT_PATH",
    "GITHUB_STEP_SUMMARY",
    "GITHUB_RUN_ID",
    "GITHUB_REPOSITORY",
    "GITHUB_SERVER_URL",
    "GITHUB_API_URL",
    "GITHUB_TOKEN",
)


@pytest.fixture(autouse=True)
def _isolate_github_env(monkeypatch: pytest.MonkeyPatch) -> None:
    """Clear outer GitHub Actions runner variables so CI unit tests stay isolated."""
    for name in _GITHUB_ENV_VARS:
        monkeypatch.delenv(name, raising=False)


def test_ci_detects_modified_added_deleted_mjcf_and_sibling_mesh(tmp_path: Path) -> None:
    repo = tmp_path / "repo"
    repo.mkdir()
    _init_git_repo(repo)

    (repo / "meshes").mkdir()
    trimesh.creation.box(extents=(0.1, 0.1, 0.1)).export(repo / "meshes" / "base.stl")
    (repo / "config").mkdir()
    plain_xml = repo / "config" / "plain.xml"
    plain_xml.write_text("<settings><foo>1</foo></settings>", encoding="utf-8")

    (repo / "arm.urdf").write_text(
        """<?xml version="1.0"?>
<robot name="mesh_arm">
  <link name="base_link">
    <inertial>
      <mass value="2.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
    <visual>
      <geometry><mesh filename="meshes/base.stl"/></geometry>
    </visual>
  </link>
</robot>
""",
        encoding="utf-8",
    )
    (repo / "old_arm.urdf").write_text((FIXTURES / "arm_v1.urdf").read_text(), encoding="utf-8")
    _git(repo, "add", ".")
    _git(repo, "commit", "-m", "Initial commit")
    base_sha = _git(repo, "rev-parse", "HEAD")

    # Modify arm.urdf, add an MJCF XML, modify a non-MJCF XML, add a new URDF, delete old_arm.urdf
    (repo / "arm.urdf").write_text(
        """<?xml version="1.0"?>
<robot name="mesh_arm">
  <link name="base_link">
    <inertial>
      <mass value="3.0"/>
      <inertia ixx="0.02" ixy="0" ixz="0" iyy="0.02" iyz="0" izz="0.02"/>
    </inertial>
    <visual>
      <geometry><mesh filename="meshes/base.stl"/></geometry>
    </visual>
  </link>
</robot>
""",
        encoding="utf-8",
    )
    plain_xml.write_text("<settings><foo>2</foo></settings>", encoding="utf-8")
    (repo / "mjcf_arm.xml").write_text((FIXTURES / "arm_v1.xml").read_text(), encoding="utf-8")
    (repo / "added_arm.urdf").write_text(
        """<?xml version="1.0"?>
<robot name="gripper">
  <link name="palm">
    <inertial>
      <mass value="0.8"/>
      <inertia ixx="0.002" ixy="0" ixz="0" iyy="0.002" iyz="0" izz="0.002"/>
    </inertial>
    <visual><geometry><box size="0.08 0.08 0.04"/></geometry></visual>
  </link>
</robot>
""",
        encoding="utf-8",
    )
    (repo / "old_arm.urdf").unlink()
    _git(repo, "add", "-A")
    _git(repo, "commit", "-m", "Update robot descriptions")
    head_sha = _git(repo, "rev-parse", "HEAD")

    changes = detect_changed_robot_files(base_sha, head_sha, cwd=repo)
    by_path = {c.display_path: c.status for c in changes}
    assert by_path == {
        "added_arm.urdf": "added",
        "arm.urdf": "modified",
        "mjcf_arm.xml": "added",
        "old_arm.urdf": "deleted",
    }
    assert "config/plain.xml" not in by_path

    # Filtered glob mode
    filtered = detect_changed_robot_files(base_sha, head_sha, cwd=repo, file_globs=["arm.urdf"])
    assert [c.display_path for c in filtered] == ["arm.urdf"]

    entries, comment_path, should_fail = run_ci(
        repo_root=repo,
        base_ref=base_sha,
        head_ref=head_sha,
        output_dir=Path(".robotdiff-out"),
        fail_on_regression=True,
    )
    assert should_fail is False
    assert len(entries) == 4
    arm_entry = next(e for e in entries if e.change.display_path == "arm.urdf")
    # Sibling meshes/base.stl was extracted cleanly -> no missing_mesh warning!
    assert not any(r.code == "missing_mesh" for r in arm_entry.report.regressions)
    assert arm_entry.png_path is not None and arm_entry.png_path.is_file()
    assert arm_entry.svg_path is not None and arm_entry.svg_path.is_file()

    comment_text = comment_path.read_text(encoding="utf-8")
    assert comment_text.startswith(COMMENT_MARKER)
    assert "`arm.urdf`" in comment_text
    assert "`added_arm.urdf`" in comment_text
    assert "`old_arm.urdf`" in comment_text
    assert "<details>" in comment_text

    # Also test git rename detection (mjcf_arm.xml -> moved_arm.xml)
    (repo / "moved_arm.xml").write_text(
        (repo / "mjcf_arm.xml").read_text(encoding="utf-8"), encoding="utf-8"
    )
    (repo / "mjcf_arm.xml").unlink()
    _git(repo, "add", "-A")
    _git(repo, "commit", "-m", "Rename MJCF")
    rename_sha = _git(repo, "rev-parse", "HEAD")
    renames = detect_changed_robot_files(head_sha, rename_sha, cwd=repo)
    assert [(r.display_path, r.status) for r in renames] == [
        ("mjcf_arm.xml -> moved_arm.xml", "renamed")
    ]


def test_ci_upload_images_to_orphan_branch(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    remote_bare = tmp_path / "remote.git"
    subprocess.run(["git", "init", "--bare", str(remote_bare)], check=True, capture_output=True)

    repo = tmp_path / "repo"
    repo.mkdir()
    _init_git_repo(repo)
    _git(repo, "remote", "add", "origin", str(remote_bare))

    (repo / "arm.urdf").write_text((FIXTURES / "arm_v1.urdf").read_text(), encoding="utf-8")
    _git(repo, "add", "arm.urdf")
    _git(repo, "commit", "-m", "v1")
    base_sha = _git(repo, "rev-parse", "HEAD")

    (repo / "arm.urdf").write_text((FIXTURES / "arm_v2.urdf").read_text(), encoding="utf-8")
    _git(repo, "add", "arm.urdf")
    _git(repo, "commit", "-m", "v2")
    head_sha = _git(repo, "rev-parse", "HEAD")

    monkeypatch.setenv("GITHUB_REPOSITORY", "paneendrakumar0/robotdiff")
    entries, comment_path, _ = run_ci(
        repo_root=repo,
        base_ref=base_sha,
        head_ref=head_sha,
        upload_images_branch="robotdiff-assets",
    )
    assert len(entries) == 1
    assert entries[0].image_url is not None
    assert "raw.githubusercontent.com/paneendrakumar0/robotdiff/robotdiff-assets" in (
        entries[0].image_url
    )
    assert f"![robotdiff 3D ghost diff]({entries[0].image_url})" in comment_path.read_text(
        encoding="utf-8"
    )

    # Confirm the orphan branch exists on remote without switching main
    assert _git(repo, "branch", "--show-current") == "main"
    remote_heads = _git(repo, "ls-remote", "--heads", "origin", "robotdiff-assets")
    assert "refs/heads/robotdiff-assets" in remote_heads


class _FakeHTTPResponse:
    def __init__(self, payload: Any) -> None:
        self._data = json.dumps(payload).encode("utf-8")

    def read(self) -> bytes:
        return self._data

    def __enter__(self) -> _FakeHTTPResponse:
        return self

    def __exit__(self, *args: object) -> None:
        return None


def test_sticky_pr_comment_creates_and_updates_without_duplicates(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    event_file = tmp_path / "event.json"
    event_file.write_text(json.dumps({"pull_request": {"number": 42}}), encoding="utf-8")
    monkeypatch.setenv("GITHUB_TOKEN", "test-token")
    monkeypatch.setenv("GITHUB_REPOSITORY", "paneendrakumar0/robotdiff")
    monkeypatch.setenv("GITHUB_EVENT_PATH", str(event_file))

    calls: list[tuple[str, str, dict[str, Any] | None]] = []

    def _mock_urlopen(req: urllib.request.Request, timeout: float = 30) -> _FakeHTTPResponse:
        method = req.get_method()
        payload = json.loads(req.data.decode("utf-8")) if req.data else None
        calls.append((method, req.full_url, payload))
        if method == "GET":
            return _FakeHTTPResponse(existing_comments)
        return _FakeHTTPResponse({"id": 777})

    monkeypatch.setattr(urllib.request, "urlopen", _mock_urlopen)

    # First run: no existing sticky comment -> POST
    existing_comments: list[dict[str, Any]] = [{"id": 10, "body": "unrelated comment"}]
    assert post_or_update_pr_comment(f"{COMMENT_MARKER}\nhello v1") is True
    assert [c[0] for c in calls] == ["GET", "POST"]
    assert calls[1][1].endswith("/repos/paneendrakumar0/robotdiff/issues/42/comments")

    # Second run: existing sticky comment id=999 -> PATCH instead of POST
    calls.clear()
    existing_comments = [
        {"id": 10, "body": "unrelated comment"},
        {"id": 999, "body": f"{COMMENT_MARKER}\nold body"},
    ]
    assert post_or_update_pr_comment(f"{COMMENT_MARKER}\nhello v2") is True
    assert [c[0] for c in calls] == ["GET", "PATCH"]
    assert calls[1][1].endswith("/repos/paneendrakumar0/robotdiff/issues/comments/999")
    assert calls[1][2] == {"body": f"{COMMENT_MARKER}\nhello v2"}


def test_ci_cli_fail_on_regression_exits_1(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    repo = tmp_path / "repo"
    repo.mkdir()
    _init_git_repo(repo)

    (repo / "arm.urdf").write_text((FIXTURES / "arm_v1.urdf").read_text(), encoding="utf-8")
    _git(repo, "add", "arm.urdf")
    _git(repo, "commit", "-m", "v1")
    base_sha = _git(repo, "rev-parse", "HEAD")

    (repo / "arm.urdf").write_text(
        (FIXTURES / "arm_v2_bad_inertia.urdf").read_text(), encoding="utf-8"
    )
    _git(repo, "add", "arm.urdf")
    _git(repo, "commit", "-m", "bad inertia")
    head_sha = _git(repo, "rev-parse", "HEAD")

    monkeypatch.chdir(repo)
    res = runner.invoke(
        app,
        [
            "--base-ref",
            base_sha,
            "--head-ref",
            head_sha,
            "--fail-on-regression",
        ],
    )
    assert res.exit_code == 1
    assert (repo / ".robotdiff-out" / "pr_comment.md").is_file()
