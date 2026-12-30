"""Security, resource-limit, and GitHub Action fork-safety regression tests."""

from __future__ import annotations

import contextlib
import io
import json
import os
import struct
import subprocess
import urllib.error
import urllib.request
from pathlib import Path

import pytest
import trimesh
import yaml

from robotdiff.ci import run_ci
from robotdiff.exceptions import ParseError, RobotDiffError, XacroExpansionError
from robotdiff.git_refs import materialize_snapshot
from robotdiff.mcp_server import handle_jsonrpc_message, serve
from robotdiff.models import Geometry, GeometryKind, Link, RobotModel, SourceFormat
from robotdiff.parsers._xml_utils import load_bounded_mesh, parse_xml_bytes, resolve_mesh_path
from robotdiff.parsers.loader import load_robot
from robotdiff.parsers.usd_parser import parse_usd_string
from robotdiff.renderer import render_ghost_diff

ROOT = Path(__file__).resolve().parent.parent
FIXTURES = Path(__file__).resolve().parent / "fixtures"


def _git(repo: Path, *args: str) -> str:
    proc = subprocess.run(
        ["git", *args],
        cwd=str(repo),
        capture_output=True,
        text=True,
        check=True,
    )
    return proc.stdout.strip()


def _init_git(repo: Path) -> None:
    _git(repo, "init", "-b", "main")
    _git(repo, "config", "user.name", "Test Bot")
    _git(repo, "config", "user.email", "test@example.com")


def test_workflows_declare_least_privilege_and_avoid_pull_request_target() -> None:
    ci_wf = yaml.safe_load((ROOT / ".github/workflows/ci.yml").read_text(encoding="utf-8"))
    rel_wf = yaml.safe_load((ROOT / ".github/workflows/release.yml").read_text(encoding="utf-8"))

    for wf in (ci_wf, rel_wf):
        on_section = wf.get("on") or wf.get(True)
        assert "pull_request_target" not in on_section

    assert ci_wf.get("permissions") == {"contents": "read"}
    assert rel_wf["jobs"]["verify-dist"].get("permissions") == {"contents": "read"}


def test_ci_fork_pr_skips_writes_disables_xacro_cli_and_writes_sarif(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    repo = tmp_path / "fork_repo"
    repo.mkdir()
    _init_git(repo)

    (repo / "bot.urdf.xacro").write_text(
        """<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="bot">
  <xacro:property name="m" value="2.0"/>
  <link name="base_link">
    <inertial>
      <mass value="${m}"/>
      <inertia ixx="0.02" ixy="0" ixz="0" iyy="0.02" iyz="0" izz="0.02"/>
    </inertial>
  </link>
</robot>
""",
        encoding="utf-8",
    )
    _git(repo, "add", ".")
    _git(repo, "commit", "-m", "base")
    base_sha = _git(repo, "rev-parse", "HEAD")

    (repo / "bot.urdf.xacro").write_text(
        """<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="bot">
  <xacro:property name="m" value="-1.0"/>
  <link name="base_link">
    <inertial>
      <mass value="${m}"/>
      <inertia ixx="0.02" ixy="0" ixz="0" iyy="0.02" iyz="0" izz="0.02"/>
    </inertial>
  </link>
</robot>
""",
        encoding="utf-8",
    )
    _git(repo, "add", ".")
    _git(repo, "commit", "-m", "fork pr regression")
    head_sha = _git(repo, "rev-parse", "HEAD")

    event_file = tmp_path / "fork_event.json"
    event_file.write_text(
        json.dumps(
            {
                "pull_request": {
                    "number": 99,
                    "head": {"repo": {"fork": True, "full_name": "external/robotdiff"}},
                    "base": {"repo": {"fork": False, "full_name": "paneendrakumar0/robotdiff"}},
                }
            }
        ),
        encoding="utf-8",
    )
    monkeypatch.setenv("GITHUB_EVENT_PATH", str(event_file))
    monkeypatch.setenv("GITHUB_TOKEN", "readonly-fork-token")
    monkeypatch.setenv("GITHUB_REPOSITORY", "paneendrakumar0/robotdiff")

    from robotdiff.parsers import xacro_parser

    def _forbid_xacro_which(name: str) -> str | None:
        raise AssertionError("xacro CLI must not be invoked on untrusted fork PRs")

    monkeypatch.setattr(xacro_parser.shutil, "which", _forbid_xacro_which)

    def _forbidden_urlopen(req: urllib.request.Request, timeout: float = 30) -> object:
        if req.get_method() in ("POST", "PATCH"):
            raise urllib.error.HTTPError(
                req.full_url, 403, "Resource not accessible by integration", {}, None
            )
        raise urllib.error.HTTPError(req.full_url, 403, "Forbidden", {}, None)

    monkeypatch.setattr(urllib.request, "urlopen", _forbidden_urlopen)

    sarif_rel = Path("robotdiff-out/report.sarif")
    entries, comment_path, should_fail = run_ci(
        repo_root=repo,
        base_ref=base_sha,
        head_ref=head_sha,
        output_dir=Path("robotdiff-out"),
        fail_on_regression=True,
        comment_on_pr=True,
        upload_images_branch="robotdiff-assets",
        sarif_output=sarif_rel,
    )
    assert len(entries) == 1
    assert should_fail is True
    assert (repo / sarif_rel).is_file()
    sarif = json.loads((repo / sarif_rel).read_text(encoding="utf-8"))
    assert sarif["runs"][0]["results"]
    comment_md = comment_path.read_text(encoding="utf-8")
    assert "raw.githubusercontent.com" not in comment_md
    assert "workflow artifact `robotdiff-report`" in comment_md


def test_ci_rejects_insecure_api_url_and_snapshot_traversal(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    repo = tmp_path / "repo"
    repo.mkdir()
    _init_git(repo)
    (repo / "a.urdf").write_text((FIXTURES / "arm_v1.urdf").read_text(), encoding="utf-8")
    _git(repo, "add", "a.urdf")
    _git(repo, "commit", "-m", "init")
    sha = _git(repo, "rev-parse", "HEAD")

    with pytest.raises(RobotDiffError, match="Unsafe repository path"):
        materialize_snapshot(sha, "../escape.urdf", tmp_path / "dest", repo_root=repo)

    from robotdiff.ci import post_or_update_pr_comment

    event_file = tmp_path / "ev.json"
    event_file.write_text(json.dumps({"pull_request": {"number": 5}}), encoding="utf-8")
    monkeypatch.setenv("GITHUB_EVENT_PATH", str(event_file))
    monkeypatch.setenv("GITHUB_TOKEN", "tok")
    monkeypatch.setenv("GITHUB_REPOSITORY", "owner/repo")
    monkeypatch.setenv("GITHUB_API_URL", "http://attacker.example/api")
    with pytest.raises(RobotDiffError, match="expected https://"):
        post_or_update_pr_comment("test")


def test_bounded_mesh_loader_and_render_face_budget(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    fake_stl = tmp_path / "bomb.stl"
    header = b"binary stl header".ljust(80, b"\x00") + struct.pack("<I", 50_000_000)
    fake_stl.write_bytes(header + b"\x00" * 50)
    with pytest.raises(ParseError, match="declares 50000000 faces"):
        load_bounded_mesh(fake_stl)

    real_stl = tmp_path / "dense.stl"
    sphere = trimesh.creation.icosphere(subdivisions=5, radius=0.1)
    assert len(sphere.faces) > 10_000
    sphere.export(real_stl)

    monkeypatch.setenv("ROBOTDIFF_MAX_MESH_BYTES", "1024")
    with pytest.raises(ParseError, match="exceeds limit 1024"):
        load_bounded_mesh(real_stl)
    monkeypatch.delenv("ROBOTDIFF_MAX_MESH_BYTES")

    model = RobotModel(
        name="dense_bot",
        source_format=SourceFormat.URDF,
        links={
            "base": Link(
                name="base",
                mass=1.0,
                visuals=[
                    Geometry(
                        kind=GeometryKind.MESH,
                        mesh_path=str(real_stl),
                        mesh_exists=True,
                    )
                ],
            )
        },
        root_link="base",
    )
    monkeypatch.setenv("ROBOTDIFF_MAX_RENDER_TRIANGLES_PER_MESH", "600")
    monkeypatch.setenv("ROBOTDIFF_MAX_RENDER_SCENE_TRIANGLES", "1000")
    out_png = tmp_path / "out.png"
    out_svg = tmp_path / "out.svg"
    render_ghost_diff(model, model, out_png, fmt="png")
    render_ghost_diff(model, model, out_svg, fmt="svg")
    assert out_png.stat().st_size > 1000
    assert out_svg.stat().st_size > 1000


def test_xml_depth_and_path_traversal_guards(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    deep_xml = "<a>" * 300 + "ok" + "</a>" * 300
    with pytest.raises(ParseError, match=r"Excessive depth|XML nesting depth exceeds"):
        parse_xml_bytes(deep_xml)

    monkeypatch.setenv("ROBOTDIFF_MAX_XML_DEPTH", "16")
    with pytest.raises(ParseError, match="XML nesting depth exceeds 16"):
        parse_xml_bytes("<a>" * 24 + "ok" + "</a>" * 24)
    monkeypatch.delenv("ROBOTDIFF_MAX_XML_DEPTH")

    pkg_dir = tmp_path / "ws" / "my_pkg"
    (pkg_dir / "urdf").mkdir(parents=True)
    (pkg_dir / "meshes").mkdir(parents=True)
    (pkg_dir / "package.xml").write_text("<package><name>my_pkg</name></package>")
    outside = tmp_path / "secret.stl"
    outside.write_text("solid s\nendsolid s\n")

    sym = pkg_dir / "meshes" / "escape.stl"
    with contextlib.suppress(OSError, NotImplementedError):
        os.symlink(outside, sym)

    monkeypatch.setenv("ROS_PACKAGE_PATH", str(pkg_dir.parent))
    urdf_dir = pkg_dir / "urdf"
    assert resolve_mesh_path("https://evil.example/a.stl", base_dir=urdf_dir)[1] is False
    assert resolve_mesh_path("file://evil.example/share/a.stl", base_dir=urdf_dir)[1] is False
    assert resolve_mesh_path("package://my_pkg/../../secret.stl", base_dir=urdf_dir)[1] is False
    assert resolve_mesh_path("../../secret.stl", base_dir=urdf_dir)[1] is False
    if sym.is_symlink():
        assert (
            resolve_mesh_path("package://my_pkg/meshes/escape.stl", base_dir=urdf_dir)[1] is False
        )


def test_xacro_expression_recursion_and_yaml_traversal_guards(tmp_path: Path) -> None:
    secret_yaml = tmp_path / "outside.yaml"
    secret_yaml.write_text("mass: 99\n", encoding="utf-8")
    bot_dir = tmp_path / "ws" / "bot"
    bot_dir.mkdir(parents=True)
    (bot_dir / "package.xml").write_text("<package><name>bot</name></package>")

    ns = "xmlns:xacro='http://www.ros.org/wiki/xacro'"
    cases = [
        (
            "pow_dos",
            "<robot name='r'><link name='b'>"
            "<inertial><mass value='${2**(10**7)}'/></inertial></link></robot>",
        ),
        (
            "repeat_dos",
            "<robot name='r'><property name='x' value='${\"a\" * 200000}'/>"
            "<link name='b'/></robot>",
        ),
        (
            "macro_loop",
            f"<robot {ns} name='r'>"
            "<xacro:macro name='loop'><xacro:loop/></xacro:macro><xacro:loop/></robot>",
        ),
        (
            "yaml_escape",
            f"<robot {ns} name='r'>"
            "<xacro:property name='y' value=\"${xacro.load_yaml('../../outside.yaml')}\"/>"
            "<link name='b'/></robot>",
        ),
        (
            "include_escape",
            f"<robot {ns} name='r'><xacro:include filename='../../outside.yaml'/>"
            "<link name='b'/></robot>",
        ),
    ]
    for name, body in cases:
        p = bot_dir / f"{name}.urdf.xacro"
        p.write_text(body, encoding="utf-8")
        with pytest.raises(XacroExpansionError):
            load_robot(p, use_xacro_cli=False)


def test_usd_depth_size_and_nonfinite_guards() -> None:
    nested = "".join(f'def Xform "x{i}" {{\n' for i in range(150)) + "}\n" * 150
    with pytest.raises(ParseError, match="OpenUSD nesting depth exceeds"):
        parse_usd_string(f"#usda 1.0\n{nested}")

    bad_mass = """#usda 1.0
def Xform "bot" (
    apiSchemas = ["PhysicsArticulationRootAPI"]
)
{
    def Xform "base" (
        apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]
    )
    {
        float physics:mass = nan
    }
}
"""
    with pytest.raises(ParseError, match="Expected finite float for 'physics:mass'"):
        parse_usd_string(bad_mass)

    bad_mat = """#usda 1.0
def Xform "bot" (
    apiSchemas = ["PhysicsArticulationRootAPI"]
)
{
    def Xform "base" (
        apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]
    )
    {
        float physics:mass = 1.0
        matrix4d xformOp:transform = ( (1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0), (nan, 0, 0, 1) )
    }
}
"""
    with pytest.raises(ParseError, match="Expected finite float for 'xformOp:transform'"):
        parse_usd_string(bad_mat)


def test_mcp_malformed_framing_batches_and_bool_sweep() -> None:
    in_buf = io.BytesIO(
        b"Content-Length: 10\r\nContent-Length: 20\r\n\r\n{}"
        b'Content-Length: 50\r\n\r\n{"jsonrpc":"2.0"}'
    )
    out_buf = io.BytesIO()
    serve(stdin=in_buf, stdout=out_buf)
    raw = out_buf.getvalue().decode("utf-8")
    assert '"code":-32700' in raw

    bad_id = handle_jsonrpc_message({"jsonrpc": "2.0", "id": True, "method": "ping"})
    assert bad_id is not None and bad_id["error"]["code"] == -32600
    bad_params = handle_jsonrpc_message(
        {"jsonrpc": "2.0", "id": 1, "method": "ping", "params": []}
    )
    assert bad_params is not None and bad_params["error"]["code"] == -32602

    bool_sweep = handle_jsonrpc_message(
        {
            "jsonrpc": "2.0",
            "id": 2,
            "method": "tools/call",
            "params": {
                "name": "audit_robot",
                "arguments": {"path": str(FIXTURES / "arm_v1.urdf"), "sweep_samples": True},
            },
        }
    )
    assert bool_sweep is not None and bool_sweep["result"]["isError"] is True

    trav = handle_jsonrpc_message(
        {
            "jsonrpc": "2.0",
            "id": 3,
            "method": "tools/call",
            "params": {
                "name": "render_robot_diff",
                "arguments": {
                    "old_path": str(FIXTURES / "arm_v1.urdf"),
                    "new_path": str(FIXTURES / "arm_v2.urdf"),
                    "output_path": "../../escape.png",
                },
            },
        }
    )
    assert trav is not None and trav["result"]["isError"] is True

    empty_batch_out = io.BytesIO()
    serve(stdin=io.BytesIO(b"[]\n"), stdout=empty_batch_out)
    assert json.loads(empty_batch_out.getvalue().decode("utf-8"))["error"]["code"] == -32600
