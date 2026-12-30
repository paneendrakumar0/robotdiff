"""Unit tests for the headless 3D ghost-diff PNG and SVG renderer."""

from __future__ import annotations

from pathlib import Path
from xml.etree import ElementTree

import numpy as np
import trimesh
from PIL import Image
from typer.testing import CliRunner

from robotdiff.cli import app
from robotdiff.models import (
    Geometry,
    GeometryKind,
    Joint,
    JointType,
    Link,
    RobotModel,
    SourceFormat,
)
from robotdiff.parsers import load_robot
from robotdiff.renderer import render_ghost_diff

FIXTURES = Path(__file__).parent / "fixtures"
runner = CliRunner()


def test_render_png_dimensions_and_non_blank_content(tmp_path: Path) -> None:
    v1 = load_robot(FIXTURES / "arm_v1.urdf")
    v2 = load_robot(FIXTURES / "arm_v2.urdf")

    out_png = tmp_path / "ghost_diff.png"
    result = render_ghost_diff(v1, v2, out_png)
    assert result == out_png
    assert out_png.is_file()

    with Image.open(out_png) as img:
        assert img.size == (1600, 900)
        arr = np.asarray(img.convert("RGB"))

    assert float(arr.std()) > 10.0
    # Verify crimson-dominant and emerald-dominant pixels exist in rendered scene
    crimson_mask = (arr[:, :, 0] > 180) & (arr[:, :, 1] < 130) & (arr[:, :, 2] < 130)
    emerald_mask = (arr[:, :, 1] > 140) & (arr[:, :, 0] < 130)
    assert int(crimson_mask.sum()) > 50
    assert int(emerald_mask.sum()) > 50


def test_render_svg_output_is_valid_xml(tmp_path: Path) -> None:
    v1 = load_robot(FIXTURES / "arm_v1.urdf")
    v2 = load_robot(FIXTURES / "arm_v2.urdf")

    out_svg = tmp_path / "ghost_diff.svg"
    render_ghost_diff(v1, v2, out_svg, fmt="svg")
    assert out_svg.is_file()

    raw = out_svg.read_text(encoding="utf-8")
    root = ElementTree.fromstring(raw)
    assert root.tag.endswith("svg")
    assert "robotdiff" in raw
    assert ("<path" in raw) or ("<polygon" in raw)


def test_render_primitives_mesh_and_missing_mesh_fallback(tmp_path: Path) -> None:
    mesh_file = tmp_path / "wedge.stl"
    trimesh.creation.icosphere(subdivisions=1, radius=0.06).export(mesh_file)

    old_model = RobotModel(
        name="prim_old",
        source_format=SourceFormat.URDF,
        root_link="base",
        links={
            "base": Link(
                name="base",
                mass=1.0,
                visuals=[Geometry(kind=GeometryKind.BOX, size=(0.2, 0.2, 0.1))],
            ),
            "tip": Link(
                name="tip",
                mass=0.5,
                visuals=[
                    Geometry(kind=GeometryKind.SPHERE, radius=0.05),
                    Geometry(
                        kind=GeometryKind.CAPSULE,
                        radius=0.03,
                        length=0.12,
                        origin_xyz=np.array([0.1, 0.0, 0.0]),
                    ),
                ],
            ),
        },
        joints={
            "j1": Joint(
                name="j1",
                joint_type=JointType.REVOLUTE,
                parent="base",
                child="tip",
                origin_xyz=np.array([0.0, 0.0, 0.1]),
            )
        },
    )

    new_model = RobotModel(
        name="prim_new",
        source_format=SourceFormat.URDF,
        root_link="base",
        links={
            "base": old_model.links["base"],
            "tip": Link(
                name="tip",
                mass=0.8,
                visuals=[
                    Geometry(
                        kind=GeometryKind.MESH,
                        mesh_path=str(mesh_file),
                        mesh_exists=True,
                    ),
                    Geometry(
                        kind=GeometryKind.MESH,
                        mesh_path="missing.stl",
                        mesh_exists=False,
                        origin_xyz=np.array([0.2, 0.0, 0.0]),
                    ),
                ],
            ),
        },
        joints=old_model.joints,
    )

    png_path = tmp_path / "primitives_and_meshes.png"
    render_ghost_diff(old_model, new_model, png_path)
    with Image.open(png_path) as img:
        assert img.size == (1600, 900)
        assert float(np.asarray(img).std()) > 5.0


def test_render_identical_models_zero_shift(tmp_path: Path) -> None:
    v1 = load_robot(FIXTURES / "arm_v1.urdf")
    out_png = tmp_path / "same.png"
    render_ghost_diff(v1, v1, out_png)
    with Image.open(out_png) as img:
        assert img.size == (1600, 900)


def test_cli_render_and_render_svg_flags(tmp_path: Path) -> None:
    png_out = tmp_path / "cli_diff.png"
    svg_out = tmp_path / "cli_diff.svg"
    res = runner.invoke(
        app,
        [
            str(FIXTURES / "arm_v1.urdf"),
            str(FIXTURES / "arm_v2.urdf"),
            "--render",
            str(png_out),
            "--render-svg",
            str(svg_out),
        ],
    )
    assert res.exit_code == 0
    assert png_out.is_file()
    assert svg_out.is_file()
    with Image.open(png_out) as img:
        assert img.size == (1600, 900)


def test_render_quad_view_and_cli_views_flag(tmp_path: Path) -> None:
    quad_png = tmp_path / "quad_diff.png"
    res = runner.invoke(
        app,
        [
            str(FIXTURES / "arm_v1.urdf"),
            str(FIXTURES / "arm_v2.urdf"),
            "--views",
            "quad",
            "--render",
            str(quad_png),
        ],
    )
    assert res.exit_code == 0
    assert quad_png.is_file()
    with Image.open(quad_png) as img:
        assert img.size == (1800, 1100)
        arr = np.asarray(img.convert("RGB"))
    assert float(arr.std()) > 10.0


def test_render_html_viewer_and_cli_flag(tmp_path: Path) -> None:
    import json
    import re

    html_out = tmp_path / "viewer.html"
    res = runner.invoke(
        app,
        [
            str(FIXTURES / "arm_v1.urdf"),
            str(FIXTURES / "arm_v2.urdf"),
            "--render-html",
            str(html_out),
        ],
    )
    assert res.exit_code == 0
    assert html_out.is_file()
    content = html_out.read_text(encoding="utf-8")
    assert "robotdiff-data" in content
    assert "OrbitControls" in content
    assert 'id="chk-old"' in content
    assert 'id="btn-collision"' in content
    assert 'id="joint-sliders"' in content
    assert 'id="btn-reset-pose"' in content
    assert 'id="btn-animate-sweep"' in content
    assert 'id="ee-hud-readout"' in content
    assert '"link2"' in content
    assert '"link3"' in content

    match = re.search(r'<script id="robotdiff-data"[^>]*>(.*?)</script>', content, re.S)
    assert match is not None
    payload = json.loads(match.group(1))
    ktree = payload["kinematic_tree"]
    assert ktree["old"]["root_link"] == "base_link"
    assert ktree["new"]["ee_link"] == "link3"
    slider_names = [s["name"] for s in ktree["slider_joints"]]
    assert slider_names == ["shoulder_joint", "elbow_joint", "wrist_joint"]
    link3_visual = next(
        m
        for m in payload["meshes"]
        if m["link"] == "link3" and m["role"] == "new" and m["geom_mode"] == "visual"
    )
    # Link-local vertices center near link3 origin rather than world offset (z > 0.9m).
    max_z = max(link3_visual["pos"][2::3])
    assert max_z < 0.25


def test_render_html_diff_falls_back_on_missing_optional_codec(
    tmp_path: Path, monkeypatch
) -> None:
    """Optional mesh codecs (e.g. pycollada for .dae) fall back to marker boxes in HTML."""
    import robotdiff.html_renderer as html_mod
    from robotdiff.exceptions import ParseError

    dae_mesh = tmp_path / "arm.dae"
    dae_mesh.write_text("<COLLADA/>", encoding="utf-8")

    model = RobotModel(
        name="dae_bot",
        source_format=SourceFormat.URDF,
        root_link="base",
        links={
            "base": Link(
                name="base",
                mass=1.0,
                visuals=[
                    Geometry(
                        kind=GeometryKind.MESH,
                        mesh_path=str(dae_mesh),
                        mesh_exists=True,
                    )
                ],
            )
        },
        joints={},
    )

    def _raise_missing_codec(_geom: Geometry) -> None:
        raise ImportError("missing `pip install pycollada`")

    monkeypatch.setattr(html_mod, "geometry_to_trimesh", _raise_missing_codec)
    out_html = tmp_path / "fallback.html"
    html_mod.render_html_diff(model, model, out_html)
    assert out_html.is_file()
    assert "dae_bot" in out_html.read_text(encoding="utf-8")

    def _raise_security_parse_error(_geom: Geometry) -> None:
        raise ParseError("Mesh exceeds limit")

    monkeypatch.setattr(html_mod, "geometry_to_trimesh", _raise_security_parse_error)
    try:
        html_mod.render_html_diff(model, model, tmp_path / "blocked.html")
        raise AssertionError("Expected ParseError to propagate")
    except ParseError:
        pass
