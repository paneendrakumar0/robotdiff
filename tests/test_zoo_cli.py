"""CLI integration tests for `robotdiff models ...`, `benchmark`, and `zoo:<id>`."""

from __future__ import annotations

import json
import shutil
from pathlib import Path

from typer.testing import CliRunner

from robotdiff.cli import app
from robotdiff.zoo.cache import sha256_file
from robotdiff.zoo.schema import (
    DependencySpec,
    IntegrityInfo,
    ModelRegistry,
    ModelRepresentation,
    ZooModelEntry,
)


def _build_offline_cli_fixture(tmp_path: Path) -> tuple[Path, Path]:
    cache_dir = tmp_path / "zoo_cache"
    rev = "a" * 40
    slot = cache_dir / "sources" / f"example_demo_arm-{rev[:12]}"
    (slot / "urdf").mkdir(parents=True, exist_ok=True)
    (slot / "mjcf").mkdir(parents=True, exist_ok=True)

    urdf_src = Path("examples/six_dof_arm/v1.urdf").read_text(encoding="utf-8")
    urdf_v2 = Path("examples/six_dof_arm/v2.urdf").read_text(encoding="utf-8")
    mjcf_src = Path("examples/six_dof_arm/v1.xml").read_text(encoding="utf-8")

    (slot / "urdf/v1.urdf").write_text(urdf_src, encoding="utf-8")
    (slot / "urdf/v2.urdf").write_text(urdf_v2, encoding="utf-8")
    (slot / "mjcf/v1.xml").write_text(mjcf_src, encoding="utf-8")

    urdf_sha, urdf_bytes = sha256_file(slot / "urdf/v1.urdf")
    mjcf_sha, mjcf_bytes = sha256_file(slot / "mjcf/v1.xml")
    v2_sha, v2_bytes = sha256_file(slot / "urdf/v2.urdf")

    index_payload = {
        f"git:example_demo_arm:{rev}": {
            "repository": "https://github.com/example/demo_arm",
            "revision": rev,
            "path": str(slot),
            "model_ids": ["demo_arm", "demo_arm_v2"],
            "size_bytes": urdf_bytes + mjcf_bytes + v2_bytes,
            "last_accessed": 1000.0,
        }
    }
    (cache_dir / "index.json").write_text(json.dumps(index_payload), encoding="utf-8")

    rep_urdf = ModelRepresentation(
        id="demo_arm__urdf",
        format="urdf",
        source_ecosystem="manufacturer_repo",
        source_type="git",
        repository="https://github.com/example/demo_arm",
        revision=rev,
        entry_point="urdf/v1.urdf",
        asset_dirs=["urdf"],
        dependencies=DependencySpec(),
        license="MIT",
        asset_license="MIT",
        redistribution_allowed=True,
        integrity=IntegrityInfo(revision=rev, entry_sha256=urdf_sha, verified_bytes=urdf_bytes),
    )
    rep_mjcf = ModelRepresentation(
        id="demo_arm__mjcf",
        format="mjcf",
        source_ecosystem="mujoco_menagerie",
        source_type="git",
        repository="https://github.com/example/demo_arm",
        revision=rev,
        entry_point="mjcf/v1.xml",
        asset_dirs=["mjcf"],
        dependencies=DependencySpec(),
        license="MIT",
        asset_license="MIT",
        redistribution_allowed=True,
        integrity=IntegrityInfo(revision=rev, entry_sha256=mjcf_sha, verified_bytes=mjcf_bytes),
    )
    rep_v2 = ModelRepresentation(
        id="demo_arm_v2__urdf",
        format="urdf",
        source_ecosystem="manufacturer_repo",
        source_type="git",
        repository="https://github.com/example/demo_arm",
        revision=rev,
        entry_point="urdf/v2.urdf",
        asset_dirs=["urdf"],
        dependencies=DependencySpec(),
        license="MIT",
        asset_license="MIT",
        redistribution_allowed=True,
        integrity=IntegrityInfo(revision=rev, entry_sha256=v2_sha, verified_bytes=v2_bytes),
    )
    reg = ModelRegistry(
        schema_version="1.0",
        registry_version="1.0",
        generated_at="2026-12-27T00:00:00Z",
        models=[
            ZooModelEntry(
                id="demo_arm",
                name="Demo Six-DOF Arm",
                manufacturer="DemoCorp",
                category="manipulator",
                dof=6,
                variants=[],
                primary_format="urdf",
                representations=[rep_urdf, rep_mjcf],
            ),
            ZooModelEntry(
                id="demo_arm_v2",
                name="Demo Six-DOF Arm V2",
                manufacturer="DemoCorp",
                category="manipulator",
                dof=6,
                variants=[],
                primary_format="urdf",
                representations=[rep_v2],
            ),
        ],
    )
    reg_path = tmp_path / "registry.json"
    reg_path.write_text(json.dumps(reg.to_dict(), indent=2), encoding="utf-8")
    return reg_path, cache_dir


def test_models_list_search_and_info() -> None:
    runner = CliRunner()

    res_list = runner.invoke(app, ["models", "list", "--format", "json", "--limit", "5"])
    assert res_list.exit_code == 0, res_list.output
    data = json.loads(res_list.stdout)
    assert data["summary"]["unique_physical_robots"] == 500
    assert data["count"] == 5

    res_search = runner.invoke(app, ["models", "search", "panda", "--json"])
    assert res_search.exit_code == 0, res_search.output
    s_data = json.loads(res_search.stdout)
    assert any(m["id"] == "franka_emika_panda" for m in s_data["models"])

    res_info = runner.invoke(app, ["models", "info", "zoo:franka_emika_panda@mjcf", "--json"])
    assert res_info.exit_code == 0, res_info.output
    i_data = json.loads(res_info.stdout)
    assert i_data["model"]["id"] == "franka_emika_panda"
    assert i_data["selected_representation"].endswith("@mjcf")

    res_missing = runner.invoke(app, ["models", "info", "nonexistent_robot_xyz"])
    assert res_missing.exit_code == 2


def test_offline_fetch_validate_benchmark_cache_and_diff(tmp_path: Path) -> None:
    runner = CliRunner()
    reg_path, cache_dir = _build_offline_cli_fixture(tmp_path)

    res_fetch = runner.invoke(
        app,
        [
            "models",
            "fetch",
            "demo_arm",
            "--all-formats",
            "--offline",
            "--cache-dir",
            str(cache_dir),
            "--registry",
            str(reg_path),
            "--json",
        ],
    )
    assert res_fetch.exit_code == 0, res_fetch.output
    f_data = json.loads(res_fetch.stdout)
    assert len(f_data["fetched"]) == 2

    res_val = runner.invoke(
        app,
        [
            "models",
            "validate",
            "demo_arm",
            "--all-formats",
            "--offline",
            "--no-render",
            "--cache-dir",
            str(cache_dir),
            "--registry",
            str(reg_path),
            "--json",
        ],
    )
    assert res_val.exit_code == 0, res_val.output
    v_data = json.loads(res_val.stdout)
    assert v_data["counts"]["fully_validated"] == 1
    assert v_data["counts"]["successfully_parsed"] == 2

    bench_out = tmp_path / "bench.json"
    res_bench = runner.invoke(
        app,
        [
            "benchmark",
            "--all",
            "--all-formats",
            "--offline",
            "--no-render",
            "--cache-dir",
            str(cache_dir),
            "--registry",
            str(reg_path),
            "--update-registry",
            "-o",
            str(bench_out),
        ],
    )
    assert res_bench.exit_code == 0, res_bench.output
    b_data = json.loads(bench_out.read_text(encoding="utf-8"))
    assert b_data["counts"]["unique_physical_robots"] == 2
    assert b_data["counts"]["fully_validated"] == 2

    # Audit, diff, and ghost-diff render directly via zoo:<id>[@fmt]
    render_png = tmp_path / "zoo_diff.png"
    res_diff = runner.invoke(
        app,
        [
            "zoo:demo_arm@urdf",
            "zoo:demo_arm_v2@urdf",
            "--offline",
            "--cache-dir",
            str(cache_dir),
            "--registry",
            str(reg_path),
            "--format",
            "json",
            "--render",
            str(render_png),
        ],
    )
    assert res_diff.exit_code == 0, res_diff.output
    diff_payload = json.loads(res_diff.stdout)
    assert diff_payload["schema_version"] == "1.0"
    assert render_png.is_file() and render_png.stat().st_size > 0

    res_status = runner.invoke(
        app, ["models", "cache", "status", "--cache-dir", str(cache_dir), "--json"]
    )
    assert res_status.exit_code == 0
    assert json.loads(res_status.stdout)["slot_count"] == 1

    res_clear = runner.invoke(
        app, ["models", "cache", "clear", "--cache-dir", str(cache_dir), "--json"]
    )
    assert res_clear.exit_code == 0
    assert json.loads(res_clear.stdout)["removed_slots"] == 1
    shutil.rmtree(tmp_path, ignore_errors=True)


def test_restricted_license_info_and_cli_fetch_gate(tmp_path: Path) -> None:
    runner = CliRunner()
    res_info = runner.invoke(app, ["models", "info", "zoo:universal_robots_ur5e@xacro", "--json"])
    assert res_info.exit_code == 0, res_info.output
    info = json.loads(res_info.stdout)["model"]
    rep = next(r for r in info["representations"] if r["id"] == "universal_robots_ur5e@xacro")
    assert rep["auto_download_allowed"] is False
    assert rep["redistribution_allowed"] is False
    assert rep["download_restriction"]

    res_blocked = runner.invoke(
        app,
        [
            "models",
            "fetch",
            "zoo:universal_robots_ur5e@xacro",
            "--cache-dir",
            str(tmp_path / "cli_blocked"),
            "--json",
        ],
    )
    assert res_blocked.exit_code == 2
    assert "Automatic download blocked" in res_blocked.output
