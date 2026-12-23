"""Strict v1.x backward-compatibility contract tests across JSON, CLI, config, and Python API."""

from __future__ import annotations

import json
from importlib.metadata import version
from pathlib import Path

import pytest
from typer.testing import CliRunner

import robotdiff
from robotdiff import (
    AuditReport,
    BudgetConfig,
    ChecksConfig,
    DiffReport,
    Geometry,
    GeometryKind,
    Joint,
    JointType,
    Link,
    OutputFormat,
    ParseError,
    ParseWarning,
    Regression,
    RenderViews,
    RobotDiffConfig,
    RobotDiffError,
    RobotModel,
    Severity,
    SourceFormat,
    audit_model,
    audit_policy,
    build_sarif_document,
    check_self_collisions,
    compute_jacobian,
    compute_kinematics,
    diff_models,
    diff_srdf,
    evaluate_policy,
    format_json,
    format_markdown,
    format_report,
    format_sarif,
    format_terminal,
    load_config,
    load_robot,
    parse_mjcf,
    parse_sdf,
    parse_srdf,
    parse_urdf,
    parse_usd,
    parse_xacro,
    render_ghost_diff,
    render_html_diff,
    resolve_robot_input,
    sweep_workspace,
    validate_model,
)
from robotdiff.cli import app

REPO_ROOT = Path(__file__).resolve().parent.parent
FIXTURES = REPO_ROOT / "tests" / "fixtures"
runner = CliRunner()

_DIFF_JSON_V1_TOP_KEYS = {
    "schema_version",
    "old_name",
    "new_name",
    "old_format",
    "new_format",
    "policy_source",
    "has_errors",
    "error_count",
    "warning_count",
    "summary",
    "links",
    "joints",
    "joint_positions",
    "gravity_torques",
    "self_collisions",
    "sensors",
    "srdf",
    "jacobian",
    "workspace_sweep",
    "regressions",
    "warnings",
}

_AUDIT_JSON_V1_TOP_KEYS = {
    "schema_version",
    "mode",
    "model_name",
    "source_format",
    "policy_source",
    "has_errors",
    "error_count",
    "warning_count",
    "summary",
    "joint_positions",
    "gravity_torques",
    "self_collisions",
    "sensors",
    "srdf",
    "jacobian",
    "workspace_sweep",
    "regressions",
    "warnings",
}


def test_json_schema_v1_contract_preserved() -> None:
    old_model = load_robot(FIXTURES / "arm_v1.urdf")
    new_model = load_robot(FIXTURES / "arm_v2.urdf")
    report = diff_models(old_model, new_model)
    payload = json.loads(format_json(report))

    assert isinstance(payload["schema_version"], str)
    assert payload["schema_version"].startswith("1.")
    assert _DIFF_JSON_V1_TOP_KEYS.issubset(payload.keys())
    assert set(payload["warnings"].keys()) == {"old", "new"}
    assert {
        "mass_old_kg",
        "mass_new_kg",
        "mass_delta_kg",
        "com_shift_mm",
        "reach_delta_mm",
        "dof_old",
        "dof_new",
    }.issubset(payload["summary"].keys())
    assert {"added", "removed", "unchanged_count", "modified"}.issubset(payload["links"].keys())
    assert {"added", "removed", "unchanged_count", "modified"}.issubset(payload["joints"].keys())
    assert isinstance(payload["regressions"], list)

    audit = audit_model(old_model)
    audit_payload = json.loads(format_json(audit))
    assert isinstance(audit_payload["schema_version"], str)
    assert audit_payload["schema_version"].startswith("1.")
    assert audit_payload["mode"] == "audit"
    assert _AUDIT_JSON_V1_TOP_KEYS.issubset(audit_payload.keys())


def test_cli_v1_flags_backward_compatible(tmp_path: Path) -> None:
    old_path = FIXTURES / "arm_v1.urdf"
    new_path = FIXTURES / "arm_v2.urdf"
    bad_path = FIXTURES / "arm_v2_bad_inertia.urdf"
    cfg_path = REPO_ROOT / ".robotdiff.example.yml"

    ver = runner.invoke(app, ["--version"])
    assert ver.exit_code == 0
    assert f"robotdiff {version('robotdiff')}" in ver.stdout

    json_out = tmp_path / "diff.json"
    md_out = tmp_path / "diff.md"
    sarif_out = tmp_path / "diff.sarif"
    png_out = tmp_path / "diff.png"
    svg_out = tmp_path / "diff.svg"
    html_out = tmp_path / "diff.html"

    res_json = runner.invoke(
        app,
        [
            str(old_path),
            str(new_path),
            "--format",
            "json",
            "--output",
            str(json_out),
            "--render",
            str(png_out),
            "--render-svg",
            str(svg_out),
            "--render-html",
            str(html_out),
            "--views",
            "quad",
            "--pose",
            "elbow_joint=0.2",
            "--sweep",
            "8",
            "--config",
            str(cfg_path),
        ],
    )
    assert res_json.exit_code == 0, res_json.stdout
    parsed = json.loads(json_out.read_text(encoding="utf-8"))
    assert parsed["schema_version"].startswith("1.")
    assert png_out.stat().st_size > 0
    assert "<svg" in svg_out.read_text(encoding="utf-8")
    assert "robotdiff-data" in html_out.read_text(encoding="utf-8")

    res_md = runner.invoke(
        app,
        [str(old_path), str(new_path), "--format", "markdown", "--output", str(md_out)],
    )
    assert res_md.exit_code == 0
    assert md_out.stat().st_size > 0

    res_term = runner.invoke(app, [str(old_path), str(new_path), "--format", "terminal"])
    assert res_term.exit_code == 0
    assert len(res_term.stdout.strip()) > 0

    res_sarif = runner.invoke(
        app,
        [str(old_path), str(bad_path), "--format", "sarif", "--output", str(sarif_out)],
    )
    assert res_sarif.exit_code == 0
    assert sarif_out.stat().st_size > 0

    res_audit = runner.invoke(app, [str(old_path), "--format", "json"])
    assert res_audit.exit_code == 0
    assert json.loads(res_audit.stdout)["mode"] == "audit"

    res_reg = runner.invoke(
        app,
        [str(old_path), str(bad_path), "--fail-on-regression"],
    )
    assert res_reg.exit_code == 1


def test_v1_config_loading_with_absent_and_future_keys(tmp_path: Path) -> None:
    example_cfg = load_config(REPO_ROOT / ".robotdiff.example.yml")
    assert example_cfg.budgets.max_mass_delta_kg == pytest.approx(1.5)
    assert example_cfg.checks.fail_on_new_self_collision is True

    minimal_v1 = tmp_path / "minimal_v1.yml"
    minimal_v1.write_text(
        "budgets:\n  max_mass_delta_kg: 2.0\n",
        encoding="utf-8",
    )
    loaded_min = load_config(minimal_v1)
    assert loaded_min.budgets.max_mass_delta_kg == pytest.approx(2.0)
    assert loaded_min.budgets.max_gravity_torque_utilization_pct is None
    assert loaded_min.checks.fail_on_new_self_collision is True
    assert loaded_min.poses == {}
    assert loaded_min.sweep_samples == 0

    future_cfg = tmp_path / "future_v2.yml"
    future_cfg.write_text(
        """\
budgets:
  max_com_shift_mm: 25.0
  future_metric_budget: 99.0
checks:
  fail_on_new_self_collision: false
  future_nested_toggle: true
future_top_level_block:
  enabled: true
""",
        encoding="utf-8",
    )
    loaded_future = load_config(future_cfg)
    assert loaded_future.budgets.max_com_shift_mm == pytest.approx(25.0)
    assert loaded_future.checks.fail_on_new_self_collision is False


def test_public_python_api_imports_and_workflow(tmp_path: Path) -> None:
    assert robotdiff.__version__.startswith("1.")
    for symbol in (
        AuditReport,
        BudgetConfig,
        ChecksConfig,
        DiffReport,
        Geometry,
        GeometryKind,
        Joint,
        JointType,
        Link,
        OutputFormat,
        ParseError,
        ParseWarning,
        Regression,
        RenderViews,
        RobotDiffConfig,
        RobotDiffError,
        RobotModel,
        Severity,
        SourceFormat,
        audit_model,
        audit_policy,
        build_sarif_document,
        check_self_collisions,
        compute_jacobian,
        compute_kinematics,
        diff_models,
        diff_srdf,
        evaluate_policy,
        format_json,
        format_markdown,
        format_report,
        format_sarif,
        format_terminal,
        load_config,
        load_robot,
        parse_mjcf,
        parse_sdf,
        parse_srdf,
        parse_urdf,
        parse_usd,
        parse_xacro,
        render_ghost_diff,
        render_html_diff,
        resolve_robot_input,
        sweep_workspace,
        validate_model,
    ):
        assert symbol is not None

    m1 = load_robot(FIXTURES / "arm_v1.urdf")
    m2 = load_robot(FIXTURES / "arm_v2.urdf")
    kin = compute_kinematics(m1)
    assert kin.total_mass_kg > 0.0
    rep = diff_models(m1, m2)
    out_img = tmp_path / "api_diff.png"
    render_ghost_diff(m1, m2, out_img, report=rep)
    assert out_img.stat().st_size > 0
