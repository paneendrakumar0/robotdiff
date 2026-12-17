"""Unit tests for formatters (terminal, markdown, json) and CLI exit codes."""

from __future__ import annotations

import json
from pathlib import Path

from typer.testing import CliRunner

from robotdiff.cli import app
from robotdiff.diff_engine import diff_models
from robotdiff.formatters import format_json, format_markdown, format_terminal
from robotdiff.parsers import load_robot

FIXTURES = Path(__file__).parent / "fixtures"
runner = CliRunner()


def test_formatters_produce_expected_outputs() -> None:
    v1 = load_robot(FIXTURES / "arm_v1.urdf")
    v2 = load_robot(FIXTURES / "arm_v2.urdf")
    report = diff_models(v1, v2)

    term = format_terminal(report)
    assert "robotdiff Summary" in term
    assert "Mechanical & Kinematic Summary" in term
    assert "1.8000 kg" in term
    assert "87.43 mm" in term
    assert "No physical regressions detected" in term

    md = format_markdown(report)
    assert "## robotdiff Report" in md
    assert "<details>" in md
    assert "</details>" in md
    assert "<summary>Link Changes" in md
    assert "<summary>Joint Changes" in md

    parsed = json.loads(format_json(report))
    assert parsed["has_errors"] is False
    assert abs(parsed["summary"]["mass_delta_kg"] - 1.8) < 1e-9
    assert abs(parsed["summary"]["com_shift_mm"] - 87.43443359) < 1e-5


def test_cli_exit_codes_and_output_flags(tmp_path: Path) -> None:
    v1 = str(FIXTURES / "arm_v1.urdf")
    v2 = str(FIXTURES / "arm_v2.urdf")
    bad = str(FIXTURES / "arm_v2_bad_inertia.urdf")

    res_ok = runner.invoke(app, [v1, v2, "--fail-on-regression"])
    assert res_ok.exit_code == 0

    # Without --fail-on-regression, regression report still exits 0
    res_bad_no_fail = runner.invoke(app, [v1, bad])
    assert res_bad_no_fail.exit_code == 0
    assert "triangle_inequality_violation" in res_bad_no_fail.stdout

    # With --fail-on-regression, Severity.ERROR exits with code 1
    res_bad_fail = runner.invoke(app, [v1, bad, "--fail-on-regression"])
    assert res_bad_fail.exit_code == 1

    # Write markdown & json to --output
    md_out = tmp_path / "pr_comment.md"
    res_md = runner.invoke(app, [v1, v2, "--format", "markdown", "--output", str(md_out)])
    assert res_md.exit_code == 0
    assert "<details>" in md_out.read_text(encoding="utf-8")

    json_out = tmp_path / "diff.json"
    res_json = runner.invoke(
        app,
        [v1, bad, "--format", "json", "--output", str(json_out), "--fail-on-regression"],
    )
    assert res_json.exit_code == 1
    payload = json.loads(json_out.read_text(encoding="utf-8"))
    assert payload["has_errors"] is True
    assert payload["error_count"] == 3

    # Missing file gives clean parse error and non-zero exit code 2
    res_missing = runner.invoke(app, [v1, str(tmp_path / "nonexistent.urdf")])
    assert res_missing.exit_code == 2
