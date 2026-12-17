"""Typer CLI entrypoint for robotdiff."""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path
from typing import Annotated

import typer
from rich.console import Console

from robotdiff.diff_engine import diff_models
from robotdiff.exceptions import RobotDiffError
from robotdiff.formatters import OutputFormat, format_report, render_terminal
from robotdiff.html_renderer import render_html_diff
from robotdiff.parsers.loader import load_robot
from robotdiff.renderer import RenderViews, render_ghost_diff

app = typer.Typer(
    name="robotdiff",
    help=(
        "Compute semantic, kinematic, and physical diffs between robot description files "
        "(URDF, Xacro, MJCF, SDF)."
    ),
    add_completion=False,
)


def parse_pose_inputs(
    pose: str | None,
    pose_file: Path | None,
) -> dict[str, float]:
    """Parse --pose and --pose-file inputs into a joint_name -> position mapping."""
    positions: dict[str, float] = {}

    if pose_file is not None:
        if not pose_file.is_file():
            raise RobotDiffError(f"Pose file does not exist: '{pose_file}'")
        raw_text = pose_file.read_text(encoding="utf-8")
        positions.update(_parse_pose_mapping_text(raw_text, source=pose_file))

    if pose is not None and pose.strip():
        for token in pose.replace(";", ",").split(","):
            item = token.strip()
            if not item:
                continue
            if "=" not in item:
                raise RobotDiffError(
                    f"Invalid --pose entry '{item}'; expected 'joint_name=value'"
                )
            jname, raw_val = item.split("=", 1)
            jname = jname.strip()
            if not jname:
                raise RobotDiffError(f"Empty joint name in --pose entry '{item}'")
            positions[jname] = _parse_finite_float(raw_val.strip(), label=jname)

    return positions


def _parse_pose_mapping_text(raw_text: str, *, source: Path) -> dict[str, float]:
    stripped = raw_text.strip()
    if not stripped:
        return {}

    if stripped.startswith("{"):
        try:
            data = json.loads(stripped)
        except json.JSONDecodeError as exc:
            raise RobotDiffError(f"Invalid JSON in pose file '{source}': {exc}") from exc
    else:
        data = _parse_simple_yaml_mapping(stripped, source=source)

    if not isinstance(data, dict):
        raise RobotDiffError(f"Pose file '{source}' must define a mapping of joint_name: value")

    out: dict[str, float] = {}
    for k, v in data.items():
        if isinstance(v, bool) or not isinstance(v, (int, float)):
            raise RobotDiffError(
                f"Non-numeric value for joint '{k}' in pose file '{source}': {v!r}"
            )
        val = float(v)
        if not math.isfinite(val):
            raise RobotDiffError(f"Non-finite value for joint '{k}' in pose file '{source}'")
        out[str(k)] = val
    return out


def _parse_simple_yaml_mapping(text: str, *, source: Path) -> dict[str, float]:
    mapping: dict[str, float] = {}
    for lineno, line in enumerate(text.splitlines(), start=1):
        clean = line.split("#", 1)[0].strip()
        if not clean:
            continue
        if ":" not in clean:
            raise RobotDiffError(f"{source}:{lineno}: expected 'joint_name: value'")
        key, raw_val = clean.split(":", 1)
        jname = key.strip().strip("\"'")
        if not jname:
            raise RobotDiffError(f"{source}:{lineno}: empty joint name")
        mapping[jname] = _parse_finite_float(
            raw_val.strip().strip("\"'"), label=f"{source}:{lineno}:{jname}"
        )
    return mapping


def _parse_finite_float(raw: str, *, label: str) -> float:
    try:
        val = float(raw)
    except ValueError as exc:
        raise RobotDiffError(f"Invalid numeric pose value '{raw}' for '{label}'") from exc
    if not math.isfinite(val):
        raise RobotDiffError(f"Non-finite pose value '{raw}' for '{label}'")
    return val


@app.command()
def diff(
    old: Annotated[
        Path,
        typer.Argument(help="Path to the baseline/old robot description file."),
    ],
    new: Annotated[
        Path,
        typer.Argument(help="Path to the candidate/new robot description file."),
    ],
    fmt: Annotated[
        OutputFormat,
        typer.Option(
            "--format",
            "-f",
            case_sensitive=False,
            help="Output format (terminal, markdown, or json).",
        ),
    ] = OutputFormat.TERMINAL,
    output: Annotated[
        Path | None,
        typer.Option(
            "--output",
            "-o",
            help="Write output report to FILE instead of stdout.",
        ),
    ] = None,
    pose: Annotated[
        str | None,
        typer.Option(
            "--pose",
            help="Joint configuration overrides as 'joint1=1.57,joint2=-0.5'.",
        ),
    ] = None,
    pose_file: Annotated[
        Path | None,
        typer.Option(
            "--pose-file",
            help="Path to JSON or YAML file mapping joint names to positions (rad or m).",
        ),
    ] = None,
    render: Annotated[
        Path | None,
        typer.Option(
            "--render",
            help="Render a 3D ghost-diff PNG image to FILE.",
        ),
    ] = None,
    render_svg: Annotated[
        Path | None,
        typer.Option(
            "--render-svg",
            help="Render a 3D ghost-diff SVG vector image to FILE.",
        ),
    ] = None,
    render_html: Annotated[
        Path | None,
        typer.Option(
            "--render-html",
            help="Export a standalone interactive 3D HTML ghost-diff viewer to FILE.",
        ),
    ] = None,
    views: Annotated[
        RenderViews,
        typer.Option(
            "--views",
            case_sensitive=False,
            help="Camera layout for --render / --render-svg (iso or quad).",
        ),
    ] = RenderViews.ISO,
    fail_on_regression: Annotated[
        bool,
        typer.Option(
            "--fail-on-regression",
            help="Exit with code 1 if any physical regression of Severity.ERROR is detected.",
        ),
    ] = False,
) -> None:
    """Compare two robot description files and report physical, kinematic, and structural diffs."""
    err_console = Console(stderr=True)
    try:
        joint_positions = parse_pose_inputs(pose, pose_file)
        old_model = load_robot(old)
        new_model = load_robot(new)
    except RobotDiffError as exc:
        err_console.print(f"[bold red]Error:[/] {exc}")
        raise typer.Exit(code=2) from exc

    report = diff_models(
        old_model,
        new_model,
        joint_positions=joint_positions or None,
    )

    if output is not None:
        rendered = format_report(report, fmt)
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(rendered, encoding="utf-8")
    elif fmt == OutputFormat.TERMINAL:
        render_terminal(report, console=Console())
    else:
        sys.stdout.write(format_report(report, fmt))

    if render is not None:
        render_ghost_diff(old_model, new_model, render, report=report, fmt="png", views=views)
    if render_svg is not None:
        render_ghost_diff(old_model, new_model, render_svg, report=report, fmt="svg", views=views)
    if render_html is not None:
        render_html_diff(old_model, new_model, render_html, report=report)

    if fail_on_regression and report.has_errors:
        raise typer.Exit(code=1)
