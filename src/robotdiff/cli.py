"""Typer CLI entrypoint for robotdiff."""

from __future__ import annotations

import math
import sys
from contextlib import ExitStack
from pathlib import Path
from typing import Annotated

import typer
import yaml
from rich.console import Console

from robotdiff.config import discover_config, evaluate_policy, load_config
from robotdiff.exceptions import RobotDiffError
from robotdiff.formatters import OutputFormat, format_report, render_terminal
from robotdiff.git_refs import resolve_robot_input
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

    try:
        data = yaml.safe_load(stripped)
    except yaml.YAMLError as exc:
        raise RobotDiffError(f"Invalid JSON/YAML in pose file '{source}': {exc}") from exc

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


def _parse_finite_float(raw: str, *, label: str) -> float:
    try:
        val = float(raw)
    except ValueError as exc:
        raise RobotDiffError(f"Invalid numeric pose value '{raw}' for '{label}'") from exc
    if not math.isfinite(val):
        raise RobotDiffError(f"Non-finite pose value '{raw}' for '{label}'")
    return val


def _version_callback(value: bool) -> None:
    if value:
        from robotdiff import __version__

        typer.echo(f"robotdiff {__version__}")
        raise typer.Exit()


@app.command()
def diff(
    old: Annotated[
        str,
        typer.Argument(
            help="Path or git rev-spec (e.g. HEAD~1:robots/arm.urdf) to baseline robot file."
        ),
    ],
    new: Annotated[
        str,
        typer.Argument(
            help="Path or git rev-spec (e.g. feature:robots/arm.urdf) to candidate robot file."
        ),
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
    config: Annotated[
        Path | None,
        typer.Option(
            "--config",
            help="Path to .robotdiff.yml policy config (auto-discovered by default).",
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
    version: Annotated[
        bool,
        typer.Option(
            "--version",
            "-V",
            callback=_version_callback,
            is_eager=True,
            help="Show robotdiff version and exit.",
        ),
    ] = False,
) -> None:
    """Compare two robot description files and report physical, kinematic, and structural diffs."""
    err_console = Console(stderr=True)
    with ExitStack() as stack:
        try:
            joint_positions = parse_pose_inputs(pose, pose_file)
            old_path, _ = resolve_robot_input(old, stack=stack)
            new_path, _ = resolve_robot_input(new, stack=stack)
            discovered = (
                config
                if config is not None
                else (discover_config(new_path.parent) or discover_config(Path.cwd()))
            )
            cfg = load_config(discovered)
            old_model = load_robot(old_path)
            new_model = load_robot(new_path)
        except RobotDiffError as exc:
            err_console.print(f"[bold red]Error:[/] {exc}")
            raise typer.Exit(code=2) from exc

        report = evaluate_policy(
            old_model,
            new_model,
            config=cfg,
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
            render_ghost_diff(
                old_model, new_model, render_svg, report=report, fmt="svg", views=views
            )
        if render_html is not None:
            render_html_diff(old_model, new_model, render_html, report=report)

    if fail_on_regression and report.has_errors:
        raise typer.Exit(code=1)
