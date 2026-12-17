"""Typer CLI entrypoint for robotdiff."""

from __future__ import annotations

import sys
from pathlib import Path
from typing import Annotated

import typer
from rich.console import Console

from robotdiff.diff_engine import diff_models
from robotdiff.exceptions import RobotDiffError
from robotdiff.formatters import OutputFormat, format_report, render_terminal
from robotdiff.parsers.loader import load_robot
from robotdiff.renderer import render_ghost_diff

app = typer.Typer(
    name="robotdiff",
    help=(
        "Compute semantic, kinematic, and physical diffs between robot description files "
        "(URDF, Xacro, MJCF)."
    ),
    add_completion=False,
)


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
    render: Annotated[
        Path | None,
        typer.Option(
            "--render",
            help="Render a 1600x900 3D ghost-diff PNG image to FILE.",
        ),
    ] = None,
    render_svg: Annotated[
        Path | None,
        typer.Option(
            "--render-svg",
            help="Render a 3D ghost-diff SVG vector image to FILE.",
        ),
    ] = None,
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
        old_model = load_robot(old)
        new_model = load_robot(new)
    except RobotDiffError as exc:
        err_console.print(f"[bold red]Parse error:[/] {exc}")
        raise typer.Exit(code=2) from exc

    report = diff_models(old_model, new_model)

    if output is not None:
        rendered = format_report(report, fmt)
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(rendered, encoding="utf-8")
    elif fmt == OutputFormat.TERMINAL:
        render_terminal(report, console=Console())
    else:
        sys.stdout.write(format_report(report, fmt))

    if render is not None:
        render_ghost_diff(old_model, new_model, render, report=report, fmt="png")
    if render_svg is not None:
        render_ghost_diff(old_model, new_model, render_svg, report=report, fmt="svg")

    if fail_on_regression and report.has_errors:
        raise typer.Exit(code=1)
