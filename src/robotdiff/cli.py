"""Typer CLI entrypoint for robotdiff."""

from __future__ import annotations

import math
import sys
from contextlib import ExitStack
from pathlib import Path
from typing import Annotated, Any

import typer
import yaml
from rich.console import Console
from typer.core import TyperGroup

from robotdiff.config import audit_policy, discover_config, evaluate_policy, load_config
from robotdiff.diff_engine import AuditReport, DiffReport
from robotdiff.exceptions import RobotDiffError
from robotdiff.formatters import OutputFormat, format_report, format_sarif, render_terminal
from robotdiff.git_refs import git_repo_root, is_windows_drive_path, resolve_robot_input
from robotdiff.html_renderer import render_html_diff
from robotdiff.parsers.loader import load_robot
from robotdiff.renderer import RenderViews, render_ghost_diff
from robotdiff.srdf import SrdfModel, find_sibling_srdf, parse_srdf
from robotdiff.zoo.cli import benchmark_command, models_app, resolve_zoo_robot_input


class _RobotDiffGroup(TyperGroup):
    """Route legacy `robotdiff OLD [NEW] [OPTIONS...]` invocations to `diff`."""

    def parse_args(self, ctx: Any, args: list[str]) -> list[str]:
        if args and args[0] not in ("--help", "-h"):
            first = args[0]
            is_subcommand = first in self.commands and not Path(first).is_file()
            if not is_subcommand:
                args = ["diff", *args]
        return super().parse_args(ctx, args)


app = typer.Typer(
    name="robotdiff",
    cls=_RobotDiffGroup,
    help=(
        "Compute semantic, kinematic, and physical diffs or standalone audits for robot models "
        "(URDF, Xacro, MJCF, SDF, OpenUSD) and browse/validate the RobotDiff Model Zoo."
    ),
    add_completion=False,
)
app.add_typer(models_app, name="models")
app.command("benchmark")(benchmark_command)


def _write_stdout_text(text: str) -> None:
    """Write text to stdout, falling back to UTF-8 bytes when encoding rejects symbols."""
    try:
        sys.stdout.write(text)
    except UnicodeEncodeError:
        sys.stdout.flush()
        buffer = getattr(sys.stdout, "buffer", None)
        if buffer is not None:
            buffer.write(text.encode("utf-8"))
            buffer.flush()
        else:
            sys.stdout.write(text.encode("ascii", errors="replace").decode("ascii"))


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


def _resolve_cli_inputs(
    old: str,
    new: str | None,
    extra: list[str] | None,
    srdf: list[str] | None,
) -> tuple[str, str | None, list[str]]:
    positionals = [old]
    if new is not None:
        positionals.append(new)
    if extra:
        positionals.extend(extra)

    srdf_list = list(srdf) if srdf else []
    if len(srdf_list) == 1 and len(positionals) == 3:
        if positionals[2].lower().endswith(".srdf"):
            srdf_list.append(positionals.pop(2))
        elif positionals[0].lower().endswith(".srdf"):
            srdf_list.append(positionals.pop(0))

    if len(positionals) > 2:
        raise RobotDiffError(
            f"Expected at most two robot inputs (OLD [NEW]), got {len(positionals)}: "
            f"{positionals}"
        )
    if len(srdf_list) > 2:
        raise RobotDiffError(f"At most two --srdf paths may be specified, got {len(srdf_list)}")

    return positionals[0], (positionals[1] if len(positionals) == 2 else None), srdf_list


def _load_optional_srdf(
    spec: str | None,
    *,
    robot_path: Path,
    stack: ExitStack,
    auto_sibling: bool,
) -> SrdfModel | None:
    if spec is not None:
        resolved, _ = resolve_robot_input(spec, stack=stack)
        return parse_srdf(resolved)
    if auto_sibling:
        sibling = find_sibling_srdf(robot_path)
        if sibling is not None:
            return parse_srdf(sibling)
    return None


def _resolve_input_with_zoo(
    spec: str,
    *,
    stack: ExitStack,
    cache_dir: Path | None,
    offline: bool,
    registry: Path | None,
    cli_xacro_args: dict[str, str],
) -> tuple[Path, dict[str, str]]:
    zoo_hit = resolve_zoo_robot_input(
        spec,
        stack=stack,
        cache_dir=cache_dir,
        offline=offline,
        registry_path=registry,
    )
    if zoo_hit is not None:
        resolved_path, _, zoo_xacro_args = zoo_hit
        return resolved_path, {**zoo_xacro_args, **cli_xacro_args}
    resolved_path, _ = resolve_robot_input(spec, stack=stack)
    return resolved_path, dict(cli_xacro_args)


@app.command()
def diff(
    old: Annotated[
        str,
        typer.Argument(
            help=(
                "Path, git rev-spec (e.g. HEAD~1:robots/arm.urdf), or Model Zoo ID "
                "(e.g. zoo:panda@urdf) to baseline or audited robot."
            )
        ),
    ],
    new: Annotated[
        str | None,
        typer.Argument(
            help="Optional candidate robot file; omit to run a standalone single-robot audit."
        ),
    ] = None,
    extra: Annotated[
        list[str] | None,
        typer.Argument(hidden=True),
    ] = None,
    srdf: Annotated[
        list[str] | None,
        typer.Option(
            "--srdf",
            help="Optional MoveIt SRDF path(s): '--srdf OLD.srdf NEW.srdf' or '--srdf FILE.srdf'.",
        ),
    ] = None,
    fmt: Annotated[
        OutputFormat,
        typer.Option(
            "--format",
            "-f",
            case_sensitive=False,
            help="Output format (terminal, markdown, json, or sarif).",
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
    impact_output: Annotated[
        Path | None,
        typer.Option("--impact-output", help="Write an optional engineering-impact JSON report."),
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
    xacro_arg: Annotated[
        list[str] | None,
        typer.Option("--xacro-arg", help="Xacro argument NAME=VALUE; repeat as needed."),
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
    ee_link: Annotated[
        str | None,
        typer.Option(
            "--ee-link",
            help="Target end-effector link name for Jacobian, manipulability, and workspace sweep.",
        ),
    ] = None,
    sweep: Annotated[
        int | None,
        typer.Option(
            "--sweep",
            min=0,
            help=(
                "Number of seeded Monte Carlo joint samples for workspace/torque sweep "
                "(0 disables)."
            ),
        ),
    ] = None,
    fail_on_regression: Annotated[
        bool,
        typer.Option(
            "--fail-on-regression",
            help="Exit with code 1 if any physical regression of Severity.ERROR is detected.",
        ),
    ] = False,
    cache_dir: Annotated[
        Path | None,
        typer.Option(
            "--cache-dir",
            help="Override local cache directory when resolving Model Zoo identifiers.",
        ),
    ] = None,
    offline: Annotated[
        bool,
        typer.Option(
            "--offline",
            help="Resolve Model Zoo identifiers strictly from cached local files.",
        ),
    ] = False,
    registry: Annotated[
        Path | None,
        typer.Option(
            "--registry",
            help="Custom Model Zoo registry JSON path.",
        ),
    ] = None,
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
    """Compare two robot descriptions, or audit a single robot when NEW is omitted."""
    err_console = Console(stderr=True)
    with ExitStack() as stack:
        try:
            old_spec, new_spec, srdf_specs = _resolve_cli_inputs(old, new, extra, srdf)
            xacro_args: dict[str, str] = {}
            for item in xacro_arg or []:
                if "=" not in item:
                    raise RobotDiffError(f"Invalid --xacro-arg '{item}'; expected NAME=VALUE")
                name, value = item.split("=", 1)
                if not name or any(ch.isspace() for ch in name):
                    raise RobotDiffError(f"Invalid Xacro argument name in '{item}'")
                xacro_args[name] = value
            if impact_output is not None and new_spec is None:
                raise RobotDiffError("--impact-output requires two robot inputs")
            joint_positions = parse_pose_inputs(pose, pose_file)
            old_path, old_xacro_args = _resolve_input_with_zoo(
                old_spec,
                stack=stack,
                cache_dir=cache_dir,
                offline=offline,
                registry=registry,
                cli_xacro_args=xacro_args,
            )
            old_model = load_robot(old_path, xacro_args=old_xacro_args)

            if new_spec is None:
                if len(srdf_specs) > 1:
                    raise RobotDiffError("Single-robot audit mode accepts at most one --srdf path")
                discovered = (
                    config
                    if config is not None
                    else (discover_config(old_path.parent) or discover_config(Path.cwd()))
                )
                cfg = load_config(discovered)
                srdf_model = _load_optional_srdf(
                    srdf_specs[0] if srdf_specs else None,
                    robot_path=old_path,
                    stack=stack,
                    auto_sibling=srdf_specs == [],
                )
                report: DiffReport | AuditReport = audit_policy(
                    old_model,
                    config=cfg,
                    joint_positions=joint_positions or None,
                    srdf=srdf_model,
                    ee_link=ee_link,
                    sweep_samples=sweep,
                )
                new_model = old_model
            else:
                new_path, new_xacro_args = _resolve_input_with_zoo(
                    new_spec,
                    stack=stack,
                    cache_dir=cache_dir,
                    offline=offline,
                    registry=registry,
                    cli_xacro_args=xacro_args,
                )
                discovered = (
                    config
                    if config is not None
                    else (discover_config(new_path.parent) or discover_config(Path.cwd()))
                )
                cfg = load_config(discovered)
                new_model = load_robot(new_path, xacro_args=new_xacro_args)

                if len(srdf_specs) == 2:
                    srdf_old_spec: str | None = srdf_specs[0]
                    srdf_new_spec: str | None = srdf_specs[1]
                    auto_srdf = False
                elif len(srdf_specs) == 1:
                    srdf_old_spec = None
                    srdf_new_spec = srdf_specs[0]
                    auto_srdf = False
                else:
                    srdf_old_spec = None
                    srdf_new_spec = None
                    auto_srdf = True

                srdf_old_model = _load_optional_srdf(
                    srdf_old_spec,
                    robot_path=old_path,
                    stack=stack,
                    auto_sibling=auto_srdf,
                )
                srdf_new_model = _load_optional_srdf(
                    srdf_new_spec,
                    robot_path=new_path,
                    stack=stack,
                    auto_sibling=auto_srdf,
                )
                report = evaluate_policy(
                    old_model,
                    new_model,
                    config=cfg,
                    joint_positions=joint_positions or None,
                    srdf_old=srdf_old_model,
                    srdf_new=srdf_new_model,
                    ee_link=ee_link,
                    sweep_samples=sweep,
                )
            if new_spec is None:
                sarif_spec = old_spec
                sarif_resolved = old_path
            else:
                sarif_spec = new_spec
                sarif_resolved = new_path
        except RobotDiffError as exc:
            err_console.print(f"[bold red]Error:[/] {exc}")
            raise typer.Exit(code=2) from exc

        if fmt == OutputFormat.SARIF:
            cwd = Path.cwd()
            repo_root = git_repo_root(cwd) or cwd
            artifact_uri: str | None = None
            try:
                artifact_uri = sarif_resolved.resolve().relative_to(repo_root.resolve()).as_posix()
            except ValueError:
                raw_spec = str(sarif_spec)
                if (
                    not raw_spec.startswith(("file://", "zoo:", "model:"))
                    and not is_windows_drive_path(raw_spec)
                    and ":" in raw_spec
                ):
                    artifact_uri = raw_spec.split(":", 1)[1].replace("\\", "/").lstrip("./")
            rendered_sarif = format_sarif(report, artifact_uri=artifact_uri, repo_root=repo_root)
            if output is not None:
                output.parent.mkdir(parents=True, exist_ok=True)
                output.write_text(rendered_sarif, encoding="utf-8")
            else:
                _write_stdout_text(rendered_sarif)
        elif output is not None:
            rendered = format_report(report, fmt)
            output.parent.mkdir(parents=True, exist_ok=True)
            output.write_text(rendered, encoding="utf-8")
        elif fmt == OutputFormat.TERMINAL:
            try:
                render_terminal(report, console=Console())
            except UnicodeEncodeError:
                _write_stdout_text(format_report(report, OutputFormat.TERMINAL))
        else:
            _write_stdout_text(format_report(report, fmt))

        if render is not None:
            render_ghost_diff(old_model, new_model, render, report=report, fmt="png", views=views)
        if render_svg is not None:
            render_ghost_diff(
                old_model, new_model, render_svg, report=report, fmt="svg", views=views
            )
        if render_html is not None:
            render_html_diff(old_model, new_model, render_html, report=report)

        if impact_output is not None:
            from robotdiff.impact import format_engineering_impact

            assert isinstance(report, DiffReport)
            impact_output.parent.mkdir(parents=True, exist_ok=True)
            impact_output.write_text(format_engineering_impact(report), encoding="utf-8")

    if fail_on_regression and report.has_errors:
        raise typer.Exit(code=1)
