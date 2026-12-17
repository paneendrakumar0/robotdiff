"""Pre-commit hook wrapper commands for auditing and HEAD-diffing staged robot files."""

from __future__ import annotations

import re
from contextlib import ExitStack
from pathlib import Path
from typing import Annotated

import typer
from rich.console import Console

from robotdiff.config import (
    RobotDiffConfig,
    audit_policy,
    discover_config,
    evaluate_policy,
    load_config,
)
from robotdiff.diff_engine import AuditReport, DiffReport
from robotdiff.exceptions import RobotDiffError
from robotdiff.formatters import format_regression_summary
from robotdiff.git_refs import (
    git_ref_exists,
    git_repo_root,
    git_show_bytes,
    resolve_robot_input,
)
from robotdiff.parsers.loader import load_robot

_ROBOT_EXTENSIONS = frozenset(
    {".urdf", ".xacro", ".sdf", ".mjcf", ".usda", ".usd", ".usdc"}
)
_XML_COMMENT_RE = re.compile(r"<!--.*?-->", re.DOTALL)
_XML_PI_RE = re.compile(r"<\?.*?\?>", re.DOTALL)
_ROOT_TAG_RE = re.compile(r"<\s*([A-Za-z_][A-Za-z0-9_.:-]*)")

app = typer.Typer(
    name="robotdiff-hook",
    help="Pre-commit hooks for robotdiff physical audits and HEAD policy diffs.",
    add_completion=False,
)


def is_robot_description_file(path: Path) -> bool:
    """Return True if path is a robot description, skipping unrelated XMLs like package.xml."""
    if not path.is_file():
        return False
    suffix = path.suffix.lower()
    if suffix in _ROBOT_EXTENSIONS:
        return True
    if suffix != ".xml":
        return False

    try:
        snippet = path.read_bytes()[:16384].decode("utf-8", errors="ignore")
    except OSError:
        return False

    cleaned = _XML_COMMENT_RE.sub("", _XML_PI_RE.sub("", snippet))
    match = _ROOT_TAG_RE.search(cleaned)
    if match is None:
        return False
    root_tag = match.group(1).split(":")[-1].lower()
    if root_tag in ("mujoco", "sdf"):
        return True
    if root_tag == "robot":
        low = cleaned.lower()
        return "<group" not in low and "<disable_collisions" not in low
    return False


def _load_hook_config(file_path: Path, config_override: Path | None) -> RobotDiffConfig:
    if config_override is not None:
        return load_config(config_override)
    discovered = discover_config(file_path.parent) or discover_config(Path.cwd())
    return load_config(discovered)


def _emit_report_errors(
    file_path: Path,
    report: DiffReport | AuditReport,
    *,
    err_console: Console,
) -> bool:
    if not report.regressions:
        return False
    if report.has_errors:
        err_console.print(f"[bold red]{file_path}[/]: {report.error_count} error(s)")
    for reg in report.regressions:
        if reg.severity == "error":
            err_console.print(f"  {format_regression_summary(reg)}")
    return report.has_errors


@app.command()
def audit(
    files: Annotated[
        list[Path] | None,
        typer.Argument(help="Staged robot files passed by pre-commit."),
    ] = None,
    config: Annotated[
        Path | None,
        typer.Option("--config", help="Optional explicit .robotdiff.yml path."),
    ] = None,
    fail_on_regression: Annotated[
        bool,
        typer.Option(
            "--fail-on-regression/--no-fail-on-regression",
            help="Exit 1 when any Severity.ERROR regression is found.",
        ),
    ] = True,
) -> None:
    """Audit candidate robot description files without requiring ROS."""
    err_console = Console(stderr=True)
    had_error = False
    for candidate in files or []:
        if not is_robot_description_file(candidate):
            continue
        try:
            cfg = _load_hook_config(candidate, config)
            model = load_robot(candidate)
            report = audit_policy(model, config=cfg)
        except RobotDiffError as exc:
            err_console.print(f"[bold red]{candidate}[/]: Error: {exc}")
            had_error = True
            continue

        if _emit_report_errors(candidate, report, err_console=err_console):
            had_error = True

    if fail_on_regression and had_error:
        raise typer.Exit(code=1)


@app.command("head-diff")
def head_diff(
    files: Annotated[
        list[Path] | None,
        typer.Argument(help="Modified robot files passed by pre-commit."),
    ] = None,
    config: Annotated[
        Path | None,
        typer.Option("--config", help="Optional explicit .robotdiff.yml path."),
    ] = None,
    fail_on_regression: Annotated[
        bool,
        typer.Option(
            "--fail-on-regression/--no-fail-on-regression",
            help="Exit 1 when any Severity.ERROR regression or budget breach is found.",
        ),
    ] = True,
) -> None:
    """Diff modified robot descriptions against git HEAD (auditing newly added files)."""
    err_console = Console(stderr=True)
    cwd = Path.cwd()
    repo_root = git_repo_root(cwd)
    has_head = repo_root is not None and git_ref_exists("HEAD", cwd=repo_root)

    had_error = False
    with ExitStack() as stack:
        for candidate in files or []:
            if not is_robot_description_file(candidate):
                continue
            try:
                cfg = _load_hook_config(candidate, config)
                new_model = load_robot(candidate)

                rel_in_head: str | None = None
                if has_head and repo_root is not None:
                    try:
                        rel_candidate = (
                            candidate.resolve().relative_to(repo_root.resolve()).as_posix()
                        )
                        if git_show_bytes("HEAD", rel_candidate, cwd=repo_root) is not None:
                            rel_in_head = rel_candidate
                    except ValueError:
                        rel_in_head = None

                if rel_in_head is not None and repo_root is not None:
                    old_path, _ = resolve_robot_input(
                        f"HEAD:{rel_in_head}",
                        cwd=repo_root,
                        stack=stack,
                    )
                    old_model = load_robot(old_path)
                    report: DiffReport | AuditReport = evaluate_policy(
                        old_model,
                        new_model,
                        config=cfg,
                    )
                else:
                    report = audit_policy(new_model, config=cfg)
            except RobotDiffError as exc:
                err_console.print(f"[bold red]{candidate}[/]: Error: {exc}")
                had_error = True
                continue

            if _emit_report_errors(candidate, report, err_console=err_console):
                had_error = True

    if fail_on_regression and had_error:
        raise typer.Exit(code=1)


if __name__ == "__main__":
    app()
