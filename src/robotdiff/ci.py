"""CI diff runner and sticky GitHub PR comment bot for robotdiff."""

from __future__ import annotations

import fnmatch
import json
import os
import re
import tempfile
import urllib.error
import urllib.parse
import urllib.request
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path, PurePosixPath
from typing import Annotated, Any, Literal

import typer

from robotdiff.config import evaluate_policy, load_config
from robotdiff.diff_engine import DiffReport, diff_models, validate_model
from robotdiff.exceptions import RobotDiffError
from robotdiff.formatters import build_sarif_document, format_markdown
from robotdiff.git_refs import (
    git_ls_tree as _git_ls_tree,
)
from robotdiff.git_refs import (
    git_ref_exists as _git_ref_exists,
)
from robotdiff.git_refs import (
    git_show_bytes as _git_show_bytes,
)
from robotdiff.git_refs import (
    materialize_snapshot as _materialize_snapshot,
)
from robotdiff.git_refs import (
    run_git as _run_git,
)
from robotdiff.kinematics import compute_kinematics
from robotdiff.models import RobotModel
from robotdiff.parsers.loader import load_robot
from robotdiff.renderer import render_ghost_diff

COMMENT_MARKER = "<!-- robotdiff-pr-comment -->"
_EMPTY_TREE_SHA = "4b825dc642cb6eb9a060e54bf8d69288fbee4904"
_SAFE_BRANCH_RE = re.compile(r"^[A-Za-z0-9._/-]+$")


def _validate_no_control_chars(value: str, *, field_name: str) -> str:
    if any(ord(ch) < 32 or ord(ch) == 127 for ch in value):
        raise RobotDiffError(f"Unsafe control characters in {field_name}")
    if "\r" in value or "\n" in value:
        raise RobotDiffError(f"Newlines are not permitted in {field_name}")
    return value


def _sanitize_output_path(
    raw_path: str | Path,
    *,
    base_dir: Path,
    require_inside_base: bool,
    field_name: str,
) -> Path:
    raw_str = _validate_no_control_chars(str(raw_path).strip(), field_name=field_name)
    if not raw_str:
        raise RobotDiffError(f"{field_name} cannot be empty")
    if "::" in raw_str:
        raise RobotDiffError(f"Invalid workflow command sequence in {field_name}: '{raw_str}'")

    posix_parts = PurePosixPath(raw_str.replace("\\", "/")).parts
    native_parts = Path(raw_str).parts
    if ".." in posix_parts or ".." in native_parts:
        raise RobotDiffError(f"Path traversal ('..') is not allowed in {field_name}: '{raw_str}'")

    base_resolved = base_dir.resolve()
    candidate = Path(raw_str)
    resolved = (
        candidate.resolve()
        if candidate.is_absolute()
        else (base_resolved / candidate).resolve()
    )
    if (require_inside_base or not candidate.is_absolute()) and not resolved.is_relative_to(
        base_resolved
    ):
        raise RobotDiffError(
            f"Output path for {field_name} escapes workspace root '{base_resolved}': '{raw_str}'"
        )
    return resolved


def _sanitize_branch_name(raw_branch: str) -> str:
    cleaned = _validate_no_control_chars(raw_branch.strip(), field_name="upload-images-branch")
    if not cleaned:
        return ""
    if ".." in cleaned or cleaned.startswith("-") or not _SAFE_BRANCH_RE.match(cleaned):
        raise RobotDiffError(f"Invalid git branch name for upload-images-branch: '{cleaned}'")
    return cleaned


def _safe_echo_text(text: str) -> str:
    return (
        "".join(ch if ord(ch) >= 32 and ord(ch) != 127 else " " for ch in text)
        .replace("::", "")
        .replace("<!--", "")
        .replace("-->", "")
    )


def _is_fork_pr(event: Mapping[str, Any]) -> bool:
    pr = event.get("pull_request")
    if not isinstance(pr, Mapping):
        return False
    head = pr.get("head")
    base = pr.get("base")
    if not isinstance(head, Mapping):
        return False
    head_repo = head.get("repo")
    base_repo = base.get("repo") if isinstance(base, Mapping) else None
    if isinstance(head_repo, Mapping):
        if head_repo.get("fork") is True:
            return True
        if isinstance(base_repo, Mapping):
            head_name = head_repo.get("full_name")
            base_name = base_repo.get("full_name")
            if isinstance(head_name, str) and isinstance(base_name, str) and head_name != base_name:
                return True
    return False


def _validate_github_base_url(raw_url: str, *, field_name: str) -> str:
    cleaned = _validate_no_control_chars(raw_url.strip(), field_name=field_name).rstrip("/")
    parsed = urllib.parse.urlparse(cleaned)
    host = (parsed.hostname or "").lower()
    is_loopback = host in {"localhost", "127.0.0.1", "::1"}
    if parsed.scheme != "https" and not (parsed.scheme == "http" and is_loopback):
        raise RobotDiffError(
            f"Unsupported or insecure {field_name} URL '{cleaned}'; expected https://"
        )
    if not parsed.netloc:
        raise RobotDiffError(f"Missing host in {field_name} URL '{cleaned}'")
    return cleaned

app = typer.Typer(
    name="robotdiff-ci",
    help="Detect changed robot descriptions in git and post PR diff summaries.",
    add_completion=False,
)


@dataclass(slots=True)
class ChangedRobotFile:
    """Changed robot description file detected between git refs."""

    status: Literal["added", "modified", "deleted", "renamed"]
    old_path: str | None
    new_path: str | None

    @property
    def display_path(self) -> str:
        if self.status == "renamed" and self.old_path and self.new_path:
            return f"{self.old_path} -> {self.new_path}"
        return self.new_path or self.old_path or ""

    @property
    def slug(self) -> str:
        raw = self.new_path or self.old_path or "robot"
        return re.sub(r"[^A-Za-z0-9_.-]+", "_", raw).strip("_") or "robot"


@dataclass(slots=True)
class RobotDiffEntry:
    """Computed diff, regressions, and rendered asset paths for one changed robot."""

    change: ChangedRobotFile
    report: DiffReport
    png_path: Path | None = None
    svg_path: Path | None = None
    image_url: str | None = None


def _is_robot_xml_bytes(data: bytes | None) -> bool:
    if not data:
        return False
    text = data.decode("utf-8", errors="ignore").lower()
    return "<mujoco" in text or "<sdf" in text


def _matches_any_glob(path_str: str, patterns: list[str]) -> bool:
    posix = PurePosixPath(path_str)
    return any(fnmatch.fnmatch(path_str, pat) or posix.match(pat) for pat in patterns)


def _parse_file_patterns(raw: str) -> list[str]:
    if not raw.strip():
        return []
    return [tok.strip() for tok in re.split(r"[\s,]+", raw.strip()) if tok.strip()]


def resolve_base_ref(base_ref: str | None, *, cwd: Path) -> str:
    """Resolve comparison base git ref from CLI flag, GitHub event payload, or HEAD~1."""
    if base_ref:
        return base_ref

    event = _load_github_event()
    if event:
        pr = event.get("pull_request")
        if isinstance(pr, dict):
            base = pr.get("base")
            if isinstance(base, dict) and isinstance(base.get("sha"), str) and base["sha"]:
                base_sha = str(base["sha"])
                if not _git_ref_exists(base_sha, cwd=cwd):
                    _run_git(["fetch", "--depth=1", "origin", base_sha], cwd=cwd, check=False)
                if _git_ref_exists(base_sha, cwd=cwd):
                    return base_sha
                if isinstance(base.get("ref"), str) and base["ref"]:
                    base_branch = str(base["ref"])
                    if not _git_ref_exists(f"origin/{base_branch}", cwd=cwd):
                        _run_git(
                            ["fetch", "--depth=1", "origin", base_branch], cwd=cwd, check=False
                        )
                    if _git_ref_exists(f"origin/{base_branch}", cwd=cwd):
                        return f"origin/{base_branch}"
        before = event.get("before")
        if (
            isinstance(before, str)
            and before
            and set(before) != {"0"}
            and _git_ref_exists(before, cwd=cwd)
        ):
            return before

    if _git_ref_exists("HEAD~1", cwd=cwd):
        return "HEAD~1"
    return _EMPTY_TREE_SHA


def detect_changed_robot_files(
    base_ref: str,
    head_ref: str,
    *,
    cwd: Path,
    file_globs: list[str] | None = None,
) -> list[ChangedRobotFile]:
    """Inspect git diff between base_ref and head_ref for URDF, Xacro, or MJCF files."""
    if base_ref == _EMPTY_TREE_SHA:
        proc = _run_git(["diff", "--name-status", "-z", base_ref, head_ref], cwd=cwd, check=False)
    else:
        proc = _run_git(
            ["diff", "--name-status", "-z", f"{base_ref}...{head_ref}"],
            cwd=cwd,
            check=False,
        )
        if proc.returncode != 0:
            proc = _run_git(
                ["diff", "--name-status", "-z", base_ref, head_ref],
                cwd=cwd,
                check=False,
            )

    if proc.returncode != 0:
        err = proc.stderr.decode("utf-8", errors="replace").strip()
        raise RuntimeError(f"git diff failed: {err}")

    tokens = [tok.decode("utf-8", errors="replace") for tok in proc.stdout.split(b"\x00")]
    changes: list[ChangedRobotFile] = []
    idx = 0
    while idx < len(tokens):
        status_tok = tokens[idx]
        idx += 1
        if not status_tok:
            continue
        code = status_tok[0]
        if code in ("R", "C"):
            if idx + 1 >= len(tokens):
                break
            old_p = tokens[idx]
            new_p = tokens[idx + 1]
            idx += 2
            change = ChangedRobotFile(
                status="renamed" if code == "R" else "added",
                old_path=old_p if code == "R" else None,
                new_path=new_p,
            )
        else:
            if idx >= len(tokens):
                break
            path_p = tokens[idx]
            idx += 1
            if code == "A":
                change = ChangedRobotFile(status="added", old_path=None, new_path=path_p)
            elif code == "D":
                change = ChangedRobotFile(status="deleted", old_path=path_p, new_path=None)
            else:
                change = ChangedRobotFile(status="modified", old_path=path_p, new_path=path_p)

        if _should_include_change(
            change, base_ref=base_ref, head_ref=head_ref, cwd=cwd, globs=file_globs
        ):
            changes.append(change)

    return changes


def _should_include_change(
    change: ChangedRobotFile,
    *,
    base_ref: str,
    head_ref: str,
    cwd: Path,
    globs: list[str] | None,
) -> bool:
    candidates = [p for p in (change.new_path, change.old_path) if p is not None]
    if not candidates:
        return False

    if globs:
        return any(_matches_any_glob(p, globs) for p in candidates)

    target_path = change.new_path or change.old_path or ""
    lower = target_path.lower()
    if lower.endswith((".urdf", ".xacro", ".sdf", ".usda")):
        return True
    if lower.endswith(".usd"):
        return any(
            path_val is not None
            and (_git_show_bytes(ref, path_val, cwd=cwd) or b"")
            .lstrip(b"\xef\xbb\xbf \t\r\n")
            .startswith(b"#usda")
            for ref, path_val in ((head_ref, change.new_path), (base_ref, change.old_path))
        )
    if lower.endswith((".xml", ".mjcf")):
        return any(
            path_val is not None
            and _is_robot_xml_bytes(_git_show_bytes(ref, path_val, cwd=cwd))
            for ref, path_val in ((head_ref, change.new_path), (base_ref, change.old_path))
        )
    return False


def _build_added_report(new_model: RobotModel) -> DiffReport:
    empty_old = RobotModel(name="none", source_format=new_model.source_format)
    return diff_models(empty_old, new_model)


def _build_deleted_report(old_model: RobotModel) -> DiffReport:
    empty_new = RobotModel(name="deleted", source_format=old_model.source_format)
    old_kin = compute_kinematics(old_model)
    new_kin = compute_kinematics(empty_new)
    report = diff_models(old_model, empty_new)
    # Deleting a robot file intentionally removes all links; clear empty-model errors.
    report.regressions = []
    report.old_kinematics = old_kin
    report.new_kinematics = new_kin
    return report


def run_ci(
    *,
    repo_root: Path,
    base_ref: str | None = None,
    head_ref: str = "HEAD",
    files: str = "",
    output_dir: Path = Path(".robotdiff-out"),
    config: Path | None = None,
    fail_on_regression: bool = False,
    comment_on_pr: bool = False,
    upload_images_branch: str = "",
    sarif_output: Path | str | None = None,
) -> tuple[list[RobotDiffEntry], Path, bool]:
    """Run robotdiff over changed git files, generate artifacts, and optionally comment on PR."""
    _validate_no_control_chars(files, field_name="files")
    safe_branch = _sanitize_branch_name(upload_images_branch)
    cfg_path: Path | None = None
    if config is not None:
        cfg_path = _sanitize_output_path(
            config,
            base_dir=repo_root,
            require_inside_base=False,
            field_name="config",
        )
    cfg = load_config(cfg_path, search_dir=repo_root, stop_at=repo_root)
    event = _load_github_event()
    is_fork = _is_fork_pr(event)
    resolved_base = resolve_base_ref(base_ref, cwd=repo_root)
    globs = _parse_file_patterns(files)
    changes = detect_changed_robot_files(
        resolved_base, head_ref, cwd=repo_root, file_globs=globs or None
    )

    out_dir = _sanitize_output_path(
        output_dir,
        base_dir=repo_root,
        require_inside_base=False,
        field_name="output-dir",
    )
    out_dir.mkdir(parents=True, exist_ok=True)

    sarif_path: Path | None = None
    if sarif_output is not None and str(sarif_output).strip():
        sarif_path = _sanitize_output_path(
            sarif_output,
            base_dir=repo_root,
            require_inside_base=True,
            field_name="sarif-output",
        )

    base_tree = _git_ls_tree(resolved_base, cwd=repo_root) if changes else []
    head_tree = _git_ls_tree(head_ref, cwd=repo_root) if changes else []

    entries: list[RobotDiffEntry] = []
    with tempfile.TemporaryDirectory(prefix="robotdiff-ci-") as tmp_str:
        tmp_root = Path(tmp_str)
        old_dir = tmp_root / "old"
        new_dir = tmp_root / "new"
        old_dir.mkdir()
        new_dir.mkdir()

        for change in changes:
            old_model: RobotModel | None = None
            new_model: RobotModel | None = None

            if change.old_path is not None:
                old_file = _materialize_snapshot(
                    resolved_base,
                    change.old_path,
                    old_dir,
                    repo_root=repo_root,
                    tree_files=base_tree,
                )
                old_model = load_robot(old_file, use_xacro_cli=not is_fork)

            if change.new_path is not None:
                new_file = _materialize_snapshot(
                    head_ref,
                    change.new_path,
                    new_dir,
                    repo_root=repo_root,
                    tree_files=head_tree,
                )
                new_model = load_robot(new_file, use_xacro_cli=not is_fork)

            if old_model is not None and new_model is not None:
                report = evaluate_policy(old_model, new_model, config=cfg)
            elif new_model is not None:
                old_model = RobotModel(name="none", source_format=new_model.source_format)
                report = _build_added_report(new_model)
                report.regressions = validate_model(
                    new_model,
                    kinematics=report.new_kinematics,
                    ignore_links=cfg.checks.ignore_links,
                )
            elif old_model is not None:
                new_model = RobotModel(name="deleted", source_format=old_model.source_format)
                report = _build_deleted_report(old_model)
            else:
                continue

            png_path = out_dir / f"{change.slug}.png"
            svg_path = out_dir / f"{change.slug}.svg"
            render_ghost_diff(old_model, new_model, png_path, report=report, fmt="png")
            render_ghost_diff(old_model, new_model, svg_path, report=report, fmt="svg")

            entries.append(
                RobotDiffEntry(
                    change=change,
                    report=report,
                    png_path=png_path,
                    svg_path=svg_path,
                )
            )

    if sarif_path is not None:
        sarif_doc = build_sarif_document(
            [(e.report, e.change.new_path or e.change.old_path) for e in entries],
            repo_root=repo_root,
        )
        sarif_path.parent.mkdir(parents=True, exist_ok=True)
        sarif_path.write_text(json.dumps(sarif_doc, indent=2) + "\n", encoding="utf-8")

    inline_images_active = False
    comment_path = out_dir / "pr_comment.md"
    comment_md = build_pr_comment_markdown(
        entries,
        base_ref=resolved_base,
        head_ref=head_ref,
        has_inline_images=False,
    )
    comment_path.write_text(comment_md, encoding="utf-8")

    if safe_branch and entries:
        if is_fork:
            typer.echo(
                "Skipping asset-branch push on fork PR (read-only token scope); "
                "using workflow artifacts instead.",
                err=True,
            )
        else:
            _upload_images_to_branch(
                entries,
                branch=safe_branch,
                head_ref=head_ref,
                repo_root=repo_root,
            )
            inline_images_active = True
            comment_md = build_pr_comment_markdown(
                entries,
                base_ref=resolved_base,
                head_ref=head_ref,
                has_inline_images=True,
            )
            comment_path.write_text(comment_md, encoding="utf-8")

    if summary_file := os.environ.get("GITHUB_STEP_SUMMARY"):
        Path(summary_file).write_text(comment_md, encoding="utf-8")

    if comment_on_pr:
        post_or_update_pr_comment(comment_md)

    _ = inline_images_active
    has_errors = any(entry.report.has_errors for entry in entries)
    return entries, comment_path, (fail_on_regression and has_errors)


def _upload_images_to_branch(
    entries: list[RobotDiffEntry],
    *,
    branch: str,
    head_ref: str,
    repo_root: Path,
) -> None:
    repo_slug = _validate_no_control_chars(
        os.environ.get("GITHUB_REPOSITORY", "").strip(), field_name="GITHUB_REPOSITORY"
    )
    server_raw = _validate_github_base_url(
        os.environ.get("GITHUB_SERVER_URL", "https://github.com"),
        field_name="GITHUB_SERVER_URL",
    )
    raw_base = (
        "https://raw.githubusercontent.com"
        if server_raw == "https://github.com"
        else f"{server_raw}/raw"
    )

    head_sha_proc = _run_git(["rev-parse", "--short", head_ref], cwd=repo_root, check=False)
    short_sha = (
        head_sha_proc.stdout.decode("utf-8").strip() if head_sha_proc.returncode == 0 else "head"
    )

    with tempfile.TemporaryDirectory(prefix="robotdiff-idx-") as tmp_idx_dir:
        index_file = str(Path(tmp_idx_dir) / "git-index")
        git_env = {
            "GIT_INDEX_FILE": index_file,
            "GIT_AUTHOR_NAME": os.environ.get("GIT_AUTHOR_NAME", "robotdiff-bot"),
            "GIT_AUTHOR_EMAIL": os.environ.get(
                "GIT_AUTHOR_EMAIL", "robotdiff-bot@users.noreply.github.com"
            ),
            "GIT_COMMITTER_NAME": os.environ.get("GIT_COMMITTER_NAME", "robotdiff-bot"),
            "GIT_COMMITTER_EMAIL": os.environ.get(
                "GIT_COMMITTER_EMAIL", "robotdiff-bot@users.noreply.github.com"
            ),
        }

        parent_sha: str | None = None
        fetch_proc = _run_git(
            ["fetch", "origin", f"refs/heads/{branch}:refs/remotes/origin/{branch}"],
            cwd=repo_root,
            check=False,
        )
        if fetch_proc.returncode == 0:
            rev_proc = _run_git(
                ["rev-parse", f"refs/remotes/origin/{branch}"],
                cwd=repo_root,
                check=False,
            )
            if rev_proc.returncode == 0:
                parent_sha = rev_proc.stdout.decode("utf-8").strip()
                _run_git(["read-tree", parent_sha], cwd=repo_root, env=git_env)

        for entry in entries:
            if entry.png_path is None or not entry.png_path.is_file():
                continue
            rel_asset = f"pr-assets/{short_sha}/{entry.png_path.name}"
            hash_proc = _run_git(
                ["hash-object", "-w", str(entry.png_path)], cwd=repo_root, env=git_env
            )
            blob_sha = hash_proc.stdout.decode("utf-8").strip()
            _run_git(
                ["update-index", "--add", "--cacheinfo", f"100644,{blob_sha},{rel_asset}"],
                cwd=repo_root,
                env=git_env,
            )
            if repo_slug:
                entry.image_url = f"{raw_base}/{repo_slug}/{branch}/{rel_asset}"

        tree_sha = (
            _run_git(["write-tree"], cwd=repo_root, env=git_env).stdout.decode("utf-8").strip()
        )
        commit_args = ["commit-tree", tree_sha, "-m", f"Update robotdiff assets ({short_sha})"]
        if parent_sha:
            commit_args.extend(["-p", parent_sha])
        commit_sha = (
            _run_git(commit_args, cwd=repo_root, env=git_env).stdout.decode("utf-8").strip()
        )
        _run_git(
            ["push", "origin", f"{commit_sha}:refs/heads/{branch}"],
            cwd=repo_root,
            env=git_env,
        )


def build_pr_comment_markdown(
    entries: list[RobotDiffEntry],
    *,
    base_ref: str,
    head_ref: str,
    has_inline_images: bool = False,
) -> str:
    """Build combined sticky PR Markdown comment prefixed with COMMENT_MARKER."""
    lines: list[str] = [COMMENT_MARKER, "## robotdiff PR Summary", ""]

    if not entries:
        lines.append(
            f"No changed URDF, Xacro, or MuJoCo MJCF files detected between "
            f"`{base_ref}` and `{head_ref}`."
        )
        return "\n".join(lines) + "\n"

    lines.append("| Robot | Change | Mass Delta | CoM Shift | Reach Delta | Regressions |")
    lines.append("| :--- | :--- | ---: | ---: | ---: | :--- |")

    for entry in entries:
        rep = entry.report
        status = entry.change.status.upper()
        mass_str = f"{rep.mass_delta_kg:+.3f} kg"
        if rep.mass_delta_pct is not None:
            mass_str += f" ({rep.mass_delta_pct:+.1f}%)"
        reg_str = (
            f"FAIL ({rep.error_count} ERR, {rep.warning_count} WARN)"
            if rep.has_errors
            else (f"WARN ({rep.warning_count})" if rep.warning_count > 0 else "PASS")
        )
        safe_path = _safe_echo_text(entry.change.display_path).replace("`", "'").replace("|", "/")
        lines.append(
            f"| `{safe_path}` | {status} | {mass_str} | "
            f"{rep.com_shift_mm:.2f} mm | {rep.reach_delta_mm:+.2f} mm | {reg_str} |"
        )
    lines.append("")

    run_id = os.environ.get("GITHUB_RUN_ID", "").strip()
    repo_slug = os.environ.get("GITHUB_REPOSITORY", "").strip()
    server_raw = os.environ.get("GITHUB_SERVER_URL", "https://github.com").strip()
    server_url = (
        server_raw.rstrip("/")
        if server_raw.startswith(("https://", "http://localhost", "http://127.0.0.1"))
        else "https://github.com"
    )
    artifact_url = (
        f"{server_url}/{repo_slug}/actions/runs/{run_id}"
        if (run_id and repo_slug and ".." not in repo_slug)
        else ""
    )

    for entry in entries:
        safe_path = _safe_echo_text(entry.change.display_path).replace("`", "'")
        lines.append(f"### `{safe_path}`")
        lines.append("")
        if entry.image_url:
            lines.append(f"![robotdiff 3D ghost diff]({entry.image_url})")
            lines.append("")
        elif entry.png_path is not None and not has_inline_images:
            svg_name = entry.svg_path.name if entry.svg_path else ""
            if artifact_url:
                lines.append(
                    f"3D ghost diff (`{entry.png_path.name}`, `{svg_name}`) "
                    f"available in [workflow artifact `robotdiff-report`]({artifact_url})."
                )
            else:
                lines.append(
                    f"3D ghost diff (`{entry.png_path.name}`, `{svg_name}`) "
                    "uploaded to workflow artifact `robotdiff-report`."
                )
            lines.append("")

        detailed_md = format_markdown(entry.report).splitlines()
        # Drop the redundant top H2 header line since we already emitted H3 for the file path.
        if detailed_md and detailed_md[0].startswith("## robotdiff Report:"):
            detailed_md = detailed_md[1:]
        lines.extend(detailed_md)
        lines.append("")

    return "\n".join(lines).rstrip() + "\n"


def _load_github_event() -> dict[str, Any]:
    event_path = os.environ.get("GITHUB_EVENT_PATH")
    if not event_path:
        return {}
    p = Path(event_path)
    if not p.is_file():
        return {}
    try:
        loaded = json.loads(p.read_text(encoding="utf-8"))
        return loaded if isinstance(loaded, dict) else {}
    except (OSError, json.JSONDecodeError):
        return {}


def _extract_pr_number(event: dict[str, Any]) -> int | None:
    pr = event.get("pull_request")
    if isinstance(pr, dict) and isinstance(pr.get("number"), int):
        return int(pr["number"])
    num = event.get("number")
    if isinstance(num, int):
        return int(num)
    return None


def _github_api_request(
    method: str,
    url: str,
    *,
    token: str,
    payload: dict[str, Any] | None = None,
) -> Any:
    data = json.dumps(payload).encode("utf-8") if payload is not None else None
    headers = {
        "Authorization": f"Bearer {token}",
        "Accept": "application/vnd.github+json",
        "X-GitHub-Api-Version": "2022-11-28",
        "User-Agent": "robotdiff-ci",
    }
    if data is not None:
        headers["Content-Type"] = "application/json"

    req = urllib.request.Request(url, data=data, headers=headers, method=method)
    with urllib.request.urlopen(req, timeout=30) as resp:
        body = resp.read().decode("utf-8")
        return json.loads(body) if body else None


def post_or_update_pr_comment(comment_body: str) -> bool:
    """Create or update the single sticky robotdiff PR comment. Returns True if posted."""
    token = os.environ.get("GITHUB_TOKEN", "").strip()
    repo = _validate_no_control_chars(
        os.environ.get("GITHUB_REPOSITORY", "").strip(), field_name="GITHUB_REPOSITORY"
    )
    event = _load_github_event()
    pr_number = _extract_pr_number(event)
    if not (token and repo and pr_number):
        return False
    if ".." in repo or not _SAFE_BRANCH_RE.match(repo) or "/" not in repo:
        raise RobotDiffError(f"Unsafe GITHUB_REPOSITORY value: '{repo}'")

    api_base = _validate_github_base_url(
        os.environ.get("GITHUB_API_URL", "https://api.github.com"),
        field_name="GITHUB_API_URL",
    )
    list_url = f"{api_base}/repos/{repo}/issues/{pr_number}/comments?per_page=100"

    existing_id: int | None = None
    try:
        comments = _github_api_request("GET", list_url, token=token)
        if isinstance(comments, list):
            for item in comments:
                if isinstance(item, dict) and COMMENT_MARKER in str(item.get("body", "")):
                    cid = item.get("id")
                    if isinstance(cid, int):
                        existing_id = cid
                        break
    except urllib.error.HTTPError:
        existing_id = None

    try:
        if existing_id is not None:
            patch_url = f"{api_base}/repos/{repo}/issues/comments/{existing_id}"
            _github_api_request("PATCH", patch_url, token=token, payload={"body": comment_body})
        else:
            post_url = f"{api_base}/repos/{repo}/issues/{pr_number}/comments"
            _github_api_request("POST", post_url, token=token, payload={"body": comment_body})
    except urllib.error.HTTPError as exc:
        if _is_fork_pr(event) and exc.code in (401, 403, 404):
            typer.echo(
                f"Skipping PR comment update on fork PR (GitHub API HTTP {exc.code}).",
                err=True,
            )
            return False
        raise
    return True


@app.command()
def main(
    base_ref: Annotated[
        str | None,
        typer.Option("--base-ref", help="Base git ref/SHA for comparison."),
    ] = None,
    head_ref: Annotated[
        str,
        typer.Option("--head-ref", help="Head git ref/SHA for comparison."),
    ] = "HEAD",
    files: Annotated[
        str,
        typer.Option("--files", help="Optional space/comma-separated file globs to filter."),
    ] = "",
    output_dir: Annotated[
        Path,
        typer.Option("--output-dir", help="Directory for rendered PNG/SVG/Markdown artifacts."),
    ] = Path(".robotdiff-out"),
    config: Annotated[
        Path | None,
        typer.Option(
            "--config",
            help="Optional path to .robotdiff.yml policy configuration.",
        ),
    ] = None,
    fail_on_regression: Annotated[
        bool,
        typer.Option(
            "--fail-on-regression",
            help="Exit 1 if any Severity.ERROR regression exists.",
        ),
    ] = False,
    comment_on_pr: Annotated[
        bool,
        typer.Option(
            "--comment-on-pr/--no-comment-on-pr",
            help="Post or update sticky PR comment via GitHub REST API.",
        ),
    ] = False,
    upload_images_branch: Annotated[
        str,
        typer.Option(
            "--upload-images-branch",
            help="Optional branch name to commit rendered PNGs for inline PR images.",
        ),
    ] = "",
    sarif_output: Annotated[
        Path | None,
        typer.Option(
            "--sarif-output",
            help="Optional workspace-relative path to write a combined SARIF 2.1.0 file.",
        ),
    ] = None,
) -> None:
    """Run robotdiff CI across changed robot files in git."""
    try:
        _, comment_path, should_fail = run_ci(
            repo_root=Path.cwd(),
            base_ref=base_ref,
            head_ref=head_ref,
            files=files,
            output_dir=output_dir,
            config=config,
            fail_on_regression=fail_on_regression,
            comment_on_pr=comment_on_pr,
            upload_images_branch=upload_images_branch,
            sarif_output=sarif_output,
        )
    except RobotDiffError as exc:
        typer.echo(_safe_echo_text(f"Error: {exc}"), err=True)
        raise typer.Exit(code=2) from exc

    typer.echo(_safe_echo_text(f"Wrote CI diff summary to {comment_path}"))
    if should_fail:
        raise typer.Exit(code=1)


if __name__ == "__main__":
    app()
