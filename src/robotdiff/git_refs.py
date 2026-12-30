"""Git rev-spec (`ref:path`) resolution and snapshot materialization helpers."""

from __future__ import annotations

import os
import posixpath
import re
import subprocess
import tempfile
from contextlib import ExitStack
from pathlib import Path, PurePosixPath

from robotdiff.exceptions import RobotDiffError
from robotdiff.parsers._xml_utils import resolve_file_uri

ASSET_EXTENSIONS = {
    ".stl",
    ".obj",
    ".dae",
    ".ply",
    ".glb",
    ".gltf",
    ".xacro",
    ".urdf",
    ".sdf",
    ".xml",
    ".mjcf",
    ".usda",
    ".usd",
    ".usdc",
    ".srdf",
}
_URI_PATTERN = re.compile(
    r"""(?:(?:filename|file|meshdir)\s*=\s*["']([^"']+)["']|<uri>\s*([^<]+?)\s*</uri>|@([^@\n]+)@)"""
)
_WIN_DRIVE_RE = re.compile(r"^[A-Za-z]:(?:[/\\]|$)")


def run_git(
    args: list[str],
    *,
    cwd: Path,
    env: dict[str, str] | None = None,
    check: bool = True,
) -> subprocess.CompletedProcess[bytes]:
    """Run a git command in cwd capturing stdout/stderr."""
    run_env = os.environ.copy()
    if env:
        run_env.update(env)
    return subprocess.run(
        ["git", *args],
        cwd=str(cwd),
        env=run_env,
        capture_output=True,
        check=check,
    )


def git_repo_root(cwd: Path) -> Path | None:
    """Return the enclosing git worktree top-level directory, or None."""
    target = cwd if cwd.is_dir() else cwd.parent
    if not target.exists():
        return None
    proc = run_git(["rev-parse", "--show-toplevel"], cwd=target, check=False)
    if proc.returncode != 0:
        return None
    out = proc.stdout.decode("utf-8", errors="replace").strip()
    return Path(out) if out else None


def git_ref_exists(ref: str, *, cwd: Path) -> bool:
    """Return True if ref resolves to a valid git object."""
    proc = run_git(["rev-parse", "--verify", "--quiet", ref], cwd=cwd, check=False)
    return proc.returncode == 0


def git_show_bytes(ref: str, rel_path: str, *, cwd: Path) -> bytes | None:
    """Read raw blob bytes at `<ref>:<rel_path>` or return None if absent."""
    proc = run_git(["show", f"{ref}:{rel_path}"], cwd=cwd, check=False)
    if proc.returncode != 0:
        return None
    return proc.stdout


def git_ls_tree(ref: str, *, cwd: Path) -> list[str]:
    """List all blob paths tracked at git ref."""
    proc = run_git(["ls-tree", "-r", "--name-only", "-z", ref], cwd=cwd, check=False)
    if proc.returncode != 0:
        return []
    return [tok.decode("utf-8", errors="replace") for tok in proc.stdout.split(b"\x00") if tok]


def _safe_dest_path(dest_dir: Path, rel_path: str) -> Path:
    clean = rel_path.replace("\\", "/").lstrip("/")
    posix = PurePosixPath(clean)
    if not clean or ".." in posix.parts:
        raise RobotDiffError(f"Unsafe repository path in snapshot: '{rel_path}'")
    dest_root = dest_dir.resolve()
    target = (dest_root / posix).resolve()
    if not target.is_relative_to(dest_root):
        raise RobotDiffError(f"Repository path escapes extraction directory: '{rel_path}'")
    return target


def materialize_snapshot(
    ref: str,
    robot_rel_path: str,
    dest_dir: Path,
    *,
    repo_root: Path,
    tree_files: list[str] | None = None,
) -> Path:
    """Extract target robot file and sibling/referenced assets from a git ref into dest_dir."""
    target_out = _safe_dest_path(dest_dir, robot_rel_path)
    raw = git_show_bytes(ref, robot_rel_path, cwd=repo_root)
    if raw is None:
        raise FileNotFoundError(f"Could not read '{robot_rel_path}' from git ref '{ref}'")

    target_out.parent.mkdir(parents=True, exist_ok=True)
    target_out.write_bytes(raw)

    if tree_files is None:
        tree_files = git_ls_tree(ref, cwd=repo_root)

    robot_posix = PurePosixPath(robot_rel_path)
    scope_dir = robot_posix.parent.parent if len(robot_posix.parts) >= 2 else robot_posix.parent
    scope_prefix = "" if str(scope_dir) == "." else f"{scope_dir.as_posix()}/"

    text = raw.decode("utf-8", errors="ignore")
    referenced_names: set[str] = set()
    for match in _URI_PATTERN.finditer(text):
        uri = (match.group(1) or match.group(2) or match.group(3) or "").strip()
        if uri.startswith(("package://", "model://")):
            uri = uri.split("://", 1)[1]
        if uri:
            referenced_names.add(PurePosixPath(uri).name)
            referenced_names.add(uri.lstrip("./"))

    for tree_path in tree_files:
        if tree_path == robot_rel_path:
            continue
        p = PurePosixPath(tree_path)
        if ".." in p.parts:
            continue
        in_scope = (not scope_prefix or tree_path.startswith(scope_prefix)) and (
            p.suffix.lower() in ASSET_EXTENSIONS or p.name in {"package.xml", "model.config"}
        )
        is_referenced = p.name in referenced_names or any(
            tree_path.endswith(ref_item) for ref_item in referenced_names if ref_item
        )
        if not (in_scope or is_referenced):
            continue
        blob = git_show_bytes(ref, tree_path, cwd=repo_root)
        if blob is not None:
            out_file = _safe_dest_path(dest_dir, tree_path)
            out_file.parent.mkdir(parents=True, exist_ok=True)
            out_file.write_bytes(blob)

    return target_out


def is_windows_drive_path(raw: str) -> bool:
    """Return True if raw looks like a Windows drive-letter path (e.g. C:\\foo or C:/foo)."""
    return bool(_WIN_DRIVE_RE.match(raw))


def resolve_robot_input(
    spec: str | Path,
    *,
    cwd: Path | None = None,
    stack: ExitStack,
) -> tuple[Path, str]:
    """Resolve a local path, file:// URL, or git `ref:path` spec into a readable local Path.

    Git snapshots are extracted into temporary directories registered on `stack`.
    """
    base_cwd = cwd or Path.cwd()
    raw = str(spec)

    if raw.startswith("file://"):
        return resolve_file_uri(raw, base_dir=None), raw

    local_candidate = Path(raw)
    resolved_local = (
        local_candidate if local_candidate.is_absolute() else (base_cwd / local_candidate)
    )
    if resolved_local.exists():
        return resolved_local, raw

    if (
        is_windows_drive_path(raw)
        or bool(local_candidate.drive)
        or ":" not in raw
        or raw.startswith("/")
    ):
        return resolved_local, raw

    ref, rel_raw = raw.split(":", 1)
    if not ref or not rel_raw:
        return resolved_local, raw

    repo_root = git_repo_root(base_cwd)
    if repo_root is None:
        return resolved_local, raw
    if not git_ref_exists(ref, cwd=repo_root):
        raise RobotDiffError(
            f"Path '{raw}' does not exist locally and git ref '{ref}' could not be resolved"
        )

    rel_norm = posixpath.normpath(rel_raw.replace("\\", "/")).lstrip("./")
    candidates: list[str] = []
    try:
        cwd_rel = base_cwd.resolve().relative_to(repo_root.resolve()).as_posix()
    except ValueError:
        cwd_rel = ""
    if cwd_rel and cwd_rel != ".":
        combined = posixpath.normpath(f"{cwd_rel}/{rel_norm}")
        if not combined.startswith("../"):
            candidates.append(combined)
    if rel_norm not in candidates:
        candidates.append(rel_norm)

    tree_files = git_ls_tree(ref, cwd=repo_root)
    tree_set = set(tree_files)
    chosen = next((cand for cand in candidates if cand in tree_set), None)
    if chosen is None:
        raise RobotDiffError(f"Path '{rel_raw}' not found in git ref '{ref}'")

    tmp_dir = Path(stack.enter_context(tempfile.TemporaryDirectory(prefix="robotdiff-git-")))
    extracted = materialize_snapshot(
        ref,
        chosen,
        tmp_dir,
        repo_root=repo_root,
        tree_files=tree_files,
    )
    return extracted, raw
