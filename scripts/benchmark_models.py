"""Run a pinned external-model manifest without changing upstream model files.

Usage: uv run python scripts/benchmark_models.py manifest.json results.json
Manifest entries: {repository, commit, license, model, category}.
"""

from __future__ import annotations

import json
import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path, PurePosixPath


def _apply_worker_memory_limit(memory_mib: int | None, resource_mod: object | None) -> str:
    if memory_mib is None:
        return "unbounded"
    if resource_mod is None:
        return f"unsupported_platform:{sys.platform}"
    ceiling = memory_mib * 1024 * 1024
    if sys.platform == "darwin":
        if hasattr(resource_mod, "RLIMIT_DATA"):
            resource_mod.setrlimit(resource_mod.RLIMIT_DATA, (ceiling, ceiling))
            return "rlimit_data_darwin"
        return "unsupported_platform:darwin"
    if hasattr(resource_mod, "RLIMIT_AS"):
        resource_mod.setrlimit(resource_mod.RLIMIT_AS, (ceiling, ceiling))
        return "rlimit_as_posix"
    return f"unsupported_platform:{sys.platform}"


def _read_peak_rss_kib(resource_mod: object | None) -> int | None:
    if resource_mod is None:
        return None
    raw = int(resource_mod.getrusage(resource_mod.RUSAGE_SELF).ru_maxrss)
    # Linux reports KiB while macOS/BSD report bytes.
    return (raw // 1024) if sys.platform == "darwin" else raw


def _worker(
    model_path: Path, render_path: Path, xacro_args: dict[str, str] | None = None
) -> dict[str, object]:
    try:
        import resource
    except ImportError:
        resource = None

    memory_mib = _positive_env_int("ROBOTDIFF_BENCHMARK_MEMORY_MIB", default=None)
    memory_limit_mode = _apply_worker_memory_limit(memory_mib, resource)

    from robotdiff.diff_engine import audit_model
    from robotdiff.parsers.loader import load_robot
    from robotdiff.renderer import render_ghost_diff

    started = time.perf_counter()
    result: dict[str, object] = {
        "parse_success": False,
        "render_success": False,
        "platform": sys.platform,
        "memory_limit_mode": memory_limit_mode,
    }
    try:
        model = load_robot(model_path, xacro_args=xacro_args)
        result["parse_success"] = True
        result["format"] = str(model.source_format)
        result["links"] = len(model.links)
        result["joints"] = len(model.joints)
        result["warnings"] = [str(w) for w in model.warnings]
        if not model.links:
            raise ValueError("No robot links; this file is not a standalone model")
        report = audit_model(model)
        result["errors"] = [r.message for r in report.regressions if str(r.severity) == "error"]
        result["numerical_results"] = {
            "total_mass_kg": report.kinematics.total_mass_kg,
            "com_world_m": report.kinematics.com_world_m.tolist(),
        }
        result["peak_rss_after_audit_kib_linux"] = _read_peak_rss_kib(resource)
        try:
            render_ghost_diff(model, model, render_path, report=report, fmt="png")
            result["render_success"] = render_path.is_file() and render_path.stat().st_size > 0
        except Exception as exc:
            result["render_error"] = f"{type(exc).__name__}: {exc}"
    except Exception as exc:
        result["parse_success"] = False
        result["error"] = f"{type(exc).__name__}: {exc}"
    result["execution_seconds"] = round(time.perf_counter() - started, 4)
    result["peak_rss_kib_linux"] = _read_peak_rss_kib(resource)
    return result


def _positive_env_int(name: str, *, default: int | None) -> int | None:
    raw = os.environ.get(name)
    if raw is None:
        return default
    try:
        value = int(raw)
    except ValueError as exc:
        raise ValueError(f"{name} must be a positive integer") from exc
    if value <= 0:
        raise ValueError(f"{name} must be a positive integer")
    return value


def _worker_environment(root: Path, item: dict[str, object]) -> dict[str, str]:
    env = os.environ.copy()
    root_resolved = root.resolve()
    package_map: dict[str, str] = {}
    for package, raw_path in dict(item.get("package_map", {})).items():
        rel = PurePosixPath(str(raw_path))
        if rel.is_absolute() or ".." in rel.parts:
            raise ValueError(f"Unsafe package_map target for {package!r}")
        target = (root_resolved / str(rel)).resolve()
        if not target.is_relative_to(root_resolved) or not target.is_dir():
            raise ValueError(f"Unresolved package_map target for {package!r}")
        package_map[str(package)] = str(target)
    if package_map:
        env["ROBOTDIFF_PACKAGE_MAP"] = json.dumps(package_map)
    return env


def _download(repository: str, commit: str, cache: Path, model_dirs: set[str]) -> Path:
    owner_repo = repository.removeprefix("https://github.com/").removesuffix(".git").strip("/")
    if len(owner_repo.split("/")) != 2 or not all(c in "0123456789abcdef" for c in commit):
        raise ValueError("Expected a GitHub owner/repo and a pinned commit SHA")
    destination = cache / f"{owner_repo.replace('/', '_')}-{commit}"
    if destination.is_dir():
        return destination
    if not model_dirs or any(".." in PurePosixPath(d).parts for d in model_dirs):
        raise ValueError("No safe model directories supplied")
    with tempfile.TemporaryDirectory(dir=cache, prefix="checkout-") as temp:
        worktree = Path(temp)

        def git(*args: str) -> None:
            proc = subprocess.run(
                ["git", "-C", str(worktree), *args],
                capture_output=True,
                text=True,
                timeout=240,
                check=False,
            )
            if proc.returncode:
                raise RuntimeError(f"git {' '.join(args[:2])} failed: {proc.stderr[-500:]}")

        git("init", "-q")
        git("remote", "add", "origin", repository)
        git("fetch", "--depth", "1", "--filter=blob:none", "origin", commit)
        git("sparse-checkout", "init", "--no-cone")
        git("sparse-checkout", "set", "--no-cone", *(f"{d}/" for d in sorted(model_dirs)))
        git("checkout", "--detach", "FETCH_HEAD")
        worktree.rename(destination)
    return destination


def run(manifest_path: Path, output_path: Path) -> None:
    timeout_seconds = _positive_env_int("ROBOTDIFF_BENCHMARK_TIMEOUT_SECONDS", default=120)
    _positive_env_int("ROBOTDIFF_BENCHMARK_MEMORY_MIB", default=None)
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    cache = output_path.parent / ".model-cache"
    cache.mkdir(parents=True, exist_ok=True)
    rows: list[dict[str, object]] = (
        json.loads(output_path.read_text(encoding="utf-8")) if output_path.exists() else []
    )
    completed = {(row["repository"], row["commit"], row["model"]) for row in rows}
    failed_repos: dict[tuple[str, str], str] = {}
    repo_dirs: dict[tuple[str, str], set[str]] = {}
    for item in manifest:
        key = (item["repository"], item["commit"])
        repo_dirs.setdefault(key, set()).add(str(PurePosixPath(item["model"]).parent))
        for asset_dir in item.get("asset_dirs", []):
            repo_dirs[key].add(str(PurePosixPath(asset_dir)))
    for index, item in enumerate(manifest, start=1):
        key = (item["repository"], item["commit"], item["model"])
        if key in completed:
            continue
        row = dict(item)
        try:
            repo_key = (item["repository"], item["commit"])
            if repo_key in failed_repos:
                raise ValueError(failed_repos[repo_key])
            try:
                root = _download(item["repository"], item["commit"], cache, repo_dirs[repo_key])
            except Exception as exc:
                failed_repos[repo_key] = f"Source download failed: {type(exc).__name__}: {exc}"
                raise
            model = root / item["model"]
            if not model.is_file():
                raise FileNotFoundError(str(model))
            with tempfile.TemporaryDirectory() as temp:
                xacro_args = {
                    key: value.replace("{repo_root}", str(root.resolve()))
                    for key, value in item.get("xacro_args", {}).items()
                }
                process = subprocess.run(
                    [
                        sys.executable,
                        __file__,
                        "--worker",
                        str(model),
                        str(Path(temp) / "render.png"),
                        json.dumps(xacro_args),
                    ],
                    capture_output=True,
                    text=True,
                    timeout=timeout_seconds,
                    check=False,
                    env=_worker_environment(root, item),
                )
            if process.returncode:
                row.update({"parse_success": False, "error": process.stderr[-1000:]})
            else:
                row.update(json.loads(process.stdout))
        except Exception as exc:
            row.update({"parse_success": False, "error": f"{type(exc).__name__}: {exc}"})
        rows.append(row)
        output_path.write_text(json.dumps(rows, indent=2) + "\n", encoding="utf-8")
        print(f"{index}/{len(manifest)} {item['model']}: {row['parse_success']}", flush=True)


if __name__ == "__main__":
    if len(sys.argv) in (4, 5) and sys.argv[1] == "--worker":
        xacro_args = json.loads(sys.argv[4]) if len(sys.argv) == 5 else None
        print(json.dumps(_worker(Path(sys.argv[2]), Path(sys.argv[3]), xacro_args)))
    elif len(sys.argv) == 3:
        run(Path(sys.argv[1]), Path(sys.argv[2]))
    else:
        raise SystemExit("Usage: benchmark_models.py manifest.json results.json")
