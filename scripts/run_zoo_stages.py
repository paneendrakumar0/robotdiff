"""Run incremental RobotDiff Model Zoo benchmark stages in batches of 50.

Batches shared sparse git checkouts per pinned repository+revision and executes
isolated validator workers in parallel while measuring exact POSIX per-worker
peak RSS (ru_maxrss), cache size, timings, and genuine compatibility outcomes.
"""

from __future__ import annotations

import argparse
import atexit
import json
import os
import shutil
import subprocess
import sys
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor, as_completed
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, TextIO

from robotdiff.zoo.cache import CachedModel, ModelCache, _sparse_patterns, get_cache_dir
from robotdiff.zoo.registry import load_registry, save_registry
from robotdiff.zoo.schema import (
    ModelRegistry,
    ModelRepresentation,
    RepresentationValidation,
    ValidationStatus,
    ZooModelEntry,
)


def _prefetch_git_slot(
    cache: ModelCache,
    *,
    repository: str,
    revision: str,
    slot_root: Path,
    patterns: list[str],
) -> None:
    cache._validate_remote_url(repository)
    if slot_root.is_dir() and (slot_root / ".git").exists():
        head = cache._run_git(slot_root, "rev-parse", "HEAD")
        if head != revision:
            raise RuntimeError(f"HEAD mismatch {head} != {revision}")
        existing_raw = cache._run_git(slot_root, "sparse-checkout", "list")
        existing = {line.strip() for line in existing_raw.splitlines() if line.strip()}
        missing = [p for p in patterns if p not in existing]
        if missing:
            cache._run_git(slot_root, "sparse-checkout", "add", *missing)
            cache._run_git(slot_root, "checkout", "--detach", revision)
        return

    slot_root.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=slot_root.parent, prefix=".tmp-git-") as tmp:
        worktree = Path(tmp)
        cache._run_git(worktree, "init", "-q")
        cache._run_git(worktree, "remote", "add", "origin", repository)
        cache._run_git(
            worktree, "fetch", "--depth", "1", "--filter=blob:none", "origin", revision
        )
        cache._run_git(worktree, "sparse-checkout", "init", "--no-cone")
        cache._run_git(worktree, "sparse-checkout", "set", "--no-cone", *patterns)
        cache._run_git(worktree, "checkout", "--detach", "FETCH_HEAD")
        head = cache._run_git(worktree, "rev-parse", "HEAD")
        if head != revision:
            raise RuntimeError(f"Checked-out commit {head} != pinned {revision}")
        if slot_root.exists():
            shutil.rmtree(slot_root, ignore_errors=True)
        worktree.replace(slot_root)


def _prefetch_stage_sources(
    entries: list[ZooModelEntry],
    *,
    cache: ModelCache,
    all_formats: bool,
    fetch_workers: int,
    skip_completed: bool = False,
    skip_rep_ids: set[str] | None = None,
    fetch_timeout_seconds: int = 600,
) -> dict[str, str]:
    fetch_cache = ModelCache(
        cache_dir=cache.root,
        max_cache_mb=cache.max_cache_bytes // (1024 * 1024),
        timeout_seconds=fetch_timeout_seconds,
    )
    fetch_cache._ensure_layout()
    git_groups: dict[str, tuple[str, str, Path, set[str]]] = {}
    other_reps: dict[str, tuple[ZooModelEntry, ModelRepresentation]] = {}
    fetch_errors: dict[str, str] = {}

    for entry in entries:
        reps = entry.representations if all_formats else [entry.get_representation()]
        for rep in reps:
            if not rep.auto_download_allowed:
                fetch_errors[rep.id] = "Restricted asset: explicit authorization required"
                continue
            if (skip_rep_ids and rep.id in skip_rep_ids) or (
                skip_completed and _has_completed_evidence(rep)
            ):
                continue
            slot_key, slot_root = fetch_cache._slot_dir_and_key(rep)
            if rep.source_type == "git":
                grp = git_groups.get(slot_key)
                pats = set(_sparse_patterns(rep))
                if grp is None:
                    git_groups[slot_key] = (rep.repository, rep.revision, slot_root, pats)
                else:
                    grp[3].update(pats)
            else:
                other_reps.setdefault(slot_key, (entry, rep))

    def _do_git(item: tuple[str, tuple[str, str, Path, set[str]]]) -> tuple[str, str | None]:
        key, (repo, rev, root, pats) = item
        try:
            _prefetch_git_slot(
                fetch_cache,
                repository=repo,
                revision=rev,
                slot_root=root,
                patterns=sorted(pats),
            )
            return key, None
        except Exception as exc:
            return key, f"{type(exc).__name__}: {exc}"

    def _do_other(
        item: tuple[str, tuple[ZooModelEntry, ModelRepresentation]],
    ) -> tuple[str, str | None]:
        key, (_entry, rep) = item
        _, root = fetch_cache._slot_dir_and_key(rep)
        last_exc: Exception | None = None
        for attempt in range(2):
            try:
                if rep.source_type == "fuel":
                    fetch_cache._fetch_fuel(rep, root)
                elif rep.source_type == "http":
                    fetch_cache._fetch_http_file(rep, root)
                return key, None
            except Exception as exc:
                last_exc = exc
                if attempt == 0:
                    time.sleep(2.0)
        return key, f"{type(last_exc).__name__}: {last_exc}"

    with ThreadPoolExecutor(max_workers=fetch_workers) as pool:
        futs = [pool.submit(_do_git, kv) for kv in git_groups.items()]
        futs.extend(pool.submit(_do_other, kv) for kv in other_reps.items())
        for fut in as_completed(futs):
            key, err = fut.result()
            if err is not None:
                fetch_errors[key] = err

    return fetch_errors


def _has_completed_evidence(rep: ModelRepresentation) -> bool:
    """Allow reuse only when a prior result has a pinned entry checksum."""
    return (
        rep.validation.status != ValidationStatus.NOT_RUN
        and rep.integrity is not None
        and rep.integrity.entry_sha256 is not None
    )


def _run_worker(
    cached: CachedModel,
    *,
    render_enabled: bool,
    timeout_seconds: int,
    memory_mib: int | None,
) -> tuple[RepresentationValidation, int | None]:
    now_iso = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    payload = {
        "model_id": cached.model_id,
        "representation_id": cached.representation_id,
        "format": cached.format,
        "checkout_root": str(cached.checkout_root),
        "entry_path": str(cached.entry_path),
        "entry_sha256": cached.entry_sha256,
        "verified_bytes": cached.verified_bytes,
        "archive_sha256": cached.archive_sha256,
        "xacro_args": cached.xacro_args,
        "package_roots": [str(p) for p in cached.package_roots],
        "package_map": {k: str(v) for k, v in cached.package_map.items()},
        "redistribution_allowed": cached.redistribution_allowed,
        "license_blocker": cached.license_blocker,
        "render_enabled": render_enabled,
        "memory_mib": memory_mib,
    }

    peak_rss_kib: int | None = None
    with (
        tempfile.TemporaryFile(mode="w+") as stdout_f,
        tempfile.TemporaryFile(mode="w+") as stderr_f,
    ):
        proc = subprocess.Popen(
            [sys.executable, "-m", "robotdiff.zoo.validator", "--worker"],
            stdin=subprocess.PIPE,
            stdout=stdout_f,
            stderr=stderr_f,
            text=True,
        )
        assert proc.stdin is not None
        proc.stdin.write(json.dumps(payload))
        proc.stdin.close()

        deadline = time.monotonic() + timeout_seconds
        rusage = None
        if hasattr(os, "wait4"):
            while True:
                pid, wait_status, ru = os.wait4(proc.pid, os.WNOHANG)
                if pid == proc.pid:
                    rusage = ru
                    proc.returncode = os.waitstatus_to_exitcode(wait_status)
                    break
                if time.monotonic() >= deadline:
                    proc.kill()
                    os.wait4(proc.pid, 0)
                    return (
                        RepresentationValidation(
                            status=ValidationStatus.UNRESOLVED,
                            reason=f"Worker timed out after {timeout_seconds}s",
                            tested_at=now_iso,
                        ),
                        None,
                    )
                time.sleep(0.01)
            if rusage is not None and sys.platform.startswith("linux"):
                peak_rss_kib = int(rusage.ru_maxrss)
            elif rusage is not None and sys.platform == "darwin":
                peak_rss_kib = int(rusage.ru_maxrss // 1024)
        else:
            try:
                proc.wait(timeout=timeout_seconds)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
                return (
                    RepresentationValidation(
                        status=ValidationStatus.UNRESOLVED,
                        reason=f"Worker timed out after {timeout_seconds}s",
                        tested_at=now_iso,
                    ),
                    None,
                )

        stdout_f.seek(0)
        stderr_f.seek(0)
        stdout_text = stdout_f.read()
        stderr_text = stderr_f.read()

    if proc.returncode != 0:
        tail = (stderr_text or stdout_text or f"exit code {proc.returncode}")[-500:].strip()
        return (
            RepresentationValidation(
                status=ValidationStatus.UPSTREAM_INVALID,
                reason=f"Validation worker error: {tail}",
                tested_at=now_iso,
            ),
            peak_rss_kib,
        )

    try:
        out_dict = json.loads(stdout_text)
    except json.JSONDecodeError as exc:
        return (
            RepresentationValidation(
                status=ValidationStatus.UPSTREAM_INVALID,
                reason=f"Invalid worker JSON output: {exc}",
                tested_at=now_iso,
            ),
            peak_rss_kib,
        )

    return RepresentationValidation.from_dict(out_dict), peak_rss_kib


def run_stage(
    reg: ModelRegistry,
    *,
    stage_limit: int,
    cache: ModelCache,
    offline: bool,
    all_formats: bool,
    render_enabled: bool,
    timeout_seconds: int,
    memory_mib: int | None,
    workers: int,
    fetch_workers: int,
    skip_completed: bool,
    session_evals: dict[
        str, tuple[RepresentationValidation, int | None, str | None, str | None, int | None]
    ]
    | None = None,
) -> tuple[dict[str, Any], list[dict[str, Any]]]:
    entries = reg.models[:stage_limit]
    started = time.monotonic()
    now_iso = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    skip_rep_ids = set(session_evals.keys()) if session_evals else None

    bounded_online = not offline and cache.max_cache_bytes > 0
    if not offline and not bounded_online:
        print(f"[stage {stage_limit}] Prefetching repositories...", flush=True)
        fetch_errors = _prefetch_stage_sources(
            entries,
            cache=cache,
            all_formats=all_formats,
            fetch_workers=fetch_workers,
            skip_completed=skip_completed,
            skip_rep_ids=skip_rep_ids,
        )
        if fetch_errors:
            print(f"[stage {stage_limit}] Prefetch errors: {len(fetch_errors)}", flush=True)
    else:
        fetch_errors = {}

    tasks: list[tuple[ZooModelEntry, ModelRepresentation, CachedModel | None, str | None]] = []
    online_results: dict[int, tuple[RepresentationValidation, int | None]] = {}
    cached_index_updates: list[
        tuple[str, Path, ZooModelEntry, ModelRepresentation, CachedModel]
    ] = []

    for entry in entries:
        reps = entry.representations if all_formats else [entry.get_representation()]
        for rep in reps:
            if (session_evals is not None and rep.id in session_evals) or (
                skip_completed and _has_completed_evidence(rep)
            ):
                tasks.append((entry, rep, None, None))
                continue

            slot_key, slot_root = cache._slot_dir_and_key(rep)
            if slot_key in fetch_errors:
                tasks.append((entry, rep, None, fetch_errors[slot_key]))
                continue

            try:
                cached = cache.fetch(
                    entry, rep, offline=not bounded_online, verify_integrity=True
                )
                if bounded_online:
                    online_results[len(tasks)] = _run_worker(
                        cached,
                        render_enabled=render_enabled,
                        timeout_seconds=timeout_seconds,
                        memory_mib=memory_mib,
                    )
                else:
                    cached_index_updates.append((slot_key, slot_root, entry, rep, cached))
                tasks.append((entry, rep, cached, None))
            except Exception as exc:
                tasks.append((entry, rep, None, f"{type(exc).__name__}: {exc}"))

    for slot_key, slot_root, entry, rep, cached in cached_index_updates:
        cache._record_slot_metadata(
            slot_key=slot_key,
            slot_root=slot_root,
            entry=entry,
            rep=rep,
            entry_sha256=cached.entry_sha256,
            archive_sha256=cached.archive_sha256,
        )

    eval_indices = [
        i for i, (_, _, c, err) in enumerate(tasks)
        if c is not None and err is None and i not in online_results
    ]
    worker_results: dict[int, tuple[RepresentationValidation, int | None]] = dict(
        online_results
    )
    with ThreadPoolExecutor(max_workers=workers) as pool:
        fut_map = {
            pool.submit(
                _run_worker,
                tasks[i][2],  # type: ignore[arg-type]
                render_enabled=render_enabled,
                timeout_seconds=timeout_seconds,
                memory_mib=memory_mib,
            ): i
            for i in eval_indices
        }
        for completed, fut in enumerate(as_completed(fut_map), start=1):
            i = fut_map[fut]
            worker_results[i] = fut.result()
            if completed % 50 == 0 or completed == len(eval_indices):
                print(
                    f"[stage {stage_limit}] Evaluated {completed}/{len(eval_indices)} reps",
                    flush=True,
                )

    rep_rows: list[dict[str, Any]] = []
    downloaded = 0
    parsed = 0
    reused_prior = 0
    rep_status_counts: dict[str, int] = {str(s): 0 for s in ValidationStatus}
    peak_rss_list: list[tuple[int, str]] = []

    for i, (entry, rep, cached, err) in enumerate(tasks):
        rss_kib: int | None = None
        if cached is None and err is None:
            reused_prior += 1
            if session_evals is not None and rep.id in session_evals:
                val, rss_kib, entry_sha, arch_sha, ver_bytes = session_evals[rep.id]
                rep.validation = val
                if rep.integrity is not None and entry_sha is not None:
                    rep.integrity.entry_sha256 = entry_sha
                    rep.integrity.verified_bytes = ver_bytes
                    if arch_sha:
                        rep.integrity.archive_sha256 = arch_sha
                if entry_sha is not None:
                    downloaded += 1
            else:
                val = rep.validation
                downloaded += 1
            if val.checks.parse == "passed":
                parsed += 1
        elif err is not None:
            val = RepresentationValidation(
                status=ValidationStatus.UNRESOLVED,
                reason=err,
                tested_at=now_iso,
            )
            rep.validation = val
            if session_evals is not None:
                session_evals[rep.id] = (val, None, None, None, None)
        else:
            assert cached is not None
            downloaded += 1
            assert rep.integrity is not None
            rep.integrity.entry_sha256 = cached.entry_sha256
            rep.integrity.verified_bytes = cached.verified_bytes
            if cached.archive_sha256:
                rep.integrity.archive_sha256 = cached.archive_sha256
            val, rss_kib = worker_results[i]
            if val.checks.parse == "passed":
                parsed += 1
                if rep.dof is None and val.metrics.actuated_dof is not None:
                    rep.dof = val.metrics.actuated_dof
                if entry.dof is None and val.metrics.actuated_dof is not None:
                    entry.dof = val.metrics.actuated_dof
            rep.validation = val
            if session_evals is not None:
                session_evals[rep.id] = (
                    val,
                    rss_kib,
                    cached.entry_sha256,
                    cached.archive_sha256,
                    cached.verified_bytes,
                )

        if rss_kib is not None:
            peak_rss_list.append((rss_kib, rep.id))
        rep_status_counts[str(val.status)] = rep_status_counts.get(str(val.status), 0) + 1
        rep_rows.append(
            {
                "model_id": entry.id,
                "representation_id": rep.id,
                "format": rep.format,
                "source_ecosystem": rep.source_ecosystem,
                "license": rep.license,
                "redistribution_allowed": rep.redistribution_allowed,
                "peak_rss_kib": rss_kib,
                "validation_reused": cached is None and err is None,
                "validation": val.to_dict(),
            }
        )

    for entry in entries:
        entry.refresh_summary_fields()

    elapsed = round(time.monotonic() - started, 3)
    cache_stat = cache.status()
    phys_statuses: dict[str, int] = {str(s): 0 for s in ValidationStatus}
    licensing_blockers = 0
    for entry in entries:
        st = str(entry.validation_status)
        phys_statuses[st] = phys_statuses.get(st, 0) + 1
        if not all(r.redistribution_allowed for r in entry.representations):
            licensing_blockers += 1

    peak_kib, peak_rep = max(peak_rss_list) if peak_rss_list else (None, None)
    sorted_rss = sorted(r for r, _ in peak_rss_list)
    median_rss_kib = sorted_rss[len(sorted_rss) // 2] if sorted_rss else None

    stage_summary: dict[str, Any] = {
        "stage": stage_limit,
        "timeout_seconds": timeout_seconds,
        "memory_mib": memory_mib,
        "bounded_cache_worker_mode": bounded_online,
        "elapsed_seconds": elapsed,
        "cache_dir": str(get_cache_dir(cache.root)),
        "cache_slots": cache_stat["slot_count"],
        "cache_total_bytes": cache_stat["total_bytes"],
        "cache_total_mib": round(cache_stat["total_bytes"] / (1024 * 1024), 2),
        "peak_worker_rss_kib": peak_kib,
        "peak_worker_rss_rep": peak_rep,
        "median_worker_rss_kib": median_rss_kib,
        "counts": {
            "unique_physical_robots": len(entries),
            "total_representations": len(rep_rows),
            "successfully_downloaded": downloaded,
            "successfully_parsed": parsed,
            "reused_prior_representations": reused_prior,
            "evaluated_this_stage": len(eval_indices) + len(online_results),
            "fully_validated": phys_statuses[str(ValidationStatus.PASSED)],
            "partially_supported": phys_statuses[str(ValidationStatus.PARTIALLY_SUPPORTED)],
            "unsupported": phys_statuses[str(ValidationStatus.UNSUPPORTED)],
            "upstream_invalid": phys_statuses[str(ValidationStatus.UPSTREAM_INVALID)],
            "unresolved": phys_statuses[str(ValidationStatus.UNRESOLVED)],
            "not_run": phys_statuses[str(ValidationStatus.NOT_RUN)],
            "licensing_blockers": licensing_blockers,
            "representation_status_counts": rep_status_counts,
        },
    }
    return stage_summary, rep_rows


def _acquire_batch_lock(cache_root: Path) -> TextIO:
    """Prevent two staged runs from mutating the same Git cache and registry."""
    try:
        import fcntl
    except ImportError as exc:
        raise RuntimeError("The staged batch runner requires POSIX file locking") from exc
    cache_root.mkdir(parents=True, exist_ok=True)
    handle = (cache_root / ".batch-run.lock").open("a+", encoding="utf-8")
    try:
        fcntl.flock(handle.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError as exc:
        handle.close()
        raise RuntimeError(f"Another Model Zoo batch is using {cache_root}") from exc
    return handle


def main() -> int:
    parser = argparse.ArgumentParser(description="Run RobotDiff Model Zoo incremental stages.")
    parser.add_argument("--stages", type=int, nargs="+", default=list(range(50, 501, 50)))
    parser.add_argument("--cache-dir", type=Path, default=Path("/dev/shm/robotdiff-zoo-cache"))
    parser.add_argument("--max-cache-mb", type=int, default=8192)
    parser.add_argument("--timeout", type=int, default=120)
    parser.add_argument("--memory-mib", type=int, default=4096)
    parser.add_argument("--workers", type=int, default=12)
    parser.add_argument("--fetch-workers", type=int, default=8)
    parser.add_argument("--offline", action="store_true")
    parser.add_argument("--no-render", action="store_true")
    parser.add_argument("--primary-only", action="store_true")
    parser.add_argument(
        "--skip-completed", action=argparse.BooleanOptionalAction, default=True
    )
    parser.add_argument("--update-registry", action="store_true")
    parser.add_argument("--stages-out", type=Path, default=Path("validation/zoo_stages.json"))
    parser.add_argument(
        "--results-out", type=Path, default=Path("validation/zoo_benchmark_results.json")
    )
    args = parser.parse_args()

    if args.memory_mib <= 0:
        parser.error("--memory-mib must be positive")

    reg = load_registry()
    cache = ModelCache(
        cache_dir=args.cache_dir,
        max_cache_mb=args.max_cache_mb,
        timeout_seconds=args.timeout,
    )
    lock_handle = _acquire_batch_lock(cache.root)
    atexit.register(lock_handle.close)

    stage_summaries: list[dict[str, Any]] = []
    session_evals: dict[
        str, tuple[RepresentationValidation, int | None, str | None, str | None, int | None]
    ] = {}
    args.stages_out.parent.mkdir(parents=True, exist_ok=True)
    args.results_out.parent.mkdir(parents=True, exist_ok=True)
    for stage_n in args.stages:
        summary, rows = run_stage(
            reg,
            stage_limit=stage_n,
            cache=cache,
            offline=args.offline,
            all_formats=not args.primary_only,
            render_enabled=not args.no_render,
            timeout_seconds=args.timeout,
            memory_mib=args.memory_mib,
            workers=args.workers,
            fetch_workers=args.fetch_workers,
            skip_completed=args.skip_completed,
            session_evals=session_evals,
        )
        stage_summaries.append(summary)
        if args.update_registry and reg.source_path is not None:
            save_registry(reg, reg.source_path)
        args.stages_out.write_text(
            json.dumps({"schema_version": "1.0", "stages": stage_summaries}, indent=2) + "\n",
            encoding="utf-8",
        )
        args.results_out.write_text(
            json.dumps(
                {
                    "schema_version": "1.0",
                    "summary": summary,
                    "results": rows,
                },
                indent=2,
            )
            + "\n",
            encoding="utf-8",
        )
    print("Stage summaries:")
    for st in stage_summaries:
        print(
            f"  Stage {st['stage']}: reps={st['counts']['total_representations']} "
            f"dl={st['counts']['successfully_downloaded']} "
            f"parsed={st['counts']['successfully_parsed']} "
            f"passed={st['counts']['fully_validated']} "
            f"partial={st['counts']['partially_supported']} "
            f"unsup={st['counts']['unsupported']} "
            f"inv={st['counts']['upstream_invalid']} "
            f"unres={st['counts']['unresolved']} "
            f"rss_peak={st['peak_worker_rss_kib']} KiB "
            f"cache={st['cache_total_mib']} MiB "
            f"time={st['elapsed_seconds']}s"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
