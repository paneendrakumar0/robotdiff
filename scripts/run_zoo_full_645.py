"""Phase 5 full-corpus benchmark across all 645 pinned Model Zoo representations.

Evaluates every pinned representation against the current integrated codebase using
bounded memory/time subprocesses and bounded storage cache batches while recording
complete provenance without overwriting historical benchmark evidence.
"""

from __future__ import annotations

import argparse
import json
import os
import signal
import subprocess
import time
from collections import Counter
from concurrent.futures import ThreadPoolExecutor, as_completed
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from robotdiff.zoo.cache import ModelCache, _dir_size_bytes
from robotdiff.zoo.registry import (
    detect_registry_duplicates,
    load_registry,
    save_registry,
    summarize_registry,
    validate_registry_schema,
)
from robotdiff.zoo.schema import (
    CheckOutcome,
    ModelRepresentation,
    RepresentationValidation,
    ValidationStatus,
    ZooModelEntry,
)

try:
    from scripts.run_zoo_stages import _acquire_batch_lock, _run_worker
except ModuleNotFoundError:
    from run_zoo_stages import _acquire_batch_lock, _run_worker  # type: ignore[import-not-found]


def _git_head() -> str:
    return subprocess.run(
        ["git", "rev-parse", "HEAD"],
        check=True,
        text=True,
        capture_output=True,
    ).stdout.strip()


def _equivalent_packaged_source(previous: str, current: str) -> bool:
    """Permit checkpoint reuse only when shipped code and registry are unchanged."""
    ancestor = subprocess.run(
        ["git", "merge-base", "--is-ancestor", previous, current],
        check=False, capture_output=True,
    )
    if ancestor.returncode != 0:
        return False
    changed = subprocess.run(
        ["git", "diff", "--quiet", previous, current, "--", "src", "pyproject.toml", "uv.lock"],
        check=False, capture_output=True,
    )
    return changed.returncode == 0


def _load_phase3_coverage(path: Path) -> dict[str, dict[str, Any]]:
    if not path.is_file():
        return {}
    raw = json.loads(path.read_text(encoding="utf-8"))
    coverage: dict[str, dict[str, Any]] = {}
    for row in raw.get("results", []):
        if not row.get("worker_ok"):
            continue
        rid = str(row["representation_id"])
        engines: list[str] = []
        passed_q: list[str] = []
        failed_q: list[str] = []
        for check in row.get("reference_checks", []):
            ref_name = str(check.get("reference"))
            if check.get("status") == "not_applicable":
                continue
            engines.append(ref_name)
            for qname, qval in (check.get("quantities") or {}).items():
                if not isinstance(qval, dict) or "status" not in qval:
                    continue
                if qval["status"] == "passed":
                    passed_q.append(f"{ref_name}:{qname}")
                elif qval["status"] == "failed":
                    failed_q.append(f"{ref_name}:{qname}")
        coverage[rid] = {
            "phase3_commit": raw.get("git_commit"),
            "configurations": row.get("configurations"),
            "engines": engines,
            "quantities_passed": passed_q,
            "quantities_failed": failed_q,
        }
    return coverage


def _classify_download_error(exc: Exception) -> str:
    msg = str(exc).lower()
    if isinstance(exc, TimeoutError) or "wall-clock fetch limit" in msg:
        return "fetch_timeout"
    if "automatic download blocked for" in msg or "restricted asset:" in msg:
        return "blocked_restricted_license"
    blocked_tokens = ("disallowed", "exceeds", "traversal", "symlink", "submodule", "budget")
    if any(tok in msg for tok in blocked_tokens):
        return "blocked_security_or_budget"
    return "failed"


def _fetch_with_deadline(
    cache: ModelCache, entry: ZooModelEntry, rep: ModelRepresentation,
    timeout_seconds: int,
) -> Any:
    """Bound a network fetch even when a socket keeps delivering slow chunks."""
    if os.name != "posix":
        raise RuntimeError("The full-corpus runner requires POSIX fetch timers")
    if timeout_seconds <= 0:
        raise ValueError("fetch timeout must be positive")

    def expire(_signum: int, _frame: Any) -> None:
        raise TimeoutError(f"Fetch exceeded wall-clock fetch limit of {timeout_seconds}s")

    previous_handler = signal.signal(signal.SIGALRM, expire)
    previous_timer = signal.setitimer(signal.ITIMER_REAL, timeout_seconds)
    try:
        return cache.fetch(entry, rep, offline=False, verify_integrity=True)
    finally:
        signal.setitimer(signal.ITIMER_REAL, *previous_timer)
        signal.signal(signal.SIGALRM, previous_handler)


def _evaluate_cached_batch(
    batch: list[tuple[ZooModelEntry, ModelRepresentation]],
    *,
    cache: ModelCache,
    timeout_seconds: int,
    fetch_timeout_seconds: int,
    memory_mib: int,
    workers: int,
    render_enabled: bool,
    phase3_cov: dict[str, dict[str, Any]],
    source_timeouts: dict[str, str],
) -> list[dict[str, Any]]:
    fetched_items: list[
        tuple[
            ZooModelEntry,
            ModelRepresentation,
            Any | None,
            str | None,
            str,
            int,
            bool,
            str | None,
        ]
    ] = []

    for entry, rep in batch:
        slot_key, slot_root = cache._slot_dir_and_key(rep)
        was_cached = slot_root.is_dir() and (slot_root / rep.entry_point).is_file()
        expected_sha = rep.integrity.entry_sha256 if rep.integrity else None
        t_dl = time.monotonic()
        inherited_timeout = slot_key in source_timeouts and not was_cached
        try:
            if inherited_timeout:
                raise TimeoutError(
                    f"Pinned source fetch previously timed out: {source_timeouts[slot_key]}"
                )
            cached = _fetch_with_deadline(cache, entry, rep, fetch_timeout_seconds)
            dl_elapsed = round(time.monotonic() - t_dl, 3)
            dl_status = "cached_reused" if was_cached else "downloaded"
            slot_bytes = _dir_size_bytes(cached.checkout_root)
            if rep.integrity is not None:
                rep.integrity.entry_sha256 = cached.entry_sha256
                rep.integrity.verified_bytes = cached.verified_bytes
                if cached.archive_sha256:
                    rep.integrity.archive_sha256 = cached.archive_sha256
            fetched_items.append(
                (entry, rep, cached, None, dl_status, slot_bytes, True, expected_sha)
            )
            _ = dl_elapsed
        except Exception as exc:
            err_msg = f"{type(exc).__name__}: {exc}"
            status = _classify_download_error(exc)
            if status == "fetch_timeout" and not inherited_timeout:
                source_timeouts[slot_key] = rep.id
            fetched_items.append(
                (
                    entry,
                    rep,
                    None,
                    err_msg,
                    "source_fetch_timeout_inherited" if inherited_timeout else status,
                    0,
                    False,
                    expected_sha,
                )
            )

    eval_indices = [i for i, item in enumerate(fetched_items) if item[2] is not None]
    worker_out: dict[int, tuple[RepresentationValidation, int | None, float]] = {}

    def _run_timed(idx: int) -> tuple[RepresentationValidation, int | None, float]:
        cached = fetched_items[idx][2]
        assert cached is not None
        t0 = time.monotonic()
        val, rss_kib = _run_worker(
            cached,
            render_enabled=render_enabled,
            timeout_seconds=timeout_seconds,
            memory_mib=memory_mib,
        )
        return val, rss_kib, round(time.monotonic() - t0, 3)

    with ThreadPoolExecutor(max_workers=workers) as pool:
        futs = {pool.submit(_run_timed, idx): idx for idx in eval_indices}
        for fut in as_completed(futs):
            idx = futs[fut]
            worker_out[idx] = fut.result()

    now_iso = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    rows: list[dict[str, Any]] = []
    for idx, (entry, rep, cached, dl_err, dl_status, slot_bytes, csum_ok, exp_sha) in enumerate(
        fetched_items
    ):
        if cached is None:
            val = RepresentationValidation(
                status=ValidationStatus.UNRESOLVED,
                reason=dl_err,
                tested_at=now_iso,
            )
            rss_kib = None
            exec_s = 0.0
        else:
            val, rss_kib, exec_s = worker_out[idx]
            if val.checks.parse == CheckOutcome.PASSED:
                if rep.dof is None and val.metrics.actuated_dof is not None:
                    rep.dof = val.metrics.actuated_dof
                if entry.dof is None and val.metrics.actuated_dof is not None:
                    entry.dof = val.metrics.actuated_dof

        rep.validation = val
        parsed_ok = val.checks.parse == CheckOutcome.PASSED
        dep_status = (
            "resolved"
            if parsed_ok and val.metrics.missing_mesh_count == 0
            else (
                "partial_missing_meshes"
                if parsed_ok
                else ("failed" if dl_err is None else "not_resolved")
            )
        )
        row = {
            "model_id": entry.id,
            "representation_id": rep.id,
            "category": entry.category,
            "manufacturer": entry.manufacturer,
            "format": rep.format,
            "source_type": rep.source_type,
            "repository": rep.repository,
            "revision": rep.revision,
            "entry_point": rep.entry_point,
            "status": str(val.status),
            "download_status": dl_status,
            "integrity_verification": {
                "revision_pinned": rep.revision,
                "expected_entry_sha256": exp_sha,
                "entry_sha256": cached.entry_sha256 if cached else None,
                "checksum_matched": (
                    csum_ok
                    and (
                        exp_sha is None
                        or (cached is not None and cached.entry_sha256 == exp_sha)
                    )
                ),
                "verified_bytes": cached.verified_bytes if cached else 0,
            },
            "dependency_resolution": {
                "status": dep_status,
                "ros_packages": list(rep.dependencies.ros_packages),
                "package_map": dict(rep.dependencies.package_map),
                "xacro_args": dict(rep.dependencies.xacro_args),
                "meshes_status": str(val.checks.meshes),
                "missing_mesh_count": val.metrics.missing_mesh_count,
            },
            "parsing_status": str(val.checks.parse),
            "links": val.metrics.links,
            "joints": val.metrics.joints,
            "actuated_dof": val.metrics.actuated_dof,
            "audit_results": {
                "status": (
                    "passed"
                    if parsed_ok and val.metrics.error_count == 0
                    else ("failed" if parsed_ok else str(val.checks.parse))
                ),
                "hierarchy": str(val.checks.hierarchy),
                "joint_limits": str(val.checks.joint_limits),
                "mass_inertia": str(val.checks.mass_inertia),
                "error_count": val.metrics.error_count,
                "warning_count": val.metrics.warning_count,
            },
            "rendering_status": str(val.checks.render),
            "numerical_validation_coverage": {
                "core_checks": val.checks.to_dict(),
                "independent_reference": phase3_cov.get(rep.id),
            },
            "warnings": {
                "warning_count": val.metrics.warning_count,
                "details": val.reason if (val.metrics.warning_count > 0 and parsed_ok) else None,
            },
            "license_status": {
                "license": rep.license,
                "asset_license": rep.asset_license,
                "redistribution_allowed": rep.redistribution_allowed,
                "auto_download_allowed": rep.auto_download_allowed,
                "license_blocker": rep.license_blocker,
                "download_restriction": rep.download_restriction,
            },
            "execution_time_s": exec_s,
            "peak_memory_kib": rss_kib,
            "storage_usage_bytes": slot_bytes,
            "failure_reason": val.reason if val.status != ValidationStatus.PASSED else None,
        }
        rows.append(row)

    for entry in {e.id: e for e, _ in batch}.values():
        entry.refresh_summary_fields()
    return rows


def main() -> int:
    parser = argparse.ArgumentParser(description="Run Phase 5 full-645 corpus validation.")
    parser.add_argument("--cache-dir", type=Path, default=Path("/dev/shm/robotdiff-zoo-cache"))
    parser.add_argument("--max-cache-mb", type=int, default=8192)
    parser.add_argument("--batch-size", type=int, default=60)
    parser.add_argument("--timeout", type=int, default=120)
    parser.add_argument("--fetch-timeout", type=int, default=120)
    parser.add_argument("--memory-mib", type=int, default=4096)
    parser.add_argument("--workers", type=int, default=10)
    parser.add_argument(
        "--resume", action="store_true", help="Resume a same-commit batch checkpoint"
    )
    parser.add_argument(
        "--allow-equivalent-checkpoint", action="store_true",
        help="Accept an ancestor checkpoint only if packaged source and registry are unchanged",
    )
    parser.add_argument("--no-render", action="store_true")
    parser.add_argument("--update-registry", action="store_true")
    parser.add_argument(
        "--phase3-results",
        type=Path,
        default=Path("validation/zoo_numerical_100_results.json"),
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("validation/zoo_full_645_results.json"),
    )
    args = parser.parse_args()
    if args.resume and args.update_registry:
        parser.error("--resume cannot be combined with --update-registry")

    # Keep BLAS single-threaded in workers to respect bounded RLIMIT_AS memory limits.
    os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
    os.environ.setdefault("OMP_NUM_THREADS", "1")
    os.environ.setdefault("MKL_NUM_THREADS", "1")

    reg = load_registry()
    cache = ModelCache(
        cache_dir=args.cache_dir,
        max_cache_mb=args.max_cache_mb,
        timeout_seconds=args.timeout,
    )
    lock_handle = _acquire_batch_lock(cache.root)
    try:
        all_pairs = [(m, r) for m in reg.models for r in m.representations]
        phase3_cov = _load_phase3_coverage(args.phase3_results)
        commit_sha = _git_head()
        started_utc = datetime.now(timezone.utc).isoformat()
        t_all = time.monotonic()

        all_rows: list[dict[str, Any]] = []
        source_timeouts: dict[str, str] = {}
        elapsed_prior = 0.0
        if args.resume and args.output.is_file():
            prior = json.loads(args.output.read_text(encoding="utf-8"))
            prior_summary = prior["summary"]
            all_rows = prior["results"]
            previous_commit = prior_summary.get("git_commit")
            if previous_commit != commit_sha and not (
                args.allow_equivalent_checkpoint
                and isinstance(previous_commit, str)
                and _equivalent_packaged_source(previous_commit, commit_sha)
            ):
                raise ValueError("Cannot resume full-corpus results from a different commit")
            for row in all_rows:
                row.setdefault("benchmark_commit", previous_commit)
            prior_config = prior_summary.get("bounded_config", {})
            expected_config = {
                "max_cache_mb": args.max_cache_mb,
                "memory_mib_per_worker": args.memory_mib,
                "timeout_seconds_per_worker": args.timeout,
                "fetch_timeout_seconds": args.fetch_timeout,
                "workers": args.workers,
                "batch_size": args.batch_size,
            }
            if any(prior_config.get(k) != v for k, v in expected_config.items()):
                raise ValueError("Cannot resume full-corpus results with different resource limits")
            if len(all_rows) % args.batch_size and len(all_rows) != len(all_pairs):
                raise ValueError("Full-corpus checkpoint ends inside a batch")
            expected_ids = [rep.id for _entry, rep in all_pairs[:len(all_rows)]]
            if [row["representation_id"] for row in all_rows] != expected_ids:
                raise ValueError("Full-corpus checkpoint does not match registry order")
            started_utc = prior_summary["generated_utc"]
            elapsed_prior = float(prior_summary["elapsed_seconds"])

        # A partial checkpoint must never borrow historical registry statuses.
        for entry in reg.models:
            for rep in entry.representations:
                rep.validation = RepresentationValidation()
            entry.refresh_summary_fields()
        restored = {row["representation_id"]: row for row in all_rows}
        for entry in reg.models:
            for rep in entry.representations:
                if rep.id in restored:
                    row = restored[rep.id]
                    rep.validation.status = ValidationStatus(row["status"])
                    rep.validation.metrics.actuated_dof = row.get("actuated_dof")
                    if row["download_status"] == "fetch_timeout":
                        slot_key, _slot_root = cache._slot_dir_and_key(rep)
                        source_timeouts[slot_key] = rep.id
            entry.refresh_summary_fields()
        max_observed_cache_bytes = max(
            cache.status()["total_bytes"],
            int(prior_summary.get("max_observed_cache_bytes", 0))
            if args.resume and args.output.is_file() else 0,
        )

        for offset in range(len(all_rows), len(all_pairs), args.batch_size):
            batch = all_pairs[offset : offset + args.batch_size]
            batch_rows = _evaluate_cached_batch(
                batch,
                cache=cache,
                timeout_seconds=args.timeout,
                fetch_timeout_seconds=args.fetch_timeout,
                memory_mib=args.memory_mib,
                workers=args.workers,
                render_enabled=not args.no_render,
                phase3_cov=phase3_cov,
                source_timeouts=source_timeouts,
            )
            for row in batch_rows:
                row["benchmark_commit"] = commit_sha
            all_rows.extend(batch_rows)
            cur_cache_bytes = cache.status()["total_bytes"]
            if cur_cache_bytes > max_observed_cache_bytes:
                max_observed_cache_bytes = cur_cache_bytes

            if args.update_registry and reg.source_path is not None:
                save_registry(reg, reg.source_path)

            done_n = len(all_rows)
            ok_n = sum(1 for r in all_rows if r["status"] == "passed")
            part_n = sum(1 for r in all_rows if r["status"] == "partially_supported")
            print(
                f"[full645 {done_n}/{len(all_pairs)}] "
                f"passed={ok_n} partial={part_n} "
                f"cache={cur_cache_bytes / (1024 * 1024):.1f} MiB "
                f"elapsed={elapsed_prior + time.monotonic() - t_all:.1f}s",
                flush=True,
            )

            summary = _build_summary(
                reg=reg,
                rows=all_rows,
                commit_sha=commit_sha,
                started_utc=started_utc,
                elapsed_s=round(elapsed_prior + time.monotonic() - t_all, 3),
                max_cache_bytes=max_observed_cache_bytes,
                args=args,
            )
            _write_json_atomic(
                args.output,
                {"schema_version": "1.0", "summary": summary, "results": all_rows},
            )

        if args.update_registry and reg.source_path is not None:
            errs = validate_registry_schema(reg.to_dict())
            dups = detect_registry_duplicates(reg)
            assert not errs, errs
            assert not dups, dups
            save_registry(reg, reg.source_path)

        summary = _build_summary(
            reg=reg,
            rows=all_rows,
            commit_sha=commit_sha,
            started_utc=started_utc,
            elapsed_s=round(elapsed_prior + time.monotonic() - t_all, 3),
            max_cache_bytes=max_observed_cache_bytes,
            args=args,
        )
        print("FULL645 SUMMARY:", json.dumps(summary, indent=2), flush=True)
    finally:
        lock_handle.close()
    return 0


def _build_summary(
    *,
    reg: Any,
    rows: list[dict[str, Any]],
    commit_sha: str,
    started_utc: str,
    elapsed_s: float,
    max_cache_bytes: int,
    args: argparse.Namespace,
) -> dict[str, Any]:
    rep_statuses = Counter(r["status"] for r in rows)
    dl_statuses = Counter(r["download_status"] for r in rows)
    parse_statuses = Counter(r["parsing_status"] for r in rows)
    render_statuses = Counter(r["rendering_status"] for r in rows)
    rss_vals = [
        (r["peak_memory_kib"], r["representation_id"])
        for r in rows
        if r["peak_memory_kib"]
    ]
    peak_kib, peak_rep = max(rss_vals) if rss_vals else (None, None)
    reg_summary = summarize_registry(reg)
    return {
        "git_commit": commit_sha,
        "benchmark_execution_commits": dict(
            Counter(row.get("benchmark_commit", commit_sha) for row in rows)
        ),
        "generated_utc": started_utc,
        "elapsed_seconds": elapsed_s,
        "bounded_config": {
            "max_cache_mb": args.max_cache_mb,
            "memory_mib_per_worker": args.memory_mib,
            "timeout_seconds_per_worker": args.timeout,
            "fetch_timeout_seconds": args.fetch_timeout,
            "workers": args.workers,
            "batch_size": args.batch_size,
            "allow_restricted_downloads_in_benchmark": False,
            "default_cli_restricted_gate_enforced": True,
        },
        "total_representations_evaluated": len(rows),
        "unique_physical_robots": len(reg.models),
        "physical_robot_statuses": reg_summary["statuses"],
        "representation_statuses": dict(rep_statuses),
        "download_statuses": dict(dl_statuses),
        "parsing_statuses": dict(parse_statuses),
        "rendering_statuses": dict(render_statuses),
        "integrity_checksum_matched_count": sum(
            1 for r in rows if r["integrity_verification"]["checksum_matched"]
        ),
        "independent_reference_covered_reps": sum(
            1
            for r in rows
            if r["numerical_validation_coverage"]["independent_reference"] is not None
        ),
        "peak_worker_rss_kib": peak_kib,
        "peak_worker_rss_rep": peak_rep,
        "max_observed_cache_bytes": max_cache_bytes,
        "max_observed_cache_mib": round(max_cache_bytes / (1024 * 1024), 2),
        "licensing_blocker_models": reg_summary["licensing_blocker_models"],
        "redistribution_clear_models": reg_summary["redistribution_clear_models"],
    }


def _write_json_atomic(path: Path, payload: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    tmp.replace(path)


if __name__ == "__main__":
    raise SystemExit(main())
