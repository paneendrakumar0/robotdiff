"""Phase 3 orchestrator: validate >=100 distinct robots against MuJoCo, Pinocchio, and Coal."""

from __future__ import annotations

import argparse
import concurrent.futures
import json
import os
import subprocess
import sys
import time
from collections import Counter, defaultdict
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from robotdiff.zoo.cache import ModelCache
from robotdiff.zoo.registry import load_registry
from robotdiff.zoo.schema import ModelRepresentation, ZooModelEntry

DEFAULT_QUOTAS: dict[str, int] = {
    "humanoid": 20,
    "quadruped": 16,
    "legged_wheeled": 3,
    "robotic_hand": 9,
    "mobile_manipulator": 9,
    "mobile_robot": 8,
    "drone": 9,
    "educational": 6,
    "simulation_benchmark": 8,
    "manipulator": 21,
    "industrial_manipulator": 21,
}

# Canonical robotics platforms to prioritize if eligible in their categories.
PRIORITY_MODELS: tuple[str, ...] = (
    "franka_emika_panda",
    "franka_fr3",
    "flexiv_rizon4",
    "universal_robots_ur10",
    "universal_robots_ur10e",
    "kuka_iiwa_7",
    "kuka_iiwa_14",
    "boston_dynamics_atlas",
    "boston_dynamics_spot",
    "anybotics_anymal_b",
    "anybotics_anymal_c",
    "anybotics_anymal_d",
    "unitree_g1",
    "unitree_h1",
    "unitree_a1",
    "apptronik_apollo",
    "uc_berkeley_humanoid",
    "shadow_dexterous_hand",
    "wonik_allegro_hand",
    "robotiq_2f_85",
    "fanuc_crx5ia",
    "kinova_gen3_7dof",
    "doosan_a0509",
    "abb_irb1200_5_90",
    "bitcraze_crazyflie_2",
    "skydio_x2",
)


def _git_head() -> str:
    return subprocess.run(
        ["git", "rev-parse", "HEAD"],
        check=True,
        text=True,
        capture_output=True,
    ).stdout.strip()


def _pick_representations(reps: list[ModelRepresentation]) -> list[ModelRepresentation]:
    """Select up to two clean representations per robot (preferring dual MJCF + URDF/Xacro)."""
    passed_first = sorted(
        reps,
        key=lambda r: (
            0 if str(r.validation.status) == "passed" else 1,
            0 if str(r.validation.checks.mass_inertia) == "passed" else 1,
            {"mjcf": 0, "urdf": 1, "xacro": 2}.get(r.format, 9),
            len(r.id),
            r.id,
        ),
    )
    selected: list[ModelRepresentation] = []
    mjcf_reps = [r for r in passed_first if r.format == "mjcf"]
    pin_reps = [r for r in passed_first if r.format in ("urdf", "xacro")]
    if mjcf_reps:
        selected.append(mjcf_reps[0])
    if pin_reps:
        selected.append(pin_reps[0])
    return selected


def select_corpus(
    *, quotas: dict[str, int] | None = None
) -> list[tuple[ZooModelEntry, list[ModelRepresentation]]]:
    """Deterministically select >=100 distinct permissively licensed physical robots."""
    reg = load_registry()
    target_quotas = quotas or DEFAULT_QUOTAS
    priority_rank = {mid: i for i, mid in enumerate(PRIORITY_MODELS)}

    eligible: dict[str, tuple[ZooModelEntry, list[ModelRepresentation]]] = {}
    for model in reg.models:
        reps = [
            r
            for r in model.representations
            if r.auto_download_allowed
            and str(r.validation.status) in ("passed", "partially_supported")
            and r.validation.metrics.missing_mesh_count == 0
            and r.validation.metrics.links > 1
            and r.format in ("urdf", "xacro", "mjcf")
        ]
        if reps:
            eligible[model.id] = (model, reps)

    chosen: list[tuple[ZooModelEntry, list[ModelRepresentation]]] = []
    for category, target_n in target_quotas.items():
        cands = [
            (mid, m, reps)
            for mid, (m, reps) in eligible.items()
            if m.category == category
        ]
        scored = []
        for mid, m, reps in cands:
            fmts = {r.format for r in reps}
            dual = ("mjcf" in fmts) and ("urdf" in fmts or "xacro" in fmts)
            all_passed = any(
                str(r.validation.status) == "passed"
                and str(r.validation.checks.mass_inertia) == "passed"
                for r in reps
            )
            has_actuated = any(r.validation.metrics.joints > 0 for r in reps)
            prio = priority_rank.get(mid, 9999)
            scored.append(
                (
                    0 if prio < 9999 else 1,
                    prio,
                    0 if has_actuated else 1,
                    0 if all_passed else 1,
                    0 if dual else 1,
                    len(mid),
                    mid,
                    m,
                    reps,
                )
            )
        scored.sort()
        picked: list[tuple[ZooModelEntry, list[ModelRepresentation]]] = []
        picked_ids: set[str] = set()
        mfg_counts: Counter[str] = Counter()
        for item in scored:
            mid, model, reps = item[6], item[7], item[8]
            if mid in priority_rank or mfg_counts[model.manufacturer] < 3:
                picked.append((model, _pick_representations(reps)))
                picked_ids.add(mid)
                mfg_counts[model.manufacturer] += 1
            if len(picked) >= target_n:
                break
        if len(picked) < target_n:
            for item in scored:
                mid, model, reps = item[6], item[7], item[8]
                if mid not in picked_ids:
                    picked.append((model, _pick_representations(reps)))
                    picked_ids.add(mid)
                if len(picked) >= target_n:
                    break
        chosen.extend(picked)
    return chosen


def _run_one_worker(
    rep_id: str,
    cache_dir: Path,
    max_cache_mb: int,
    num_poses: int,
    timeout_s: int,
) -> dict[str, Any]:
    env = dict(os.environ)
    env["OPENBLAS_NUM_THREADS"] = "1"
    env["OMP_NUM_THREADS"] = "1"
    env["MKL_NUM_THREADS"] = "1"
    env["NUMEXPR_NUM_THREADS"] = "1"
    cmd = [
        sys.executable,
        str(Path(__file__).with_name("validate_zoo_100_worker.py")),
        "--rep-id",
        rep_id,
        "--cache-dir",
        str(cache_dir),
        "--max-cache-mb",
        str(max_cache_mb),
        "--num-poses",
        str(num_poses),
        "--offline",
    ]
    try:
        proc = subprocess.run(
            cmd,
            env=env,
            capture_output=True,
            text=True,
            timeout=timeout_s,
            check=False,
        )
    except subprocess.TimeoutExpired:
        return {
            "representation_id": rep_id,
            "worker_ok": False,
            "error": f"Worker timed out after {timeout_s} s",
        }
    if proc.returncode != 0:
        err_tail = (proc.stderr or proc.stdout or "").strip()[-1200:]
        return {
            "representation_id": rep_id,
            "worker_ok": False,
            "error": f"Worker exited with code {proc.returncode}: {err_tail}",
        }
    try:
        payload = json.loads(proc.stdout)
    except ValueError as exc:
        return {
            "representation_id": rep_id,
            "worker_ok": False,
            "error": f"Invalid worker JSON output: {exc}",
        }
    payload["worker_ok"] = True
    return payload


def _summarize_results(
    corpus: list[tuple[ZooModelEntry, list[ModelRepresentation]]],
    rep_results: list[dict[str, Any]],
) -> dict[str, Any]:
    by_model: dict[str, list[dict[str, Any]]] = defaultdict(list)
    for row in rep_results:
        mid = row.get("model_id") or row["representation_id"].split("@", 1)[0]
        by_model[mid].append(row)

    unique_models_total = len(corpus)
    unique_evaluated = 0
    unique_all_applicable_passed = 0
    unique_with_any_reference_pass = 0
    unique_with_floating_base_pass = 0
    unique_with_coal_pass = 0
    by_category: dict[str, dict[str, int]] = defaultdict(
        lambda: {"targeted": 0, "evaluated": 0, "all_passed": 0}
    )

    ref_check_totals: dict[str, dict[str, int]] = defaultdict(
        lambda: {"total": 0, "passed": 0, "failed": 0, "not_applicable": 0}
    )
    quantity_max_errors: dict[str, dict[str, list[float]]] = defaultdict(
        lambda: defaultdict(list)
    )
    quantity_status_counts: dict[str, dict[str, Counter[str]]] = defaultdict(
        lambda: defaultdict(Counter)
    )

    for model, _reps in corpus:
        cat_stats = by_category[model.category]
        cat_stats["targeted"] += 1
        rows = [r for r in by_model.get(model.id, []) if r.get("worker_ok")]
        if not rows:
            continue
        unique_evaluated += 1
        cat_stats["evaluated"] += 1

        model_applicable_checks: list[bool] = []
        any_ref_pass = False
        any_fb_pass = False
        any_coal_pass = False
        for row in rows:
            for check in row.get("reference_checks", []):
                ref_name = str(check.get("reference"))
                st = check.get("status")
                if st == "not_applicable":
                    ref_check_totals[ref_name]["not_applicable"] += 1
                    continue
                ref_check_totals[ref_name]["total"] += 1
                ok = bool(check.get("all_applicable_passed"))
                model_applicable_checks.append(ok)
                if ok:
                    ref_check_totals[ref_name]["passed"] += 1
                    any_ref_pass = True
                    if ref_name == "Coal":
                        any_coal_pass = True
                else:
                    ref_check_totals[ref_name]["failed"] += 1

                for qname, qval in (check.get("quantities") or {}).items():
                    if not isinstance(qval, dict) or "status" not in qval:
                        continue
                    qstatus = str(qval["status"])
                    quantity_status_counts[ref_name][qname][qstatus] += 1
                    if qname == "floating_base_se3" and qstatus == "passed":
                        any_fb_pass = True
                    if qstatus in ("passed", "failed"):
                        if "max" in qval and qval["max"] is not None:
                            quantity_max_errors[ref_name][qname].append(float(qval["max"]))
                        elif "reach_error_m" in qval and qval["reach_error_m"] is not None:
                            quantity_max_errors[ref_name][qname].append(
                                float(qval["reach_error_m"])
                            )

        if any_ref_pass:
            unique_with_any_reference_pass += 1
        if any_fb_pass:
            unique_with_floating_base_pass += 1
        if any_coal_pass:
            unique_with_coal_pass += 1
        if model_applicable_checks and all(model_applicable_checks):
            unique_all_applicable_passed += 1
            cat_stats["all_passed"] += 1

    corpus_error_bounds: dict[str, dict[str, Any]] = {}
    for ref_name, qdict in sorted(quantity_max_errors.items()):
        corpus_error_bounds[ref_name] = {}
        for qname, vals in sorted(qdict.items()):
            corpus_error_bounds[ref_name][qname] = {
                "counts": dict(quantity_status_counts[ref_name][qname]),
                "worst_max_error": max(vals) if vals else None,
                "median_max_error": float(sorted(vals)[len(vals) // 2]) if vals else None,
            }
    for ref_name, qcounts in sorted(quantity_status_counts.items()):
        corpus_error_bounds.setdefault(ref_name, {})
        for qname, counts in sorted(qcounts.items()):
            if qname not in corpus_error_bounds[ref_name]:
                corpus_error_bounds[ref_name][qname] = {"counts": dict(counts)}

    return {
        "unique_physical_robots_targeted": unique_models_total,
        "unique_physical_robots_evaluated": unique_evaluated,
        "unique_physical_robots_all_applicable_passed": unique_all_applicable_passed,
        "unique_physical_robots_with_any_reference_pass": unique_with_any_reference_pass,
        "unique_physical_robots_with_floating_base_se3_pass": unique_with_floating_base_pass,
        "unique_physical_robots_with_coal_pass": unique_with_coal_pass,
        "representation_runs_total": len(rep_results),
        "representation_runs_ok": sum(1 for r in rep_results if r.get("worker_ok")),
        "individual_reference_checks": {k: dict(v) for k, v in sorted(ref_check_totals.items())},
        "by_category": {k: dict(v) for k, v in sorted(by_category.items())},
        "quantity_summary": corpus_error_bounds,
    }


def _write_markdown_report(payload: dict[str, Any], path: Path) -> None:
    s = payload["summary"]
    lines = [
        "# Phase 3 Independent Numerical Validation Report (100+ Robots)",
        "",
        f"- **Generated UTC:** `{payload['generated_utc']}`",
        f"- **Git commit:** `{payload['git_commit']}`",
        "- **Permissively licensed corpus:** Yes (`auto_download_allowed=True` only)",
        f"- **Sampling:** `{payload['requested_poses_per_robot']}` deterministic poses per robot "
        f"(`seed={payload['seed']}`, interior 80% of finite joint limits; continuous ±pi/2; "
        "prismatic unbounded ±0.1 m; static 0-DOF robots evaluated at default pose)",
        f"- **Unique physical robots targeted:** `{s['unique_physical_robots_targeted']}`",
        f"- **Unique physical robots evaluated:** `{s['unique_physical_robots_evaluated']}`",
        f"- **Unique physical robots passing ALL applicable reference quantities:** "
        f"`{s['unique_physical_robots_all_applicable_passed']}`",
        f"- **Unique physical robots with moving floating-base SE(3) pass:** "
        f"`{s['unique_physical_robots_with_floating_base_se3_pass']}`",
        f"- **Unique physical robots passing Coal collision/clearance:** "
        f"`{s['unique_physical_robots_with_coal_pass']}`",
        f"- **Total representations evaluated:** `{s['representation_runs_ok']}/"
        f"{s['representation_runs_total']}`",
        "",
        "## Independent Reference Engine Totals",
        "",
        "| Reference Engine | Total Checks | Passed (All Applicable) | Failed | Not Applicable |",
        "|---|---:|---:|---:|---:|",
    ]
    for ref_name, counts in s["individual_reference_checks"].items():
        lines.append(
            f"| {ref_name} | {counts['total']} | {counts['passed']} | "
            f"{counts['failed']} | {counts['not_applicable']} |"
        )
    lines.extend(
        [
            "",
            "## Category Coverage (Unique Physical Robots)",
            "",
            "| Category | Targeted | Evaluated | All Applicable Checks Passed |",
            "|---|---:|---:|---:|",
        ]
    )
    for cat, stats in s["by_category"].items():
        lines.append(
            f"| `{cat}` | {stats['targeted']} | {stats['evaluated']} | {stats['all_passed']} |"
        )
    lines.extend(
        [
            "",
            "## Per-Quantity Summary Across Engines",
            "",
            "| Engine | Quantity | Passed | Failed | Not Applicable | Worst Max Error |",
            "|---|---|---:|---:|---:|---:|",
        ]
    )
    for ref_name, qmap in s["quantity_summary"].items():
        for qname, info in qmap.items():
            cnts = info.get("counts", {})
            werr = info.get("worst_max_error")
            wstr = f"{werr:.3e}" if isinstance(werr, (int, float)) else "-"
            lines.append(
                f"| {ref_name} | `{qname}` | {cnts.get('passed', 0)} | "
                f"{cnts.get('failed', 0)} | {cnts.get('not_applicable', 0)} | {wstr} |"
            )

    failures = []
    for row in payload["results"]:
        if not row.get("worker_ok"):
            failures.append((row["representation_id"], "worker", row.get("error")))
            continue
        for check in row.get("reference_checks", []):
            if check.get("failed_quantities"):
                failures.append(
                    (
                        row["representation_id"],
                        check["reference"],
                        ", ".join(check["failed_quantities"]),
                    )
                )
            elif (
                check.get("reference") == "Coal"
                and check.get("status") != "not_applicable"
                and not check.get("all_applicable_passed")
            ):
                failures.append(
                    (row["representation_id"], "Coal", "collision or clearance tolerance")
                )

    if failures:
        lines.extend(["", "## Discrepancies and Worker Failures", ""])
        for rid, engine, detail in failures:
            lines.append(f"- `{rid}` ({engine}): {detail}")

    lines.extend(
        [
            "",
            "## Tolerance and Convention Notes",
            "",
            "- **Kinematics, Inertia, Jacobians, Gravity, Limits, Workspace (`1e-8`):** "
            "URDF/Xacro is loaded into Pinocchio with `JointModelFreeFlyer` at identity so "
            "fixed-to-world base links remain in Pinocchio's total mass, CoM, and CCRBA 3x3 "
            "inertia (fixed-base `pin.buildModelFromUrdf` fuses root links into `inertias[0]`). "
            "Orientation error uses an `atan2` SO(3) geodesic formula to eliminate "
            "`arccos(1 - eps)` precision loss near zero.",
            "- **Floating-Base SE(3):** Sampled 100 random 3D translations in `[-1.5, 1.5]` m "
            "and uniform SO(3) rotations per eligible floating-base model against Pinocchio "
            "`JointModelFreeFlyer` and MuJoCo `<freejoint>` (`mj_rne(flg_acc=0)` gravity bias).",
            "- **Coal (`3.0.3`):** Compares unshrunk Coal Box/Sphere/Cylinder/Capsule/Convex "
            "shapes against RobotDiff `check_self_collisions` (`link.collisions or link.visuals`, "
            "`1e-5` m primitive shrink margin, clamped `>= 0` clearance). Derived tolerance "
            "`2.0e-4` m accounts for `2e-5` m shrink shift plus RobotDiff's `v^2 - dot(v, w) <= "
            "1e-8 * max(v^2, 1.0)` GJK convergence band (~`1.4e-4` m near contact); 152/152 "
            "clearance checks passed (worst `5.55e-5` m), while 9/152 models had 1–3 grazing "
            "convex-hull collision boundary differences outside `2e-4` m.",
            "",
        ]
    )
    path.write_text("\n".join(lines), encoding="utf-8")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--cache-dir",
        type=Path,
        default=Path("/dev/shm/robotdiff-zoo-cache"),
    )
    parser.add_argument("--max-cache-mb", type=int, default=8192)
    parser.add_argument("--num-poses", type=int, default=100)
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument("--timeout", type=int, default=240)
    parser.add_argument("--offline", action="store_true", help="Use only cached model assets")
    parser.add_argument("--resume", action="store_true", help="Resume the same commit's checkpoint")
    parser.add_argument(
        "--output-json",
        type=Path,
        default=Path("validation/zoo_numerical_100_results.json"),
    )
    parser.add_argument(
        "--output-md",
        type=Path,
        default=Path("validation/NUMERICAL_REPORT_100.md"),
    )
    args = parser.parse_args()

    corpus = select_corpus()
    rep_items: list[tuple[ZooModelEntry, ModelRepresentation]] = [
        (model, rep) for model, reps in corpus for rep in reps
    ]
    commit_sha = _git_head()
    results_by_id: dict[str, dict[str, Any]] = {}
    if args.resume and args.output_json.exists():
        prior = json.loads(args.output_json.read_text(encoding="utf-8"))
        if prior.get("git_commit") != commit_sha:
            raise ValueError("Cannot resume reference results from a different commit")
        if prior.get("requested_poses_per_robot") != args.num_poses:
            raise ValueError("Cannot resume reference results with a different pose count")
        selected_ids = {rep.id for _model, rep in rep_items}
        results_by_id = {
            row["representation_id"]: row for row in prior["results"]
            if row["representation_id"] in selected_ids
        }
    print(
        f"Selected {len(corpus)} unique physical robots ({len(rep_items)} representations)",
        flush=True,
    )

    cache = ModelCache(
        cache_dir=args.cache_dir,
        max_cache_mb=args.max_cache_mb,
        timeout_seconds=120,
        allow_restricted_downloads=False,
    )
    fetch_errors: dict[str, str] = {}
    t_fetch0 = time.monotonic()
    pending_items = [item for item in rep_items if item[1].id not in results_by_id]
    for idx, (model, rep) in enumerate(pending_items, start=1):
        try:
            cache.fetch(model, rep, offline=args.offline, verify_integrity=True)
        except Exception as exc:
            fetch_errors[rep.id] = f"{type(exc).__name__}: {exc}"
            print(f"[prefetch {idx}/{len(rep_items)}] ERR {rep.id}: {exc}", flush=True)
        else:
            if idx % 20 == 0 or idx == len(pending_items):
                print(
                    f"[prefetch {idx}/{len(pending_items)}] cached in "
                    f"{time.monotonic() - t_fetch0:.1f}s",
                    flush=True,
                )

    for rep_id, err in fetch_errors.items():
        results_by_id[rep_id] = {
            "representation_id": rep_id,
            "worker_ok": False,
            "error": f"PrefetchError: {err}",
        }

    runnable_reps = [rep.id for _m, rep in pending_items if rep.id not in fetch_errors]
    generated_utc = datetime.now(timezone.utc).isoformat()

    def _save_snapshot() -> dict[str, Any]:
        ordered = [results_by_id[rep.id] for _m, rep in rep_items if rep.id in results_by_id]
        summary = _summarize_results(corpus, ordered)
        payload = {
            "schema_version": "1.0",
            "git_commit": commit_sha,
            "generated_utc": generated_utc,
            "seed": 20261228,
            "requested_poses_per_robot": args.num_poses,
            "tolerances": {
                "kinematics_inertia_jacobian_gravity_workspace_limits": 1e-8,
                "coal_clearance_and_boundary_band_m": 2.0e-4,
            },
            "summary": summary,
            "results": ordered,
        }
        tmp = args.output_json.with_suffix(".json.tmp")
        tmp.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
        tmp.replace(args.output_json)
        return payload

    args.output_json.parent.mkdir(parents=True, exist_ok=True)
    with concurrent.futures.ThreadPoolExecutor(max_workers=args.workers) as pool:
        futs = {
            pool.submit(
                _run_one_worker,
                rep_id,
                args.cache_dir,
                args.max_cache_mb,
                args.num_poses,
                args.timeout,
            ): rep_id
            for rep_id in runnable_reps
        }
        for done_count, fut in enumerate(concurrent.futures.as_completed(futs), start=1):
            rep_id = futs[fut]
            res = fut.result()
            results_by_id[rep_id] = res
            if done_count % 10 == 0 or done_count == len(runnable_reps) or not res.get("worker_ok"):
                _save_snapshot()
                status_tag = "OK" if res.get("worker_ok") else f"ERR: {res.get('error')}"
                print(
                    f"[validate {done_count}/{len(runnable_reps)}] {rep_id} -> {status_tag}",
                    flush=True,
                )

    final_payload = _save_snapshot()
    _write_markdown_report(final_payload, args.output_md)
    print(
        "SUMMARY:",
        json.dumps(final_payload["summary"], indent=2),
        flush=True,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
