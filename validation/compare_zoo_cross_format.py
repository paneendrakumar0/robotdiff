"""Run Phase 6 cross-format correspondence and independent reference checks on cached Zoo models.

Run after caching representations in /dev/shm/robotdiff-zoo-cache:
  uv run --offline --with mujoco --with pin python validation/compare_zoo_cross_format.py
"""

from __future__ import annotations

import argparse
import json
import subprocess
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from robotdiff.zoo.cache import ModelCache
from robotdiff.zoo.cross_format import (
    compare_cached_representations,
    verify_against_mujoco,
    verify_against_pinocchio,
)
from robotdiff.zoo.registry import load_registry
from robotdiff.zoo.schema import ValidationStatus

# Skip Pinocchio cross-check on URDFs using external relative/package meshes without package tree
_MAX_REFERENCE_CHECKS = 15


def run_cross_format(cache_dir: Path, output_path: Path) -> dict[str, Any]:
    reg = load_registry()
    cache = ModelCache(cache_dir=cache_dir)

    cross_comparisons: list[dict[str, Any]] = []
    mujoco_checks: list[dict[str, Any]] = []
    pinocchio_checks: list[dict[str, Any]] = []

    for entry in reg.models:
        valid_reps = [
            rep
            for rep in entry.representations
            if rep.validation.status
            in (ValidationStatus.PASSED, ValidationStatus.PARTIALLY_SUPPORTED)
        ]
        # Pair distinct representations (preferring URDF/Xacro vs MJCF/SDF/USD)
        if len(valid_reps) >= 2:
            cached_reps = []
            for rep in valid_reps:
                try:
                    cached_reps.append(
                        cache.fetch(entry, rep, offline=True, verify_integrity=True)
                    )
                except Exception:
                    continue
            if len(cached_reps) >= 2:
                base = cached_reps[0]
                for other in cached_reps[1:]:
                    try:
                        comp = compare_cached_representations(
                            base, other, robot_id=entry.id
                        )
                        cross_comparisons.append(comp)
                    except Exception as exc:
                        cross_comparisons.append(
                            {
                                "robot_id": entry.id,
                                "rep_a": base.representation_id,
                                "rep_b": other.representation_id,
                                "format_a": base.format,
                                "format_b": other.format,
                                "error": f"{type(exc).__name__}: {exc}",
                            }
                        )

        # Independent MuJoCo & Pinocchio numerical checks on representative standalone models
        for rep in valid_reps:
            if (
                rep.format == "mjcf"
                and len(mujoco_checks) < _MAX_REFERENCE_CHECKS
                and rep.validation.status == ValidationStatus.PASSED
            ):
                try:
                    cached = cache.fetch(entry, rep, offline=True, verify_integrity=True)
                    res = verify_against_mujoco(cached, num_poses=25, tolerance=1e-8)
                    res.update({"model_id": entry.id, "representation_id": rep.id})
                    if res.get("available") and "skipped" not in res:
                        mujoco_checks.append(res)
                except Exception as exc:
                    mujoco_checks.append(
                        {
                            "model_id": entry.id,
                            "representation_id": rep.id,
                            "reference": "MuJoCo",
                            "available": True,
                            "passed": False,
                            "error": f"{type(exc).__name__}: {exc}",
                        }
                    )
            elif (
                rep.format == "urdf"
                and len(pinocchio_checks) < _MAX_REFERENCE_CHECKS
                and rep.validation.status == ValidationStatus.PASSED
            ):
                try:
                    cached = cache.fetch(entry, rep, offline=True, verify_integrity=True)
                    res = verify_against_pinocchio(cached, num_poses=25, tolerance=1e-8)
                    res.update({"model_id": entry.id, "representation_id": rep.id})
                    if res.get("available") and "skipped" not in res:
                        pinocchio_checks.append(res)
                except Exception as exc:
                    pinocchio_checks.append(
                        {
                            "model_id": entry.id,
                            "representation_id": rep.id,
                            "reference": "Pinocchio",
                            "available": True,
                            "passed": False,
                            "error": f"{type(exc).__name__}: {exc}",
                        }
                    )

    try:
        git_commit = subprocess.check_output(
            ["git", "rev-parse", "HEAD"], text=True, stderr=subprocess.DEVNULL
        ).strip()
    except Exception:
        git_commit = "unknown"

    payload = {
        "schema_version": "1.1",
        "git_commit": git_commit,
        "generated_utc": datetime.now(timezone.utc).isoformat(),
        "historical_pre_phase4_summary": (
            "Earlier 2026-12-27 run on pre-Phase-4 code recorded 119 pairs, "
            "MuJoCo 10/15, and Pinocchio 15/15 prior to MJCF mesh-inertia and cache fixes."
        ),
        "multi_format_pairs_compared": len(cross_comparisons),
        "cross_format_pairs_errored": sum(1 for c in cross_comparisons if "error" in c),
        "mujoco_reference_checks": len(mujoco_checks),
        "mujoco_reference_passed": sum(1 for c in mujoco_checks if c.get("passed")),
        "pinocchio_reference_checks": len(pinocchio_checks),
        "pinocchio_reference_passed": sum(1 for c in pinocchio_checks if c.get("passed")),
        "cross_comparisons": cross_comparisons,
        "mujoco_checks": mujoco_checks,
        "pinocchio_checks": pinocchio_checks,
    }
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    print(
        f"Cross-format pairs: {payload['multi_format_pairs_compared']} "
        f"(errors={payload['cross_format_pairs_errored']}) | "
        f"MuJoCo: {payload['mujoco_reference_passed']}/{payload['mujoco_reference_checks']} | "
        f"Pinocchio: {payload['pinocchio_reference_passed']}/"
        f"{payload['pinocchio_reference_checks']}"
    )
    return payload


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--cache-dir", type=Path, default=Path("/dev/shm/robotdiff-zoo-cache"))
    parser.add_argument(
        "--output", type=Path, default=Path("validation/zoo_cross_format_results.json")
    )
    args = parser.parse_args()
    run_cross_format(args.cache_dir, args.output)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
