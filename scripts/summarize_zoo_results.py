"""Reconcile raw Zoo benchmark rows with curated physical robot identities."""

from __future__ import annotations

import argparse
import json
from collections import Counter
from pathlib import Path
from typing import Any

from robotdiff.zoo.registry import load_registry
from robotdiff.zoo.schema import CheckOutcome, ValidationStatus


def summarize(registry_path: Path, raw_path: Path, excluded_path: Path) -> dict[str, Any]:
    registry = load_registry(registry_path)
    raw = json.loads(raw_path.read_text(encoding="utf-8"))
    excluded = json.loads(excluded_path.read_text(encoding="utf-8"))
    aliases = {excluded["merged_alias"]["alias"]: excluded["merged_alias"]["canonical"]}
    model_ids = {model.id for model in registry.models}
    rep_ids = {rep.id for model in registry.models for rep in model.representations}
    current_validations = {
        rep.id: rep.validation.to_dict()
        for model in registry.models
        for rep in model.representations
    }
    curated_rows: list[dict[str, Any]] = []
    for row in raw["results"]:
        canonical_id = aliases.get(row["model_id"], row["model_id"])
        if canonical_id not in model_ids or row["representation_id"] not in rep_ids:
            continue
        curated = dict(row)
        curated["initial_validation"] = curated["validation"]
        curated["validation"] = current_validations[row["representation_id"]]
        if canonical_id != row["model_id"]:
            curated["source_model_id"] = row["model_id"]
            curated["model_id"] = canonical_id
        curated_rows.append(curated)

    observed_rep_ids = {row["representation_id"] for row in curated_rows}
    if observed_rep_ids != rep_ids or len(curated_rows) != len(rep_ids):
        raise ValueError("Raw benchmark rows do not cover each curated representation exactly once")

    all_reps = [rep for model in registry.models for rep in model.representations]
    checks = {
        "downloaded": lambda rep: bool(rep.integrity and rep.integrity.entry_sha256),
        "parsed": lambda rep: rep.validation.checks.parse == CheckOutcome.PASSED,
        "rendered": lambda rep: rep.validation.checks.render == CheckOutcome.PASSED,
    }
    counts: dict[str, Any] = {
        "physical_robots": len(registry.models),
        "representations": len(all_reps),
        "excluded_nonrobot_entries": excluded["excluded_count"],
        "merged_duplicate_entries": len(aliases),
        "not_run": sum(
            rep.validation.status == ValidationStatus.NOT_RUN for rep in all_reps
        ),
        "license_review_blocker_models": sum(
            not all(rep.redistribution_allowed for rep in model.representations)
            for model in registry.models
        ),
        "model_statuses": dict(Counter(str(model.validation_status) for model in registry.models)),
        "representation_statuses": dict(Counter(str(rep.validation.status) for rep in all_reps)),
    }
    for name, predicate in checks.items():
        counts[f"{name}_representations"] = sum(predicate(rep) for rep in all_reps)
        counts[f"{name}_physical_robots"] = sum(
            any(predicate(rep) for rep in model.representations) for model in registry.models
        )

    return {
        "schema_version": "1.0",
        "source_benchmark": str(raw_path),
        "source_registry": str(registry_path),
        "validation_provenance": (
            "validation is the latest registry result; initial_validation preserves "
            "the original 500-entry benchmark result"
        ),
        "counts": counts,
        "results": curated_rows,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--registry", type=Path, default=Path("validation/zoo_registry_baseline_489.json")
    )
    parser.add_argument(
        "--raw", type=Path, default=Path("validation/zoo_benchmark_results.json")
    )
    parser.add_argument(
        "--excluded", type=Path, default=Path("validation/zoo_excluded_nonrobots.json")
    )
    parser.add_argument(
        "--output", type=Path, default=Path("validation/zoo_curated_results.json")
    )
    args = parser.parse_args()
    payload = summarize(args.registry, args.raw, args.excluded)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(payload["counts"], indent=2))


if __name__ == "__main__":
    main()
