"""Inventory every unresolved or upstream-invalid baseline physical robot."""

from __future__ import annotations

import json
from collections import Counter
from pathlib import Path

from robotdiff.zoo.registry import load_registry
from robotdiff.zoo.schema import ValidationStatus

BASELINE = Path("validation/zoo_registry_baseline_489.json")


def classify(reason: str) -> tuple[str, str]:
    if "HTTP Error 502" in reason or "HTTP Error 503" in reason:
        return (
            "fuel_http_5xx",
            "Retry pinned Fuel version; verify an alternate endpoint before changing source.",
        )
    if "Could not resolve '$(find" in reason:
        return (
            "ros_package_lookup",
            "Resolve the pinned ROS package and includes in an isolated package map.",
        )
    if "Included xacro" in reason:
        return (
            "missing_xacro_include",
            "Locate the pinned include or external package, then retry without editing the model.",
        )
    if "XacroExpansionError" in reason:
        return (
            "xacro_expansion",
            "Inspect the exact macro, argument, and package dependencies at the pinned commit.",
        )
    if "Unexpected character '/' in OpenUSD" in reason:
        return (
            "usd_syntax",
            "Inspect whether this is a valid standalone OpenUSD layer or a test fixture.",
        )
    if "Expected 4 floats" in reason:
        return (
            "color_arity",
            "Check source format rules; retain source-invalid status if malformed.",
        )
    if "XML syntax error" in reason:
        return (
            "xml_syntax",
            "Check XML namespace and comment rules; do not patch benchmark input.",
        )
    if "contains no <model> element" in reason:
        return (
            "world_without_model",
            "Classify the world as outside single-model analysis unless a standalone model exists.",
        )
    if "zero links" in reason:
        return (
            "nonstandalone_fragment",
            "Find a standalone upstream entry point for this robot; do not count a macro alone.",
        )
    if "Invalid kinematic hierarchy" in reason:
        return "invalid_hierarchy", "Inspect the pinned joint graph and reproduce the FK failure."
    return "other", "Inspect the pinned source and reproduce this exact failure."


def main() -> None:
    registry = load_registry(BASELINE)
    rows = []
    for model in registry.models:
        if model.validation_status not in (
            ValidationStatus.UNRESOLVED,
            ValidationStatus.UPSTREAM_INVALID,
        ):
            continue
        reps = []
        for rep in model.representations:
            if rep.validation.status != model.validation_status:
                continue
            reason = rep.validation.reason or "No reason recorded"
            category, action = classify(reason)
            reps.append(
                {
                    "representation_id": rep.id,
                    "repository": rep.repository,
                    "revision": rep.revision,
                    "entry_point": rep.entry_point,
                    "license": rep.license,
                    "failure_category": category,
                    "reason": reason,
                    "next_action": action,
                }
            )
        rows.append(
            {
                "model_id": model.id,
                "status": str(model.validation_status),
                "representations": reps,
            }
        )
    assert len(rows) == 66
    counts = Counter(rep["failure_category"] for row in rows for rep in row["representations"])
    payload = {
        "schema_version": "1.0",
        "source_registry": str(BASELINE),
        "physical_robots": len(rows),
        "failure_categories_by_representation": dict(sorted(counts.items())),
        "results": rows,
    }
    Path("validation/zoo_failure_triage.json").write_text(
        json.dumps(payload, indent=2) + "\n", encoding="utf-8"
    )
    lines = [
        "# Baseline Zoo failure triage",
        "",
        "This inventory preserves all 53 unresolved and 13 upstream-invalid physical",
        "robots from the original curated 489-model benchmark. Categories are",
        "diagnostic leads, not claims that a source has been fixed or revalidated.",
        "Full errors, pinned revisions, and actions are in `zoo_failure_triage.json`.",
        "",
        "| Model | Status | Category | Pinned entry |",
        "|---|---|---|---|",
    ]
    for row in rows:
        for rep in row["representations"]:
            lines.append(
                f"| `{row['model_id']}` | {row['status']} | "
                f"{rep['failure_category']} | `{rep['entry_point']}` |"
            )
    Path("validation/ZOO_FAILURE_TRIAGE.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(json.dumps({"physical_robots": len(rows), "categories": counts}, default=dict))


if __name__ == "__main__":
    main()
