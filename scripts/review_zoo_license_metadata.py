"""Make a per-model license disposition inventory for the 489-model baseline."""

from __future__ import annotations

import json
from collections import Counter
from pathlib import Path

from robotdiff.zoo.registry import load_registry

BASELINE = Path("validation/zoo_registry_baseline_489.json")


def classify(license_text: str) -> tuple[str, str]:
    name = license_text.lower()
    if "noncommercial" in name or "non-commercial" in name:
        return "noncommercial", "Do not redistribute in unrestricted model bundles."
    if "universal robots a/s' terms" in name:
        return (
            "ur_graphical_terms",
            "Review model-specific graphical terms before any mesh redistribution.",
        )
    if "khi cad license" in name:
        return "khi_cad_terms", "Review the separate Kawasaki CAD terms for the mesh files."
    if name.startswith("noassertion") or name.startswith("todo"):
        return "missing_declaration", "Find a source or asset license at the pinned revision."
    if name in ("apache license 2.0", "apache2.0", "bsd-3"):
        return (
            "noncanonical_identifier",
            "Confirm the exact license text and asset scope before normalizing.",
        )
    return "custom_or_mixed", "Inspect the pinned license text and per-asset notices."


def main() -> None:
    registry = load_registry(BASELINE)
    rows = []
    for model in registry.models:
        flagged = [rep for rep in model.representations if not rep.redistribution_allowed]
        if not flagged:
            continue
        details = []
        for rep in flagged:
            category, action = classify(rep.asset_license)
            details.append(
                {
                    "representation_id": rep.id,
                    "repository": rep.repository,
                    "revision": rep.revision,
                    "entry_point": rep.entry_point,
                    "model_license_declared": rep.license,
                    "asset_license_declared": rep.asset_license,
                    "existing_blocker": rep.license_blocker,
                    "review_category": category,
                    "disposition": "keep_unbundled_pending_pinned_asset_review",
                    "next_action": action,
                }
            )
        rows.append({"model_id": model.id, "representations": details})
    assert len(rows) == 74
    counts = Counter(rep["review_category"] for row in rows for rep in row["representations"])
    payload = {
        "schema_version": "1.0",
        "source_registry": str(BASELINE),
        "flagged_physical_robots": len(rows),
        "flagged_representations": sum(len(row["representations"]) for row in rows),
        "categories_by_representation": dict(sorted(counts.items())),
        "scope": "Declared license metadata triage; pinned per-asset rights remain open",
        "results": rows,
    }
    Path("validation/zoo_license_review.json").write_text(
        json.dumps(payload, indent=2) + "\n", encoding="utf-8"
    )
    lines = [
        "# Model Zoo license metadata review",
        "",
        "All 74 flagged physical robots (89 representations) in the original",
        "curated registry are inventoried below. This reviews declared metadata",
        "and restrictions; it does not grant redistribution rights. Every flagged",
        "asset remains excluded from packaged artifacts until its pinned",
        "repository and per-asset notices are verified. Full license strings,",
        "revisions, and actions are in `zoo_license_review.json`.",
        "",
        "[Universal Robots](https://github.com/ros-industrial/universal_robot/blob/noetic-devel/README.md)",
        "separates some graphical meshes from BSD/Apache code terms;",
        "[Kawasaki](https://github.com/Kawasaki-Robotics/khi_robot) descriptions",
        "use CAD-derived STL assets. Those source-specific restrictions require",
        "asset-level review.",
        "",
        "| Physical robot | Flagged representations | Review categories |",
        "|---|---:|---|",
    ]
    for row in rows:
        categories = ", ".join(sorted({r["review_category"] for r in row["representations"]}))
        lines.append(f"| `{row['model_id']}` | {len(row['representations'])} | {categories} |")
    Path("validation/ZOO_LICENSE_REVIEW.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(
        json.dumps(
            {
                "models": len(rows),
                "representations": payload["flagged_representations"],
                "categories": counts,
            },
            default=dict,
        )
    )


if __name__ == "__main__":
    main()
