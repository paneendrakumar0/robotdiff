"""Check that curated Zoo counts retain every physical representation result."""

from __future__ import annotations

import runpy
from pathlib import Path


def test_curated_results_reconcile_raw_benchmark_and_aliases() -> None:
    root = Path(__file__).resolve().parents[1]
    module = runpy.run_path(str(root / "scripts/summarize_zoo_results.py"))
    payload = module["summarize"](
        root / "validation/zoo_registry_baseline_489.json",
        root / "validation/zoo_benchmark_results.json",
        root / "validation/zoo_excluded_nonrobots.json",
    )
    counts = payload["counts"]
    assert counts["physical_robots"] == 489
    assert counts["representations"] == len(payload["results"]) == 634
    assert counts["not_run"] == 0
    assert counts["downloaded_physical_robots"] >= counts["parsed_physical_robots"]
    assert counts["parsed_physical_robots"] >= counts["rendered_physical_robots"]
    assert sum("source_model_id" in row for row in payload["results"]) == 2
