"""Join the immutable benchmark manifest to measured outcomes and classify evidence."""

from __future__ import annotations

import json
import sys
from pathlib import Path

STATUSES = {
    "PASS",
    "FAIL",
    "EXPECTED_NON_STANDALONE",
    "MISSING_DEPENDENCY",
    "UNSUPPORTED",
    "NOT_RUN",
    "INFRASTRUCTURE_ERROR",
}


def classify(item: dict[str, object], measured: dict[str, object] | None) -> tuple[str, str]:
    """Classify only what the recorded outcome supports."""
    if measured is None:
        return "NOT_RUN", "No worker result recorded"
    error = str(measured.get("error", ""))
    model = str(item["model"])
    if any("unsupported_closed_loop_articulation" in str(w) for w in measured.get("warnings", [])):
        return "UNSUPPORTED", "Closed-loop OpenUSD articulation; tree-based calculations incomplete"
    if any("unsupported_multi_parent_articulation" in str(w) for w in measured.get("warnings", [])):
        return "UNSUPPORTED", "OpenUSD link has multiple parent joints"
    if any("unsupported_multi_model_world" in str(w) for w in measured.get("warnings", [])):
        return "UNSUPPORTED", "SDF world has multiple models; only one was analyzed"
    if model.endswith(".usda") and measured.get("joints") == 0 and measured.get("links") == 1:
        return "EXPECTED_NON_STANDALONE", "Generic USD stage has no robot articulation"
    if "/assets/" in model and model.endswith(".xml") and measured.get("joints") == 0:
        return "EXPECTED_NON_STANDALONE", "MJCF asset fragment has no actuated robot"
    if model.endswith("filtered_cartesian_actuators.xml") and measured.get("joints") == 0:
        return "EXPECTED_NON_STANDALONE", "MJCF actuator fragment has no robot joints"
    if measured.get("parse_success") and measured.get("render_success"):
        return "PASS", "Parsed, audited, and rendered"
    if "No robot links" in error and "/inc/" in model and model.endswith(".xacro"):
        return "EXPECTED_NON_STANDALONE", "Upstream Xacro macro library has no robot links"
    if "MJCF file is missing <worldbody>" in error:
        return "EXPECTED_NON_STANDALONE", "MJCF actuator or keyframe fragment has no worldbody"
    if "SDF document contains no <model> element" in error:
        return "EXPECTED_NON_STANDALONE", "SDF plugin or world fragment has no robot model"
    if "Undefined xacro arg 'robot_model'" in error:
        return "MISSING_DEPENDENCY", "Requires the caller to supply robot_model Xacro argument"
    if any(token in error for token in ("Source download failed", "timed out", "TimeoutExpired")):
        return "INFRASTRUCTURE_ERROR", error
    if any(token in error for token in ("File does not exist", "file not found")):
        return "MISSING_DEPENDENCY", error
    if "UnsupportedFormatError" in error:
        return "UNSUPPORTED", error
    if model.endswith("shot.usda") and "Expected metadata key" in error:
        return "UNSUPPORTED", "General OpenUSD composition stage exceeds the supported USD subset"
    if "No robot links" in error:
        return "FAIL", "Zero links; standalone status requires upstream inspection"
    return "FAIL", error or str(measured.get("render_error", "Unknown failure"))


def normalize(manifest_path: Path, results_path: Path, output_path: Path) -> None:
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    results = json.loads(results_path.read_text(encoding="utf-8"))
    by_key = {(r["repository"], r["commit"], r["model"]): r for r in results}
    if len(by_key) != len(results):
        raise ValueError("Duplicate measured result keys")
    rows = []
    for item in manifest:
        key = (item["repository"], item["commit"], item["model"])
        measured = by_key.pop(key, None)
        status, reason = classify(item, measured)
        rows.append({**item, "status": status, "reason": reason, "measured": measured})
    if by_key:
        raise ValueError(f"Results contain {len(by_key)} entries absent from the manifest")
    output_path.write_text(json.dumps(rows, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    if len(sys.argv) != 4:
        raise SystemExit("Usage: normalize_benchmark.py manifest.json results.json normalized.json")
    normalize(*(Path(arg) for arg in sys.argv[1:]))
