"""Conservative, opt-in interpretation of a model diff."""

from __future__ import annotations

import json

from robotdiff.diff_engine import DiffReport


def engineering_impact(report: DiffReport) -> dict[str, object]:
    """Separate observed changes, calculations, estimates, and possible consequences.

    Consequences are review prompts, never claims about a physical robot.
    """
    structural = {
        "added_links": [link.name for link in report.added_links],
        "removed_links": [link.name for link in report.removed_links],
        "modified_links": [link.name for link in report.modified_links],
        "added_joints": [joint.name for joint in report.added_joints],
        "removed_joints": [joint.name for joint in report.removed_joints],
        "modified_joints": [joint.name for joint in report.modified_joints],
    }
    calculated = {
        "mass_delta_kg": report.mass_delta_kg,
        "com_shift_mm": report.com_shift_mm,
        "reach_delta_mm": report.reach_delta_mm,
        "dof_delta": report.dof_delta,
    }
    approximations: list[str] = []
    if report.sweep_diff is not None:
        approximations.append(
            "Workspace volume and peak gravity load are sampled estimates; "
            "the sample does not establish global extrema."
        )
    if report.collision_diff is not None:
        approximations.append(
            "Self-collision uses convex geometry approximations and the evaluated pose."
        )
    consequences: list[str] = []
    if abs(report.mass_delta_kg) > 1e-9 or report.com_shift_mm > 1e-6:
        consequences.append(
            "Review actuator loading and payload assumptions for the changed mass distribution."
        )
    if report.modified_joints or report.added_joints or report.removed_joints:
        consequences.append("Review motion planning and control configuration for changed joints.")
    if report.collision_diff is not None and report.collision_diff.new_pairs:
        consequences.append(
            "Review reported contact pairs with full geometry and representative poses."
        )
    return {
        "schema_version": "1.0",
        "verified_structural_changes": structural,
        "calculated_physical_changes": calculated,
        "numerical_approximations": approximations,
        "potential_engineering_consequences": consequences,
        "unsupported_conclusions": [
            "Controller stability has not been established.",
            "Physical safety has not been established.",
            "Hardware compatibility has not been established.",
        ],
        "input_warnings": [str(w) for w in (*report.old_warnings, *report.new_warnings)],
    }


def format_engineering_impact(report: DiffReport) -> str:
    """Return the optional impact report as stable, machine-readable JSON."""
    return json.dumps(engineering_impact(report), indent=2) + "\n"
