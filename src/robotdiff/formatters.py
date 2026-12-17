"""Terminal (Rich), GitHub-flavored Markdown, and JSON formatters for DiffReport."""

from __future__ import annotations

import json
import math
from enum import StrEnum
from io import StringIO
from typing import Any

import numpy as np
from numpy.typing import NDArray
from rich import box
from rich.console import Console
from rich.panel import Panel
from rich.table import Table
from rich.text import Text

from robotdiff.diff_engine import DiffReport, JointDiff, LinkDiff, Regression, Severity
from robotdiff.models import Joint, Link


class OutputFormat(StrEnum):
    """Supported report output formats."""

    TERMINAL = "terminal"
    MARKDOWN = "markdown"
    JSON = "json"


def format_report(report: DiffReport, fmt: OutputFormat | str) -> str:
    """Format a DiffReport as terminal text, GitHub Markdown, or JSON."""
    out_fmt = OutputFormat(fmt)
    if out_fmt == OutputFormat.TERMINAL:
        return format_terminal(report, color=False)
    if out_fmt == OutputFormat.MARKDOWN:
        return format_markdown(report)
    return format_json(report)


def render_terminal(report: DiffReport, *, console: Console | None = None) -> None:
    """Render a color-coded Rich DiffReport to a Console."""
    con = console if console is not None else Console()

    if report.has_errors:
        status_label = (
            f"[bold red]FAIL ({report.error_count} error(s), "
            f"{report.warning_count} warning(s))[/]"
        )
        border_style = "red"
    elif report.warning_count > 0:
        status_label = f"[bold yellow]PASS WITH WARNINGS ({report.warning_count} warning(s))[/]"
        border_style = "yellow"
    else:
        status_label = "[bold green]PASS (no physical regressions)[/]"
        border_style = "green"

    pose_line = (
        f"\nPose: [cyan]{', '.join(f'{k}={v:.4g}' for k, v in report.joint_positions.items())}[/]"
        if report.joint_positions
        else ""
    )
    banner_body = (
        f"[bold cyan]{report.old_name}[/] ([dim]{report.old_format}[/])  ->  "
        f"[bold cyan]{report.new_name}[/] ([dim]{report.new_format}[/])\n"
        f"Status: {status_label}{pose_line}\n"
        f"Links: [green]+{len(report.added_links)}[/] "
        f"[red]-{len(report.removed_links)}[/] "
        f"[yellow]~{len(report.modified_links)}[/] "
        f"[dim](={report.unchanged_links_count})[/]   |   "
        f"Joints: [green]+{len(report.added_joints)}[/] "
        f"[red]-{len(report.removed_joints)}[/] "
        f"[yellow]~{len(report.modified_joints)}[/] "
        f"[dim](={report.unchanged_joints_count})[/]"
    )
    con.print(Panel(banner_body, title="[bold]robotdiff Summary[/]", border_style=border_style))

    # Mechanical & Kinematic Summary Table
    kin_table = Table(
        title="Mechanical & Kinematic Summary",
        box=box.ROUNDED,
        show_header=True,
        header_style="bold magenta",
    )
    kin_table.add_column("Metric", style="bold")
    kin_table.add_column("Old", justify="right")
    kin_table.add_column("New", justify="right")
    kin_table.add_column("Delta", justify="right")

    mass_delta_str = _fmt_signed(report.mass_delta_kg, precision=4, suffix=" kg")
    if report.mass_delta_pct is not None:
        mass_delta_str += f" ({report.mass_delta_pct:+.2f}%)"

    kin_table.add_row(
        "Total Mass",
        f"{report.mass_old_kg:.4f} kg",
        f"{report.mass_new_kg:.4f} kg",
        _colorize_delta(mass_delta_str, report.mass_delta_kg),
    )
    kin_table.add_row(
        "World CoM (m)",
        _fmt_vec3(report.com_old_m, 4),
        _fmt_vec3(report.com_new_m, 4),
        f"{_fmt_vec3(report.com_shift_vec_m, 4, signed=True)}\n({report.com_shift_mm:.2f} mm)",
    )
    kin_table.add_row(
        "Workspace Reach",
        f"{report.reach_old_mm:.2f} mm",
        f"{report.reach_new_mm:.2f} mm",
        _colorize_delta(
            _fmt_signed(report.reach_delta_mm, precision=2, suffix=" mm"),
            report.reach_delta_mm,
        ),
    )

    bbox_old_span = report.old_kinematics.bbox_max_m - report.old_kinematics.bbox_min_m
    bbox_new_span = report.new_kinematics.bbox_max_m - report.new_kinematics.bbox_min_m
    kin_table.add_row(
        "Bounding Box Span (m)",
        _fmt_dims(bbox_old_span),
        _fmt_dims(bbox_new_span),
        _fmt_dims(bbox_new_span - bbox_old_span, signed=True),
    )
    kin_table.add_row(
        "Principal Inertia (kg·m²)",
        _fmt_vec3(report.principal_inertia_old, 5),
        _fmt_vec3(report.principal_inertia_new, 5),
        _fmt_vec3(report.principal_inertia_delta, 5, signed=True),
    )
    kin_table.add_row(
        "DOF Count",
        str(report.dof_old),
        str(report.dof_new),
        _colorize_delta(f"{report.dof_delta:+d}", float(report.dof_delta)),
    )
    if report.collision_diff is not None and (
        report.collision_diff.old_min_clearance_m is not None
        or report.collision_diff.new_min_clearance_m is not None
    ):
        old_clr = report.collision_diff.old_min_clearance_m
        new_clr = report.collision_diff.new_min_clearance_m
        old_s = _fmt_clearance_mm(old_clr)
        new_s = _fmt_clearance_mm(new_clr)
        if old_clr is not None and new_clr is not None:
            delta_mm = (new_clr - old_clr) * 1000.0
            delta_s = _colorize_delta(f"{delta_mm:+.2f} mm", delta_mm)
        else:
            delta_s = "-"
        kin_table.add_row("Min Link Clearance", old_s, new_s, delta_s)
    con.print(kin_table)

    # Links Table
    if report.added_links or report.removed_links or report.modified_links:
        link_table = Table(
            title="Link Changes",
            box=box.ROUNDED,
            show_header=True,
            header_style="bold blue",
        )
        link_table.add_column("Change", width=10)
        link_table.add_column("Link", style="bold")
        link_table.add_column("Mass", justify="right")
        link_table.add_column("CoM Shift", justify="right")
        link_table.add_column("Details")

        for link in report.added_links:
            link_table.add_row(
                "[green]ADDED[/]",
                link.name,
                f"{link.mass:.4f} kg",
                "-",
                _summarize_new_link(link),
            )
        for link in report.removed_links:
            link_table.add_row(
                "[red]REMOVED[/]",
                link.name,
                f"{link.mass:.4f} kg",
                "-",
                "Link removed",
            )
        for ldiff in report.modified_links:
            mass_str = f"{ldiff.mass_old:.4f} -> {ldiff.mass_new:.4f} kg"
            if abs(ldiff.mass_delta) > 1e-9:
                mass_str += f" ({ldiff.mass_delta:+.4f})"
            details = _summarize_link_diff(ldiff)
            link_table.add_row(
                "[yellow]MODIFIED[/]",
                ldiff.name,
                mass_str,
                f"{ldiff.com_shift_mm:.2f} mm",
                details,
            )
        con.print(link_table)

    # Joints Table
    if report.added_joints or report.removed_joints or report.modified_joints:
        joint_table = Table(
            title="Joint Changes",
            box=box.ROUNDED,
            show_header=True,
            header_style="bold blue",
        )
        joint_table.add_column("Change", width=10)
        joint_table.add_column("Joint", style="bold")
        joint_table.add_column("Type")
        joint_table.add_column("Origin Shift", justify="right")
        joint_table.add_column("Details")

        for joint in report.added_joints:
            joint_table.add_row(
                "[green]ADDED[/]",
                f"{joint.name} ({joint.parent} -> {joint.child})",
                str(joint.joint_type),
                "-",
                _summarize_new_joint(joint),
            )
        for joint in report.removed_joints:
            joint_table.add_row(
                "[red]REMOVED[/]",
                f"{joint.name} ({joint.parent} -> {joint.child})",
                str(joint.joint_type),
                "-",
                "Joint removed",
            )
        for jdiff in report.modified_joints:
            shift_parts = [f"{jdiff.origin_shift_mm:.2f} mm"]
            if jdiff.origin_rotation_deg > 1e-4:
                shift_parts.append(f"{jdiff.origin_rotation_deg:.2f}°")
            jtype_str = (
                f"{jdiff.joint_type_changed[0]} -> {jdiff.joint_type_changed[1]}"
                if jdiff.joint_type_changed is not None
                else (jdiff.joint_type_new or "-")
            )
            joint_table.add_row(
                "[yellow]MODIFIED[/]",
                jdiff.name,
                jtype_str,
                " / ".join(shift_parts),
                _summarize_joint_diff(jdiff),
            )
        con.print(joint_table)

    # Static Gravity Torque Table
    if report.gravity_diffs:
        grav_table = Table(
            title="Static Gravity Torque & Effort Utilization",
            box=box.ROUNDED,
            show_header=True,
            header_style="bold cyan",
        )
        grav_table.add_column("Joint", style="bold", no_wrap=True)
        grav_table.add_column("Old Load", justify="right")
        grav_table.add_column("New Load", justify="right")
        grav_table.add_column("Delta", justify="right")
        grav_table.add_column("Effort Limit", justify="right")
        grav_table.add_column("Utilization", justify="right", no_wrap=True)

        for gd in report.gravity_diffs:
            old_s = f"{gd.torque_old:.3f} {gd.unit}" if gd.torque_old is not None else "-"
            new_s = f"{gd.torque_new:.3f} {gd.unit}" if gd.torque_new is not None else "-"
            delta_s = (
                f"{gd.torque_delta:+.3f} {gd.unit}" if gd.torque_delta is not None else "-"
            )
            eff_s = f"{gd.effort_new:.2f} {gd.unit}" if gd.effort_new is not None else "-"
            util_s = _fmt_utilization_rich(gd.utilization_old_pct, gd.utilization_new_pct)
            grav_table.add_row(gd.joint_name, old_s, new_s, delta_s, eff_s, util_s)
        con.print(grav_table)

    # Self-Collision Table
    if report.collision_diff is not None and (
        report.collision_diff.new_pairs
        or report.collision_diff.resolved_pairs
        or report.collision_diff.existing_pairs
    ):
        col_table = Table(
            title="Self-Collision Check",
            box=box.ROUNDED,
            show_header=True,
            header_style="bold red",
        )
        col_table.add_column("Status", no_wrap=True)
        col_table.add_column("Link A", style="bold")
        col_table.add_column("Link B", style="bold")

        for pair in report.collision_diff.new_pairs:
            col_table.add_row("[bold red]NEW COLLISION[/]", pair.link_a, pair.link_b)
        for pair in report.collision_diff.resolved_pairs:
            col_table.add_row("[green]RESOLVED[/]", pair.link_a, pair.link_b)
        for pair in report.collision_diff.existing_pairs:
            col_table.add_row("[yellow]PRE-EXISTING[/]", pair.link_a, pair.link_b)
        con.print(col_table)

    # Regressions Table
    if report.regressions:
        reg_table = Table(
            title="Physical Regressions & Warnings",
            box=box.ROUNDED,
            show_header=True,
            header_style="bold red",
        )
        reg_table.add_column("Severity", no_wrap=True)
        reg_table.add_column("Code", style="dim", no_wrap=True)
        reg_table.add_column("Target", style="bold", no_wrap=True)
        reg_table.add_column("Message")

        for reg in report.regressions:
            sev_txt = (
                "[bold red]ERROR[/]" if reg.severity == Severity.ERROR else "[yellow]WARNING[/]"
            )
            reg_table.add_row(sev_txt, reg.code, reg.target or "-", reg.message)
        con.print(reg_table)
    else:
        con.print(Text("No physical regressions detected.", style="bold green"))


def format_terminal(report: DiffReport, *, width: int = 110, color: bool = False) -> str:
    """Render terminal output into a plain or ANSI-colored string."""
    buf = StringIO()
    con = Console(
        file=buf,
        width=width,
        no_color=not color,
        force_terminal=color,
        color_system="standard" if color else None,
    )
    render_terminal(report, console=con)
    return buf.getvalue()


def format_markdown(report: DiffReport) -> str:
    """Format a DiffReport as GitHub-flavored Markdown for PR comments."""
    lines: list[str] = []
    if report.has_errors:
        badge = f"FAIL ({report.error_count} error(s), {report.warning_count} warning(s))"
    elif report.warning_count > 0:
        badge = f"PASS WITH WARNINGS ({report.warning_count} warning(s))"
    else:
        badge = "PASS (no physical regressions)"

    lines.append(f"## robotdiff Report: `{report.old_name}` -> `{report.new_name}`")
    lines.append("")
    lines.append(
        f"**Formats:** `{report.old_format}` -> `{report.new_format}` | **Status:** {badge}"
    )
    check_parts: list[str] = []
    if report.collision_diff is not None:
        cd = report.collision_diff
        if cd.new_pairs:
            check_parts.append(f"Self-collisions: FAIL ({len(cd.new_pairs)} new)")
        elif cd.existing_pairs:
            check_parts.append(f"Self-collisions: WARN ({len(cd.existing_pairs)} pre-existing)")
        elif cd.resolved_pairs:
            check_parts.append(f"Self-collisions: PASS ({len(cd.resolved_pairs)} resolved)")
        else:
            check_parts.append("Self-collisions: PASS (0 pairs)")
    if report.policy_source:
        breached = any(r.code == "policy_budget_exceeded" for r in report.regressions)
        pol_state = "FAIL (budget exceeded)" if breached else "PASS"
        check_parts.append(f"Policy (`{report.policy_source}`): {pol_state}")
    if check_parts:
        lines.append(f"**Checks:** {' | '.join(check_parts)}")
    if report.joint_positions:
        pose_desc = ", ".join(f"`{k}={v:.4g}`" for k, v in report.joint_positions.items())
        lines.append(f"**Pose:** {pose_desc}")
    lines.append("")

    lines.append("### Summary")
    lines.append("")
    lines.append("| Metric | Old | New | Delta |")
    lines.append("| :--- | ---: | ---: | ---: |")

    mass_delta = f"{report.mass_delta_kg:+.4f} kg"
    if report.mass_delta_pct is not None:
        mass_delta += f" ({report.mass_delta_pct:+.2f}%)"
    lines.append(
        f"| **Total Mass** | {report.mass_old_kg:.4f} kg | {report.mass_new_kg:.4f} kg | "
        f"{mass_delta} |"
    )
    lines.append(
        f"| **World CoM (m)** | `{_fmt_vec3(report.com_old_m, 4)}` | "
        f"`{_fmt_vec3(report.com_new_m, 4)}` | "
        f"`{_fmt_vec3(report.com_shift_vec_m, 4, signed=True)}` "
        f"(**{report.com_shift_mm:.2f} mm**) |"
    )
    lines.append(
        f"| **Workspace Reach** | {report.reach_old_mm:.2f} mm | {report.reach_new_mm:.2f} mm | "
        f"{report.reach_delta_mm:+.2f} mm |"
    )
    lines.append(
        f"| **Principal Inertia (kg·m²)** | `{_fmt_vec3(report.principal_inertia_old, 5)}` | "
        f"`{_fmt_vec3(report.principal_inertia_new, 5)}` | "
        f"`{_fmt_vec3(report.principal_inertia_delta, 5, signed=True)}` |"
    )
    lines.append(f"| **DOFs** | {report.dof_old} | {report.dof_new} | {report.dof_delta:+d} |")
    if report.collision_diff is not None and (
        report.collision_diff.old_min_clearance_m is not None
        or report.collision_diff.new_min_clearance_m is not None
    ):
        old_clr = report.collision_diff.old_min_clearance_m
        new_clr = report.collision_diff.new_min_clearance_m
        old_s = _fmt_clearance_mm(old_clr)
        new_s = _fmt_clearance_mm(new_clr)
        if old_clr is not None and new_clr is not None:
            delta_s = f"{(new_clr - old_clr) * 1000.0:+.2f} mm"
        else:
            delta_s = "-"
        lines.append(f"| **Min Link Clearance** | {old_s} | {new_s} | {delta_s} |")
    lines.append("")

    if report.gravity_diffs:
        lines.append("### Static Gravity Torque")
        lines.append("")
        lines.append("| Joint | Old | New | Delta | Effort Limit | Utilization |")
        lines.append("| :--- | ---: | ---: | ---: | ---: | ---: |")
        for gd in report.gravity_diffs:
            old_s = f"{gd.torque_old:.3f} {gd.unit}" if gd.torque_old is not None else "-"
            new_s = f"{gd.torque_new:.3f} {gd.unit}" if gd.torque_new is not None else "-"
            delta_s = (
                f"{gd.torque_delta:+.3f} {gd.unit}" if gd.torque_delta is not None else "-"
            )
            eff_s = f"{gd.effort_new:.2f} {gd.unit}" if gd.effort_new is not None else "-"
            if gd.utilization_new_pct is not None:
                if gd.utilization_old_pct is not None:
                    util_s = f"{gd.utilization_old_pct:.1f}% -> {gd.utilization_new_pct:.1f}%"
                else:
                    util_s = f"{gd.utilization_new_pct:.1f}%"
            else:
                util_s = "-"
            lines.append(
                f"| `{gd.joint_name}` | {old_s} | {new_s} | {delta_s} | {eff_s} | {util_s} |"
            )
        lines.append("")

    if report.collision_diff is not None and (
        report.collision_diff.new_pairs
        or report.collision_diff.resolved_pairs
        or report.collision_diff.existing_pairs
    ):
        lines.append("### Self-Collision Check")
        lines.append("")
        lines.append("| Status | Link A | Link B |")
        lines.append("| :--- | :--- | :--- |")
        for pair in report.collision_diff.new_pairs:
            lines.append(f"| NEW COLLISION | `{pair.link_a}` | `{pair.link_b}` |")
        for pair in report.collision_diff.resolved_pairs:
            lines.append(f"| RESOLVED | `{pair.link_a}` | `{pair.link_b}` |")
        for pair in report.collision_diff.existing_pairs:
            lines.append(f"| PRE-EXISTING | `{pair.link_a}` | `{pair.link_b}` |")
        lines.append("")

    if report.regressions:
        alert_kind = "CAUTION" if report.has_errors else "WARNING"
        lines.append(f"> [!{alert_kind}]")
        lines.append(
            f"> Detected {report.error_count} error(s) and {report.warning_count} warning(s)."
        )
        lines.append("")
        lines.append("### Physical Regressions & Warnings")
        lines.append("")
        lines.append("| Severity | Code | Target | Message |")
        lines.append("| :--- | :--- | :--- | :--- |")
        for reg in report.regressions:
            sev_label = "ERROR" if reg.severity == Severity.ERROR else "WARNING"
            lines.append(
                f"| {sev_label} | `{reg.code}` | `{reg.target or '-'}` | {reg.message} |"
            )
        lines.append("")

    total_link_changes = (
        len(report.added_links) + len(report.removed_links) + len(report.modified_links)
    )
    lines.append("<details>")
    lines.append(
        f"<summary>Link Changes (+{len(report.added_links)} / -{len(report.removed_links)} / "
        f"~{len(report.modified_links)}, unchanged={report.unchanged_links_count})</summary>"
    )
    lines.append("")
    if total_link_changes == 0:
        lines.append("No per-link changes detected.")
    else:
        lines.append("| Change | Link | Mass | CoM Shift | Details |")
        lines.append("| :--- | :--- | ---: | ---: | :--- |")
        for link in report.added_links:
            lines.append(
                f"| ADDED | `{link.name}` | {link.mass:.4f} kg | - | {_summarize_new_link(link)} |"
            )
        for link in report.removed_links:
            lines.append(
                f"| REMOVED | `{link.name}` | {link.mass:.4f} kg | - | Link removed |"
            )
        for ldiff in report.modified_links:
            mass_cell = f"{ldiff.mass_old:.4f} → {ldiff.mass_new:.4f} kg"
            if abs(ldiff.mass_delta) > 1e-9:
                mass_cell += f" ({ldiff.mass_delta:+.4f})"
            lines.append(
                f"| MODIFIED | `{ldiff.name}` | {mass_cell} | {ldiff.com_shift_mm:.2f} mm | "
                f"{_summarize_link_diff(ldiff)} |"
            )
    lines.append("")
    lines.append("</details>")
    lines.append("")

    total_joint_changes = (
        len(report.added_joints) + len(report.removed_joints) + len(report.modified_joints)
    )
    lines.append("<details>")
    lines.append(
        f"<summary>Joint Changes (+{len(report.added_joints)} / -{len(report.removed_joints)} / "
        f"~{len(report.modified_joints)}, unchanged={report.unchanged_joints_count})</summary>"
    )
    lines.append("")
    if total_joint_changes == 0:
        lines.append("No per-joint changes detected.")
    else:
        lines.append("| Change | Joint | Origin Shift | Details |")
        lines.append("| :--- | :--- | ---: | :--- |")
        for joint in report.added_joints:
            lines.append(
                f"| ADDED | `{joint.name}` ({joint.parent} → {joint.child}) | - | "
                f"{_summarize_new_joint(joint)} |"
            )
        for joint in report.removed_joints:
            lines.append(
                f"| REMOVED | `{joint.name}` ({joint.parent} → {joint.child}) | - | Joint removed |"
            )
        for jdiff in report.modified_joints:
            shift_cell = f"{jdiff.origin_shift_mm:.2f} mm"
            if jdiff.origin_rotation_deg > 1e-4:
                shift_cell += f" / {jdiff.origin_rotation_deg:.2f}°"
            lines.append(
                f"| MODIFIED | `{jdiff.name}` | {shift_cell} | {_summarize_joint_diff(jdiff)} |"
            )
    lines.append("")
    lines.append("</details>")

    return "\n".join(lines) + "\n"


def format_json(report: DiffReport) -> str:
    """Serialize a DiffReport into deterministic JSON."""
    payload: dict[str, Any] = {
        "schema_version": "1.0",
        "old_name": report.old_name,
        "new_name": report.new_name,
        "old_format": report.old_format,
        "new_format": report.new_format,
        "policy_source": report.policy_source,
        "has_errors": report.has_errors,
        "error_count": report.error_count,
        "warning_count": report.warning_count,
        "summary": {
            "mass_old_kg": report.mass_old_kg,
            "mass_new_kg": report.mass_new_kg,
            "mass_delta_kg": report.mass_delta_kg,
            "mass_delta_pct": report.mass_delta_pct,
            "com_old_m": report.com_old_m.tolist(),
            "com_new_m": report.com_new_m.tolist(),
            "com_shift_vec_m": report.com_shift_vec_m.tolist(),
            "com_shift_mm": report.com_shift_mm,
            "reach_old_mm": report.reach_old_mm,
            "reach_new_mm": report.reach_new_mm,
            "reach_delta_mm": report.reach_delta_mm,
            "inertia_total_old": report.inertia_total_old.tolist(),
            "inertia_total_new": report.inertia_total_new.tolist(),
            "inertia_total_delta": report.inertia_total_delta.tolist(),
            "principal_inertia_old": report.principal_inertia_old.tolist(),
            "principal_inertia_new": report.principal_inertia_new.tolist(),
            "principal_inertia_delta": report.principal_inertia_delta.tolist(),
            "dof_old": report.dof_old,
            "dof_new": report.dof_new,
            "dof_delta": report.dof_delta,
            "bbox_old_min_m": report.old_kinematics.bbox_min_m.tolist(),
            "bbox_old_max_m": report.old_kinematics.bbox_max_m.tolist(),
            "bbox_new_min_m": report.new_kinematics.bbox_min_m.tolist(),
            "bbox_new_max_m": report.new_kinematics.bbox_max_m.tolist(),
        },
        "links": {
            "added": [link.name for link in report.added_links],
            "removed": [link.name for link in report.removed_links],
            "unchanged_count": report.unchanged_links_count,
            "modified": [
                {
                    "name": d.name,
                    "mass_old": d.mass_old,
                    "mass_new": d.mass_new,
                    "mass_delta": d.mass_delta,
                    "mass_delta_pct": d.mass_delta_pct,
                    "com_old": d.com_old.tolist(),
                    "com_new": d.com_new.tolist(),
                    "com_shift_mm": d.com_shift_mm,
                    "inertia_changed": d.inertia_changed,
                    "principal_inertia_old": d.principal_inertia_old.tolist(),
                    "principal_inertia_new": d.principal_inertia_new.tolist(),
                    "visual_changes": d.visual_changes,
                    "collision_changes": d.collision_changes,
                }
                for d in report.modified_links
            ],
        },
        "joints": {
            "added": [joint.name for joint in report.added_joints],
            "removed": [joint.name for joint in report.removed_joints],
            "unchanged_count": report.unchanged_joints_count,
            "modified": [
                {
                    "name": d.name,
                    "changed_fields": d.changed_fields,
                    "joint_type_changed": list(d.joint_type_changed)
                    if d.joint_type_changed
                    else None,
                    "parent_changed": list(d.parent_changed) if d.parent_changed else None,
                    "child_changed": list(d.child_changed) if d.child_changed else None,
                    "origin_shift_mm": d.origin_shift_mm,
                    "origin_rotation_deg": d.origin_rotation_deg,
                    "axis_angle_deg": d.axis_angle_deg,
                    "lower_old": d.lower_old,
                    "lower_new": d.lower_new,
                    "upper_old": d.upper_old,
                    "upper_new": d.upper_new,
                    "effort_old": d.effort_old,
                    "effort_new": d.effort_new,
                    "velocity_old": d.velocity_old,
                    "velocity_new": d.velocity_new,
                    "damping_old": d.damping_old,
                    "damping_new": d.damping_new,
                    "friction_old": d.friction_old,
                    "friction_new": d.friction_new,
                }
                for d in report.modified_joints
            ],
        },
        "joint_positions": report.joint_positions,
        "gravity_torques": [
            {
                "joint_name": g.joint_name,
                "joint_type": g.joint_type,
                "unit": g.unit,
                "torque_old": g.torque_old,
                "torque_new": g.torque_new,
                "torque_delta": g.torque_delta,
                "effort_old": g.effort_old,
                "effort_new": g.effort_new,
                "utilization_old_pct": g.utilization_old_pct,
                "utilization_new_pct": g.utilization_new_pct,
                "downstream_mass_old_kg": g.downstream_mass_old_kg,
                "downstream_mass_new_kg": g.downstream_mass_new_kg,
            }
            for g in report.gravity_diffs
        ],
        "self_collisions": (
            None
            if report.collision_diff is None
            else {
                "new_pairs": [
                    {
                        "link_a": p.link_a,
                        "link_b": p.link_b,
                        "min_distance_mm": p.min_distance_m * 1000.0,
                    }
                    for p in report.collision_diff.new_pairs
                ],
                "resolved_pairs": [
                    {
                        "link_a": p.link_a,
                        "link_b": p.link_b,
                        "min_distance_mm": p.min_distance_m * 1000.0,
                    }
                    for p in report.collision_diff.resolved_pairs
                ],
                "existing_pairs": [
                    {
                        "link_a": p.link_a,
                        "link_b": p.link_b,
                        "min_distance_mm": p.min_distance_m * 1000.0,
                    }
                    for p in report.collision_diff.existing_pairs
                ],
                "old_min_clearance_mm": (
                    report.collision_diff.old_min_clearance_m * 1000.0
                    if report.collision_diff.old_min_clearance_m is not None
                    else None
                ),
                "new_min_clearance_mm": (
                    report.collision_diff.new_min_clearance_m * 1000.0
                    if report.collision_diff.new_min_clearance_m is not None
                    else None
                ),
            }
        ),
        "regressions": [
            {
                "severity": str(r.severity),
                "code": r.code,
                "target": r.target,
                "target_kind": r.target_kind,
                "message": r.message,
            }
            for r in report.regressions
        ],
        "warnings": {
            "old": [
                {"code": w.code, "line": w.line, "link_name": w.link_name, "message": w.message}
                for w in report.old_warnings
            ],
            "new": [
                {"code": w.code, "line": w.line, "link_name": w.link_name, "message": w.message}
                for w in report.new_warnings
            ],
        },
    }
    return json.dumps(payload, indent=2) + "\n"


def _fmt_clearance_mm(clearance_m: float | None) -> str:
    if clearance_m is None:
        return "-"
    if clearance_m <= 1e-9:
        return "0.00 mm (COLLISION)"
    return f"{clearance_m * 1000.0:.2f} mm"


def _fmt_utilization_rich(old_pct: float | None, new_pct: float | None) -> str:
    if new_pct is None:
        return "-"
    txt = f"{old_pct:.1f}% -> {new_pct:.1f}%" if old_pct is not None else f"{new_pct:.1f}%"
    if new_pct > 100.0:
        return f"[bold red]{txt}[/]"
    if new_pct > 85.0:
        return f"[yellow]{txt}[/]"
    return f"[green]{txt}[/]"


def _fmt_vec3(vec: NDArray[np.float64], precision: int = 4, *, signed: bool = False) -> str:
    fmt = f"{{:+.{precision}f}}" if signed else f"{{:.{precision}f}}"
    return "[" + ", ".join(fmt.format(float(v)) for v in vec) + "]"


def _fmt_dims(vec: NDArray[np.float64], *, signed: bool = False) -> str:
    fmt = "{:+.3f}" if signed else "{:.3f}"
    return " × ".join(fmt.format(float(v)) for v in vec)


def _fmt_signed(val: float, *, precision: int = 4, suffix: str = "") -> str:
    return f"{val:+.{precision}f}{suffix}"


def _colorize_delta(text: str, delta: float) -> str:
    if math.isclose(delta, 0.0, abs_tol=1e-9):
        return f"[dim]{text}[/]"
    if delta > 0.0:
        return f"[cyan]{text}[/]"
    return f"[magenta]{text}[/]"


def _summarize_new_link(link: Link) -> str:
    return f"visuals={len(link.visuals)}, collisions={len(link.collisions)}"


def _summarize_link_diff(ldiff: LinkDiff) -> str:
    parts: list[str] = []
    if abs(ldiff.mass_delta) > 1e-9:
        pct = f" ({ldiff.mass_delta_pct:+.1f}%)" if ldiff.mass_delta_pct is not None else ""
        parts.append(f"mass {ldiff.mass_delta:+.4f} kg{pct}")
    if ldiff.com_shift_mm > 1e-6:
        parts.append(f"local CoM +{ldiff.com_shift_mm:.2f} mm")
    if ldiff.inertia_changed:
        parts.append(
            f"principal inertia {_fmt_vec3(ldiff.principal_inertia_old, 4)} -> "
            f"{_fmt_vec3(ldiff.principal_inertia_new, 4)}"
        )
    parts.extend(ldiff.visual_changes)
    parts.extend(ldiff.collision_changes)
    return "; ".join(parts) if parts else "modified"


def _summarize_new_joint(joint: Joint) -> str:
    parts = [f"type={joint.joint_type}"]
    if joint.lower is not None and joint.upper is not None:
        parts.append(f"limits=[{joint.lower:.3f}, {joint.upper:.3f}]")
    return ", ".join(parts)


def _summarize_joint_diff(jdiff: JointDiff) -> str:
    parts: list[str] = []
    if jdiff.joint_type_changed is not None:
        parts.append(f"type: {jdiff.joint_type_changed[0]} -> {jdiff.joint_type_changed[1]}")
    if jdiff.parent_changed is not None:
        parts.append(f"parent: {jdiff.parent_changed[0]} -> {jdiff.parent_changed[1]}")
    if jdiff.child_changed is not None:
        parts.append(f"child: {jdiff.child_changed[0]} -> {jdiff.child_changed[1]}")
    if jdiff.origin_shift_mm > 1e-6:
        parts.append(f"origin shifted {jdiff.origin_shift_mm:.2f} mm")
    if jdiff.origin_rotation_deg > 1e-4:
        parts.append(f"origin rotated {jdiff.origin_rotation_deg:.2f}°")
    if "axis" in jdiff.changed_fields:
        if jdiff.axis_angle_deg is not None:
            parts.append(f"axis rotated {jdiff.axis_angle_deg:.2f}°")
        else:
            parts.append(f"axis: {_fmt_vec3(jdiff.axis_old, 2)} -> {_fmt_vec3(jdiff.axis_new, 2)}")
    if "lower" in jdiff.changed_fields or "upper" in jdiff.changed_fields:
        parts.append(
            f"limits: [{_fmt_opt(jdiff.lower_old)}, {_fmt_opt(jdiff.upper_old)}] -> "
            f"[{_fmt_opt(jdiff.lower_new)}, {_fmt_opt(jdiff.upper_new)}]"
        )
    if "effort" in jdiff.changed_fields:
        parts.append(f"effort: {_fmt_opt(jdiff.effort_old)} -> {_fmt_opt(jdiff.effort_new)}")
    if "velocity" in jdiff.changed_fields:
        parts.append(f"velocity: {_fmt_opt(jdiff.velocity_old)} -> {_fmt_opt(jdiff.velocity_new)}")
    if "damping" in jdiff.changed_fields:
        parts.append(f"damping: {_fmt_opt(jdiff.damping_old)} -> {_fmt_opt(jdiff.damping_new)}")
    if "friction" in jdiff.changed_fields:
        parts.append(f"friction: {_fmt_opt(jdiff.friction_old)} -> {_fmt_opt(jdiff.friction_new)}")
    return "; ".join(parts)


def _fmt_opt(val: float | None) -> str:
    return "None" if val is None else f"{val:.4g}"


def format_regression_summary(reg: Regression) -> str:
    """Format a single regression cleanly."""
    return f"[{reg.severity.upper()}] {reg.code}: {reg.message}"
