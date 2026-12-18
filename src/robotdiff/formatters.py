"""Terminal (Rich), GitHub-flavored Markdown, and JSON formatters for DiffReport."""

from __future__ import annotations

import contextlib
import importlib.metadata
import json
import math
from collections.abc import Sequence
from enum import StrEnum
from io import StringIO
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray
from rich import box
from rich.console import Console
from rich.panel import Panel
from rich.table import Table
from rich.text import Text

from robotdiff.analysis import (
    JacobianDiff,
    JacobianMetrics,
    WorkspaceSweepDiff,
    WorkspaceSweepSummary,
)
from robotdiff.diff_engine import (
    AuditReport,
    ControlDiffResult,
    DiffReport,
    JointDiff,
    LinkDiff,
    Regression,
    Ros2ControlDiff,
    SensorDiff,
    Severity,
    TransmissionDiff,
)
from robotdiff.models import Joint, Link, Ros2ControlSystem, Transmission
from robotdiff.srdf import SrdfDiffResult


class OutputFormat(StrEnum):
    """Supported report output formats."""

    TERMINAL = "terminal"
    MARKDOWN = "markdown"
    JSON = "json"
    SARIF = "sarif"


def format_report(report: DiffReport | AuditReport, fmt: OutputFormat | str) -> str:
    """Format a DiffReport or AuditReport as terminal text, GitHub Markdown, JSON, or SARIF."""
    out_fmt = OutputFormat(fmt)
    if out_fmt == OutputFormat.TERMINAL:
        return format_terminal(report, color=False)
    if out_fmt == OutputFormat.MARKDOWN:
        return format_markdown(report)
    if out_fmt == OutputFormat.SARIF:
        return format_sarif(report)
    return format_json(report)


def render_terminal(
    report: DiffReport | AuditReport,
    *,
    console: Console | None = None,
) -> None:
    """Render a color-coded Rich DiffReport or AuditReport to a Console."""
    con = console if console is not None else Console()
    if isinstance(report, AuditReport):
        _render_audit_terminal(report, console=con)
        return

    if report.has_errors:
        status_label = (
            f"[bold red]FAIL ({report.error_count} error(s), {report.warning_count} warning(s))[/]"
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
            delta_s = f"{gd.torque_delta:+.3f} {gd.unit}" if gd.torque_delta is not None else "-"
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

    # Sensor Frame Shifts Table
    if report.sensor_diffs:
        sen_table = Table(
            title="Sensor & Frame Changes",
            box=box.ROUNDED,
            show_header=True,
            header_style="bold cyan",
        )
        sen_table.add_column("Status", width=11)
        sen_table.add_column("Sensor", style="bold")
        sen_table.add_column("Kind")
        sen_table.add_column("Parent Link")
        sen_table.add_column("World Shift", justify="right")
        sen_table.add_column("Mount Edited", justify="center")

        for sd in report.sensor_diffs:
            st_style = {
                "added": "[green]ADDED[/]",
                "removed": "[red]REMOVED[/]",
                "modified": "[yellow]SHIFTED[/]",
                "unchanged": "[dim]UNCHANGED[/]",
            }[sd.status]
            parent_str = (
                f"{sd.parent_old} -> {sd.parent_new}"
                if sd.parent_old and sd.parent_new and sd.parent_old != sd.parent_new
                else (sd.parent_new or sd.parent_old or "-")
            )
            if sd.world_shift_mm is not None:
                shift_s = f"{sd.world_shift_mm:.2f} mm"
                if sd.world_rotation_deg is not None and sd.world_rotation_deg > 1e-3:
                    shift_s += f" / {sd.world_rotation_deg:.2f}°"
            else:
                shift_s = "-"
            mount_s = "yes" if sd.mount_changed else ("no" if sd.status == "modified" else "-")
            sen_table.add_row(st_style, sd.name, sd.kind, parent_str, shift_s, mount_s)
        con.print(sen_table)

    # MoveIt SRDF Changes Table
    if report.srdf_diff is not None:
        srdf_table = Table(
            title="MoveIt SRDF Summary",
            box=box.ROUNDED,
            show_header=True,
            header_style="bold magenta",
        )
        srdf_table.add_column("Category", style="bold")
        srdf_table.add_column("Details")
        for row_label, row_desc in _summarize_srdf_diff_rows(report.srdf_diff):
            srdf_table.add_row(row_label, row_desc)
        con.print(srdf_table)

    # Control Interfaces Table
    if report.control_diff is not None and report.control_diff.has_controls:
        _render_control_diff_table(report.control_diff, console=con)

    # Jacobian & Manipulability Table
    if report.jacobian_diff is not None:
        _render_jacobian_diff_table(report.jacobian_diff, console=con)

    # Workspace & Worst-Case Torque Sweep Table
    if report.sweep_diff is not None:
        _render_sweep_diff_tables(report.sweep_diff, console=con)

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


def format_terminal(
    report: DiffReport | AuditReport,
    *,
    width: int = 110,
    color: bool = False,
) -> str:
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


def format_markdown(report: DiffReport | AuditReport) -> str:
    """Format a DiffReport or AuditReport as GitHub-flavored Markdown."""
    if isinstance(report, AuditReport):
        return _format_audit_markdown(report)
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
            delta_s = f"{gd.torque_delta:+.3f} {gd.unit}" if gd.torque_delta is not None else "-"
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

    if report.sensor_diffs:
        lines.append("### Sensors")
        lines.append("")
        lines.append("| Status | Sensor | Kind | Parent | World Shift | Mount Edited |")
        lines.append("| :--- | :--- | :--- | :--- | ---: | :---: |")
        for sd in report.sensor_diffs:
            parent_str = (
                f"`{sd.parent_old}` -> `{sd.parent_new}`"
                if sd.parent_old and sd.parent_new and sd.parent_old != sd.parent_new
                else (
                    f"`{sd.parent_new or sd.parent_old}`"
                    if (sd.parent_new or sd.parent_old)
                    else "-"
                )
            )
            if sd.world_shift_mm is not None:
                shift_s = f"{sd.world_shift_mm:.2f} mm"
                if sd.world_rotation_deg is not None and sd.world_rotation_deg > 1e-3:
                    shift_s += f" / {sd.world_rotation_deg:.2f}°"
            else:
                shift_s = "-"
            mount_s = "yes" if sd.mount_changed else ("no" if sd.status == "modified" else "-")
            lines.append(
                f"| {sd.status.upper()} | `{sd.name}` | `{sd.kind}` | {parent_str} | "
                f"{shift_s} | {mount_s} |"
            )
        lines.append("")

    if report.srdf_diff is not None:
        lines.append("### MoveIt SRDF")
        lines.append("")
        lines.append("| Category | Details |")
        lines.append("| :--- | :--- |")
        for row_label, row_desc in _summarize_srdf_diff_rows(report.srdf_diff):
            lines.append(f"| {row_label} | {row_desc} |")
        lines.append("")

    if report.control_diff is not None and report.control_diff.has_controls:
        lines.extend(_format_control_diff_markdown(report.control_diff))

    if report.jacobian_diff is not None:
        lines.extend(_format_jacobian_diff_markdown(report.jacobian_diff))

    if report.sweep_diff is not None:
        lines.extend(_format_sweep_diff_markdown(report.sweep_diff))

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
            lines.append(f"| {sev_label} | `{reg.code}` | `{reg.target or '-'}` | {reg.message} |")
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
            lines.append(f"| REMOVED | `{link.name}` | {link.mass:.4f} kg | - | Link removed |")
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


def format_json(report: DiffReport | AuditReport) -> str:
    """Serialize a DiffReport or AuditReport into deterministic JSON."""
    if isinstance(report, AuditReport):
        return _format_audit_json(report)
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
        "sensors": [_sensor_diff_to_dict(sd) for sd in report.sensor_diffs],
        "srdf": _srdf_diff_to_dict(report.srdf_diff),
        "jacobian": _jacobian_diff_to_dict(report.jacobian_diff),
        "workspace_sweep": _sweep_diff_to_dict(report.sweep_diff),
        "regressions": [_regression_to_dict(r) for r in report.regressions],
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
    if report.control_diff is not None and report.control_diff.has_controls:
        payload["control_interfaces"] = _control_diff_to_dict(report.control_diff)
    return json.dumps(payload, indent=2) + "\n"


def _sensor_diff_to_dict(sd: SensorDiff) -> dict[str, Any]:
    return {
        "name": sd.name,
        "kind": sd.kind,
        "status": sd.status,
        "parent_old": sd.parent_old,
        "parent_new": sd.parent_new,
        "world_xyz_old": sd.world_xyz_old.tolist() if sd.world_xyz_old is not None else None,
        "world_xyz_new": sd.world_xyz_new.tolist() if sd.world_xyz_new is not None else None,
        "world_shift_mm": sd.world_shift_mm,
        "world_rotation_deg": sd.world_rotation_deg,
        "mount_changed": sd.mount_changed,
    }


def _srdf_diff_to_dict(srdf_diff: SrdfDiffResult | None) -> dict[str, Any] | None:
    if srdf_diff is None:
        return None
    return {
        "old_robot_name": srdf_diff.old_robot_name,
        "new_robot_name": srdf_diff.new_robot_name,
        "groups": {
            "added": [g.name for g in srdf_diff.added_groups],
            "removed": [g.name for g in srdf_diff.removed_groups],
            "modified": [
                {
                    "name": g.name,
                    "added_links": g.added_links,
                    "removed_links": g.removed_links,
                    "added_joints": g.added_joints,
                    "removed_joints": g.removed_joints,
                    "added_chains": [list(c) for c in g.added_chains],
                    "removed_chains": [list(c) for c in g.removed_chains],
                    "added_subgroups": g.added_subgroups,
                    "removed_subgroups": g.removed_subgroups,
                }
                for g in srdf_diff.modified_groups
            ],
        },
        "group_states": {
            "added": [f"{s.group}.{s.name}" for s in srdf_diff.added_group_states],
            "removed": [f"{s.group}.{s.name}" for s in srdf_diff.removed_group_states],
            "modified": [
                {
                    "group": s.group,
                    "name": s.name,
                    "added_joints": s.added_joints,
                    "removed_joints": s.removed_joints,
                    "changed_joints": {k: list(v) for k, v in s.changed_joints.items()},
                }
                for s in srdf_diff.modified_group_states
            ],
        },
        "disabled_collisions": {
            "added": [list(dc.pair_key) for dc in srdf_diff.added_disabled_collisions],
            "removed": [list(dc.pair_key) for dc in srdf_diff.removed_disabled_collisions],
        },
        "stale_references_count": len(srdf_diff.stale_references),
    }


def _summarize_srdf_diff_rows(sd: SrdfDiffResult) -> list[tuple[str, str]]:
    grp_parts: list[str] = []
    if sd.added_groups:
        grp_parts.append(f"+{len(sd.added_groups)} ({', '.join(g.name for g in sd.added_groups)})")
    if sd.removed_groups:
        grp_parts.append(
            f"-{len(sd.removed_groups)} ({', '.join(g.name for g in sd.removed_groups)})"
        )
    if sd.modified_groups:
        grp_parts.append(
            f"~{len(sd.modified_groups)} ({', '.join(g.name for g in sd.modified_groups)})"
        )
    grp_desc = "; ".join(grp_parts) if grp_parts else f"unchanged ({sd.new_group_count} total)"

    st_parts: list[str] = []
    if sd.added_group_states:
        st_parts.append(
            f"+{len(sd.added_group_states)} "
            f"({', '.join(f'{s.group}.{s.name}' for s in sd.added_group_states)})"
        )
    if sd.removed_group_states:
        st_parts.append(
            f"-{len(sd.removed_group_states)} "
            f"({', '.join(f'{s.group}.{s.name}' for s in sd.removed_group_states)})"
        )
    if sd.modified_group_states:
        st_parts.append(
            f"~{len(sd.modified_group_states)} "
            f"({', '.join(f'{s.group}.{s.name}' for s in sd.modified_group_states)})"
        )
    st_desc = "; ".join(st_parts) if st_parts else f"unchanged ({sd.new_state_count} total)"

    dc_parts: list[str] = []
    if sd.added_disabled_collisions:
        dc_parts.append(f"+{len(sd.added_disabled_collisions)} added")
    if sd.removed_disabled_collisions:
        dc_parts.append(f"-{len(sd.removed_disabled_collisions)} removed")
    dc_desc = "; ".join(dc_parts) if dc_parts else f"unchanged ({sd.new_disabled_count} pairs)"

    stale_desc = (
        f"FAIL ({len(sd.stale_references)} stale reference(s))"
        if sd.stale_references
        else "PASS (all references valid)"
    )
    return [
        ("Planning Groups", grp_desc),
        ("Group States", st_desc),
        ("Disable Collisions", dc_desc),
        ("Reference Validity", stale_desc),
    ]


def _finite_or_none(val: float | None) -> float | None:
    if val is None or not math.isfinite(val):
        return None
    return float(val)


def _fmt_cond(val: float | None) -> str:
    if val is None:
        return "-"
    if not math.isfinite(val):
        return "inf"
    return f"{val:.2f}"


def _fmt_sci(val: float | None) -> str:
    if val is None:
        return "-"
    if abs(val) < 1e-3 and val != 0.0:
        return f"{val:.3e}"
    return f"{val:.4f}"


def _render_jacobian_diff_table(jdiff: JacobianDiff, *, console: Console) -> None:
    tbl = Table(
        title="Jacobian & Manipulability",
        box=box.ROUNDED,
        show_header=True,
        header_style="bold cyan",
    )
    tbl.add_column("Metric", style="bold")
    tbl.add_column("Old", justify="right")
    tbl.add_column("New", justify="right")
    tbl.add_column("Delta / Ratio", justify="right")

    ee_old = jdiff.old_metrics.ee_link if jdiff.old_metrics is not None else "-"
    ee_new = jdiff.new_metrics.ee_link if jdiff.new_metrics is not None else "-"
    dof_old = str(len(jdiff.old_metrics.active_joints)) if jdiff.old_metrics is not None else "-"
    dof_new = str(len(jdiff.new_metrics.active_joints)) if jdiff.new_metrics is not None else "-"
    tbl.add_row("End-Effector Link", ee_old, ee_new, "")
    tbl.add_row("Chain Active DOFs", dof_old, dof_new, "")

    w_old = _fmt_sci(jdiff.manipulability_trans_old)
    w_new = _fmt_sci(jdiff.manipulability_trans_new)
    if jdiff.manipulability_trans_delta_pct is not None:
        w_delta = _colorize_delta(
            f"{jdiff.manipulability_trans_delta_pct:+.2f}%",
            jdiff.manipulability_trans_delta_pct,
        )
    else:
        w_delta = "-"
    tbl.add_row("Translational Manipulability (w_v)", w_old, w_new, w_delta)

    if jdiff.manipulability_full_old is not None or jdiff.manipulability_full_new is not None:
        tbl.add_row(
            "Full 6-DOF Manipulability (w)",
            _fmt_sci(jdiff.manipulability_full_old),
            _fmt_sci(jdiff.manipulability_full_new),
            "",
        )

    ratio_str = f"x{jdiff.sigma_min_ratio:.3f}" if jdiff.sigma_min_ratio is not None else "-"
    if jdiff.sigma_min_new is not None and jdiff.sigma_min_new < 1e-3:
        ratio_str = f"[bold red]{ratio_str}[/]"
    elif jdiff.sigma_min_ratio is not None and jdiff.sigma_min_ratio < 0.5:
        ratio_str = f"[yellow]{ratio_str}[/]"
    tbl.add_row(
        "Min Singular Value (sigma_min)",
        _fmt_sci(jdiff.sigma_min_old),
        _fmt_sci(jdiff.sigma_min_new),
        ratio_str,
    )
    tbl.add_row(
        "Condition Number (kappa)",
        _fmt_cond(jdiff.condition_number_old),
        _fmt_cond(jdiff.condition_number_new),
        "",
    )
    console.print(tbl)


def _render_sweep_diff_tables(sdiff: WorkspaceSweepDiff, *, console: Console) -> None:
    ws_tbl = Table(
        title=f"Workspace Sweep ({sdiff.samples} poses, seed={sdiff.seed})",
        box=box.ROUNDED,
        show_header=True,
        header_style="bold cyan",
    )
    ws_tbl.add_column("Metric", style="bold")
    ws_tbl.add_column("Old", justify="right")
    ws_tbl.add_column("New", justify="right")
    ws_tbl.add_column("Delta", justify="right")

    hull_pct = (
        f" ({sdiff.hull_volume_delta_pct:+.2f}%)"
        if sdiff.hull_volume_delta_pct is not None
        else ""
    )
    bbox_delta = sdiff.bbox_volume_new_m3 - sdiff.bbox_volume_old_m3
    reach_delta = sdiff.max_reach_new_mm - sdiff.max_reach_old_mm
    ws_tbl.add_row(
        "End-Effector Link",
        sdiff.old_summary.ee_link or "-",
        sdiff.new_summary.ee_link or "-",
        "",
    )
    ws_tbl.add_row(
        "Convex Hull Volume",
        f"{sdiff.hull_volume_old_m3:.4f} m^3",
        f"{sdiff.hull_volume_new_m3:.4f} m^3",
        _colorize_delta(
            f"{sdiff.hull_volume_delta_m3:+.4f} m^3{hull_pct}",
            sdiff.hull_volume_delta_m3,
        ),
    )
    ws_tbl.add_row(
        "Bounding Box Volume",
        f"{sdiff.bbox_volume_old_m3:.4f} m^3",
        f"{sdiff.bbox_volume_new_m3:.4f} m^3",
        _colorize_delta(f"{bbox_delta:+.4f} m^3", bbox_delta),
    )
    ws_tbl.add_row(
        "Swept Max Reach",
        f"{sdiff.max_reach_old_mm:.1f} mm",
        f"{sdiff.max_reach_new_mm:.1f} mm",
        _colorize_delta(f"{reach_delta:+.1f} mm", reach_delta),
    )
    console.print(ws_tbl)

    if sdiff.joint_peaks:
        peak_tbl = Table(
            title="Swept Worst-Case Gravity Torque",
            box=box.ROUNDED,
            show_header=True,
            header_style="bold yellow",
        )
        peak_tbl.add_column("Joint", style="bold")
        peak_tbl.add_column("Old Peak", justify="right")
        peak_tbl.add_column("New Peak", justify="right")
        peak_tbl.add_column("Delta", justify="right")
        peak_tbl.add_column("Effort Limit", justify="right")
        peak_tbl.add_column("Peak Utilization", justify="right")
        for jp in sdiff.joint_peaks:
            old_s = f"{jp.peak_old:.2f} {jp.unit}" if jp.peak_old is not None else "-"
            new_s = f"{jp.peak_new:.2f} {jp.unit}" if jp.peak_new is not None else "-"
            delta_s = (
                _colorize_delta(f"{jp.peak_delta:+.2f} {jp.unit}", jp.peak_delta)
                if jp.peak_delta is not None
                else "-"
            )
            eff_s = f"{jp.effort_new:.1f} {jp.unit}" if jp.effort_new is not None else "-"
            util_s = _fmt_utilization_rich(jp.utilization_old_pct, jp.utilization_new_pct)
            peak_tbl.add_row(jp.joint_name, old_s, new_s, delta_s, eff_s, util_s)
        console.print(peak_tbl)


def _format_jacobian_diff_markdown(jdiff: JacobianDiff) -> list[str]:
    ee_new = jdiff.new_metrics.ee_link if jdiff.new_metrics is not None else None
    ee_old = jdiff.old_metrics.ee_link if jdiff.old_metrics is not None else None
    ee_label = f" (EE: `{ee_new or ee_old}`)" if (ee_new or ee_old) else ""
    lines: list[str] = [
        f"### Jacobian & Manipulability{ee_label}",
        "",
        "| Metric | Old | New | Delta / Ratio |",
        "| :--- | ---: | ---: | ---: |",
    ]
    w_pct = (
        f"{jdiff.manipulability_trans_delta_pct:+.2f}%"
        if jdiff.manipulability_trans_delta_pct is not None
        else "-"
    )
    lines.append(
        f"| Translational Manipulability (`w_v`) | {_fmt_sci(jdiff.manipulability_trans_old)} | "
        f"{_fmt_sci(jdiff.manipulability_trans_new)} | {w_pct} |"
    )
    if jdiff.manipulability_full_old is not None or jdiff.manipulability_full_new is not None:
        lines.append(
            f"| Full 6-DOF Manipulability (`w`) | {_fmt_sci(jdiff.manipulability_full_old)} | "
            f"{_fmt_sci(jdiff.manipulability_full_new)} | - |"
        )
    ratio_s = f"x{jdiff.sigma_min_ratio:.3f}" if jdiff.sigma_min_ratio is not None else "-"
    lines.append(
        f"| Min Singular Value (`sigma_min`) | {_fmt_sci(jdiff.sigma_min_old)} | "
        f"{_fmt_sci(jdiff.sigma_min_new)} | {ratio_s} |"
    )
    lines.append(
        f"| Condition Number (`kappa`) | {_fmt_cond(jdiff.condition_number_old)} | "
        f"{_fmt_cond(jdiff.condition_number_new)} | - |"
    )
    lines.append("")
    return lines


def _format_sweep_diff_markdown(sdiff: WorkspaceSweepDiff) -> list[str]:
    hull_pct = (
        f" ({sdiff.hull_volume_delta_pct:+.2f}%)"
        if sdiff.hull_volume_delta_pct is not None
        else ""
    )
    bbox_delta = sdiff.bbox_volume_new_m3 - sdiff.bbox_volume_old_m3
    reach_delta = sdiff.max_reach_new_mm - sdiff.max_reach_old_mm
    lines: list[str] = [
        f"### Workspace & Torque Sweep ({sdiff.samples} samples, seed={sdiff.seed})",
        "",
        "| Metric | Old | New | Delta |",
        "| :--- | ---: | ---: | ---: |",
        (
            f"| Convex Hull Volume | {sdiff.hull_volume_old_m3:.4f} m^3 | "
            f"{sdiff.hull_volume_new_m3:.4f} m^3 | "
            f"{sdiff.hull_volume_delta_m3:+.4f} m^3{hull_pct} |"
        ),
        (
            f"| Bounding Box Volume | {sdiff.bbox_volume_old_m3:.4f} m^3 | "
            f"{sdiff.bbox_volume_new_m3:.4f} m^3 | {bbox_delta:+.4f} m^3 |"
        ),
        (
            f"| Swept Max Reach | {sdiff.max_reach_old_mm:.1f} mm | "
            f"{sdiff.max_reach_new_mm:.1f} mm | {reach_delta:+.1f} mm |"
        ),
        "",
    ]
    if sdiff.joint_peaks:
        lines.extend(
            [
                "| Joint | Old Peak | New Peak | Delta | Effort Limit | Peak Utilization |",
                "| :--- | ---: | ---: | ---: | ---: | ---: |",
            ]
        )
        for jp in sdiff.joint_peaks:
            old_s = f"{jp.peak_old:.2f} {jp.unit}" if jp.peak_old is not None else "-"
            new_s = f"{jp.peak_new:.2f} {jp.unit}" if jp.peak_new is not None else "-"
            delta_s = f"{jp.peak_delta:+.2f} {jp.unit}" if jp.peak_delta is not None else "-"
            eff_s = f"{jp.effort_new:.1f} {jp.unit}" if jp.effort_new is not None else "-"
            if jp.utilization_new_pct is not None and jp.utilization_old_pct is not None:
                util_s = f"{jp.utilization_old_pct:.1f}% -> {jp.utilization_new_pct:.1f}%"
            elif jp.utilization_new_pct is not None:
                util_s = f"{jp.utilization_new_pct:.1f}%"
            else:
                util_s = "-"
            lines.append(
                f"| `{jp.joint_name}` | {old_s} | {new_s} | {delta_s} | {eff_s} | {util_s} |"
            )
        lines.append("")
    return lines


def _jacobian_metrics_to_dict(metrics: JacobianMetrics | None) -> dict[str, Any] | None:
    if metrics is None:
        return None
    return {
        "ee_link": metrics.ee_link,
        "active_joints": list(metrics.active_joints),
        "manipulability_trans": float(metrics.manipulability_trans),
        "manipulability_full": _finite_or_none(metrics.manipulability_full),
        "condition_number": _finite_or_none(metrics.condition_number),
        "sigma_min": float(metrics.sigma_min),
        "sigma_max": float(metrics.sigma_max),
        "singular_values": [float(v) for v in metrics.singular_values],
    }


def _jacobian_diff_to_dict(jdiff: JacobianDiff | None) -> dict[str, Any] | None:
    if jdiff is None:
        return None
    return {
        "old": _jacobian_metrics_to_dict(jdiff.old_metrics),
        "new": _jacobian_metrics_to_dict(jdiff.new_metrics),
        "manipulability_trans_old": _finite_or_none(jdiff.manipulability_trans_old),
        "manipulability_trans_new": _finite_or_none(jdiff.manipulability_trans_new),
        "manipulability_trans_delta_pct": _finite_or_none(jdiff.manipulability_trans_delta_pct),
        "manipulability_full_old": _finite_or_none(jdiff.manipulability_full_old),
        "manipulability_full_new": _finite_or_none(jdiff.manipulability_full_new),
        "condition_number_old": _finite_or_none(jdiff.condition_number_old),
        "condition_number_new": _finite_or_none(jdiff.condition_number_new),
        "sigma_min_old": _finite_or_none(jdiff.sigma_min_old),
        "sigma_min_new": _finite_or_none(jdiff.sigma_min_new),
        "sigma_min_ratio": _finite_or_none(jdiff.sigma_min_ratio),
    }


def _sweep_summary_to_dict(summary: WorkspaceSweepSummary | None) -> dict[str, Any] | None:
    if summary is None:
        return None
    return {
        "samples": summary.samples,
        "seed": summary.seed,
        "ee_link": summary.ee_link,
        "bbox_min_m": summary.bbox_min_m.tolist(),
        "bbox_max_m": summary.bbox_max_m.tolist(),
        "bbox_volume_m3": float(summary.bbox_volume_m3),
        "hull_volume_m3": float(summary.hull_volume_m3),
        "max_reach_mm": float(summary.max_reach_mm),
        "joint_peaks": {
            name: {
                "joint_type": pk.joint_type,
                "unit": pk.unit,
                "peak_abs_torque": float(pk.peak_abs_torque),
                "signed_peak_torque": float(pk.signed_peak_torque),
                "effort_limit": pk.effort_limit,
                "peak_utilization_pct": pk.peak_utilization_pct,
                "worst_pose": {k: float(v) for k, v in pk.worst_pose.items()},
            }
            for name, pk in summary.joint_peaks.items()
        },
    }


def _sweep_diff_to_dict(sdiff: WorkspaceSweepDiff | None) -> dict[str, Any] | None:
    if sdiff is None:
        return None
    return {
        "samples": sdiff.samples,
        "seed": sdiff.seed,
        "old": _sweep_summary_to_dict(sdiff.old_summary),
        "new": _sweep_summary_to_dict(sdiff.new_summary),
        "hull_volume_old_m3": float(sdiff.hull_volume_old_m3),
        "hull_volume_new_m3": float(sdiff.hull_volume_new_m3),
        "hull_volume_delta_m3": float(sdiff.hull_volume_delta_m3),
        "hull_volume_delta_pct": _finite_or_none(sdiff.hull_volume_delta_pct),
        "bbox_volume_old_m3": float(sdiff.bbox_volume_old_m3),
        "bbox_volume_new_m3": float(sdiff.bbox_volume_new_m3),
        "max_reach_old_mm": float(sdiff.max_reach_old_mm),
        "max_reach_new_mm": float(sdiff.max_reach_new_mm),
        "joint_peaks": [
            {
                "joint_name": jp.joint_name,
                "unit": jp.unit,
                "peak_old": jp.peak_old,
                "peak_new": jp.peak_new,
                "peak_delta": jp.peak_delta,
                "effort_new": jp.effort_new,
                "utilization_old_pct": jp.utilization_old_pct,
                "utilization_new_pct": jp.utilization_new_pct,
                "worst_pose_new": {k: float(v) for k, v in jp.worst_pose_new.items()},
            }
            for jp in sdiff.joint_peaks
        ],
    }


def _render_audit_terminal(report: AuditReport, *, console: Console) -> None:
    if report.has_errors:
        status_label = (
            f"[bold red]FAIL ({report.error_count} error(s), {report.warning_count} warning(s))[/]"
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
    policy_line = f"\nPolicy: [cyan]{report.policy_source}[/]" if report.policy_source else ""
    banner_body = (
        f"[bold cyan]{report.model_name}[/] ([dim]{report.source_format}[/])  "
        f"[dim](Single-Model Health Audit)[/]\n"
        f"Status: {status_label}{pose_line}{policy_line}\n"
        f"Links: [cyan]{report.link_count}[/]   |   Joints: [cyan]{report.joint_count}[/]   |   "
        f"DOFs: [cyan]{report.dof_count}[/]   |   Sensors: [cyan]{len(report.sensors)}[/]"
    )
    console.print(Panel(banner_body, title="[bold]robotdiff Audit[/]", border_style=border_style))

    summary_table = Table(
        title="Mechanical & Kinematic Audit Summary",
        box=box.ROUNDED,
        show_header=True,
        header_style="bold magenta",
    )
    summary_table.add_column("Metric", style="bold")
    summary_table.add_column("Value", justify="right")
    summary_table.add_row("Total Mass", f"{report.mass_total_kg:.4f} kg")
    summary_table.add_row("World CoM (m)", _fmt_vec3(report.com_world_m, 4))
    summary_table.add_row("Workspace Reach", f"{report.reach_mm:.2f} mm")
    bbox_span = report.kinematics.bbox_max_m - report.kinematics.bbox_min_m
    summary_table.add_row("Bounding Box Span (m)", _fmt_dims(bbox_span))
    summary_table.add_row("Principal Inertia (kg·m²)", _fmt_vec3(report.principal_inertia, 5))
    summary_table.add_row("DOF Count", str(report.dof_count))
    summary_table.add_row(
        "Min Link Clearance", _fmt_clearance_mm(report.collision_result.min_clearance_m)
    )
    summary_table.add_row(
        "Self-Collision Pairs",
        f"[red]{len(report.collision_result.colliding_pairs)}[/]"
        if report.collision_result.colliding_pairs
        else "[green]0[/]",
    )
    console.print(summary_table)

    if report.gravity_loads:
        grav_table = Table(
            title="Static Gravity Torque & Effort Utilization",
            box=box.ROUNDED,
            show_header=True,
            header_style="bold cyan",
        )
        grav_table.add_column("Joint", style="bold", no_wrap=True)
        grav_table.add_column("Load", justify="right")
        grav_table.add_column("Downstream Mass", justify="right")
        grav_table.add_column("Effort Limit", justify="right")
        grav_table.add_column("Utilization", justify="right", no_wrap=True)
        for gl in report.gravity_loads:
            eff_s = f"{gl.effort_limit:.2f} {gl.unit}" if gl.effort_limit is not None else "-"
            util_s = _fmt_utilization_rich(None, gl.utilization_pct)
            grav_table.add_row(
                gl.joint_name,
                f"{gl.torque_nm:.3f} {gl.unit}",
                f"{gl.downstream_mass_kg:.3f} kg",
                eff_s,
                util_s,
            )
        console.print(grav_table)

    if report.collision_result.colliding_pairs:
        col_table = Table(
            title="Self-Collisions Detected",
            box=box.ROUNDED,
            show_header=True,
            header_style="bold red",
        )
        col_table.add_column("Status", no_wrap=True)
        col_table.add_column("Link A", style="bold")
        col_table.add_column("Link B", style="bold")
        for pair in report.collision_result.colliding_pairs:
            col_table.add_row("[bold red]COLLISION[/]", pair.link_a, pair.link_b)
        console.print(col_table)

    if report.sensors:
        sen_table = Table(
            title="Sensor & Frame Poses",
            box=box.ROUNDED,
            show_header=True,
            header_style="bold cyan",
        )
        sen_table.add_column("Sensor", style="bold")
        sen_table.add_column("Kind")
        sen_table.add_column("Parent Link")
        sen_table.add_column("World XYZ (m)", justify="right")
        for sp in report.sensors:
            sen_table.add_row(sp.name, sp.kind, sp.parent_link, _fmt_vec3(sp.world_xyz, 4))
        console.print(sen_table)

    if report.srdf_model is not None:
        srdf_status = (
            f"[bold red]FAIL ({len(report.srdf_stale_references)} stale ref(s))[/]"
            if report.srdf_stale_references
            else "[bold green]PASS (all references valid)[/]"
        )
        srdf_table = Table(
            title="MoveIt SRDF Audit",
            box=box.ROUNDED,
            show_header=True,
            header_style="bold magenta",
        )
        srdf_table.add_column("Metric", style="bold")
        srdf_table.add_column("Value")
        srdf_table.add_row("Planning Groups", str(len(report.srdf_model.groups)))
        srdf_table.add_row("Group States", str(len(report.srdf_model.group_states)))
        srdf_table.add_row(
            "Disabled Collision Pairs", str(len(report.srdf_model.disabled_collisions))
        )
        srdf_table.add_row("Reference Validity", srdf_status)
        console.print(srdf_table)

    if report.ros2_controls or report.transmissions:
        _render_control_audit_table(
            report.ros2_controls,
            report.transmissions,
            console=console,
        )

    if report.jacobian_metrics is not None:
        jm = report.jacobian_metrics
        jac_tbl = Table(
            title=f"Jacobian & Manipulability (EE: {jm.ee_link})",
            box=box.ROUNDED,
            show_header=True,
            header_style="bold cyan",
        )
        jac_tbl.add_column("Metric", style="bold")
        jac_tbl.add_column("Value", justify="right")
        jac_tbl.add_row("Chain Active DOFs", str(len(jm.active_joints)))
        jac_tbl.add_row("Translational Manipulability (w_v)", _fmt_sci(jm.manipulability_trans))
        if jm.manipulability_full is not None:
            jac_tbl.add_row("Full 6-DOF Manipulability (w)", _fmt_sci(jm.manipulability_full))
        jac_tbl.add_row("Min Singular Value (sigma_min)", _fmt_sci(jm.sigma_min))
        jac_tbl.add_row("Condition Number (kappa)", _fmt_cond(jm.condition_number))
        console.print(jac_tbl)

    if report.sweep_summary is not None:
        sw = report.sweep_summary
        sw_tbl = Table(
            title=f"Workspace Sweep ({sw.samples} poses, seed={sw.seed})",
            box=box.ROUNDED,
            show_header=True,
            header_style="bold cyan",
        )
        sw_tbl.add_column("Metric", style="bold")
        sw_tbl.add_column("Value", justify="right")
        sw_tbl.add_row("End-Effector Link", sw.ee_link or "-")
        sw_tbl.add_row("Convex Hull Volume", f"{sw.hull_volume_m3:.4f} m^3")
        sw_tbl.add_row("Bounding Box Volume", f"{sw.bbox_volume_m3:.4f} m^3")
        sw_tbl.add_row("Swept Max Reach", f"{sw.max_reach_mm:.1f} mm")
        console.print(sw_tbl)

        if sw.joint_peaks:
            pk_tbl = Table(
                title="Swept Worst-Case Gravity Torque",
                box=box.ROUNDED,
                show_header=True,
                header_style="bold yellow",
            )
            pk_tbl.add_column("Joint", style="bold")
            pk_tbl.add_column("Peak Abs", justify="right")
            pk_tbl.add_column("Signed Peak", justify="right")
            pk_tbl.add_column("Effort Limit", justify="right")
            pk_tbl.add_column("Peak Utilization", justify="right")
            for pk in sw.joint_peaks.values():
                eff_s = f"{pk.effort_limit:.1f} {pk.unit}" if pk.effort_limit is not None else "-"
                util_s = _fmt_utilization_rich(None, pk.peak_utilization_pct)
                pk_tbl.add_row(
                    pk.joint_name,
                    f"{pk.peak_abs_torque:.2f} {pk.unit}",
                    f"{pk.signed_peak_torque:+.2f} {pk.unit}",
                    eff_s,
                    util_s,
                )
            console.print(pk_tbl)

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
        console.print(reg_table)
    else:
        console.print(Text("No physical regressions detected.", style="bold green"))


def _format_audit_markdown(report: AuditReport) -> str:
    lines: list[str] = []
    if report.has_errors:
        badge = f"FAIL ({report.error_count} error(s), {report.warning_count} warning(s))"
    elif report.warning_count > 0:
        badge = f"PASS WITH WARNINGS ({report.warning_count} warning(s))"
    else:
        badge = "PASS (no physical regressions)"

    lines.append(f"## robotdiff Audit Report: `{report.model_name}`")
    lines.append("")
    lines.append(f"**Format:** `{report.source_format}` | **Status:** {badge}")
    if report.policy_source:
        breached = any(r.code == "policy_budget_exceeded" for r in report.regressions)
        pol_state = "FAIL (budget exceeded)" if breached else "PASS"
        lines.append(f"**Policy (`{report.policy_source}`):** {pol_state}")
    if report.joint_positions:
        pose_desc = ", ".join(f"`{k}={v:.4g}`" for k, v in report.joint_positions.items())
        lines.append(f"**Pose:** {pose_desc}")
    lines.append("")

    lines.append("### Summary")
    lines.append("")
    lines.append("| Metric | Value |")
    lines.append("| :--- | ---: |")
    lines.append(f"| **Total Mass** | {report.mass_total_kg:.4f} kg |")
    lines.append(f"| **World CoM (m)** | `{_fmt_vec3(report.com_world_m, 4)}` |")
    lines.append(f"| **Workspace Reach** | {report.reach_mm:.2f} mm |")
    lines.append(f"| **Principal Inertia (kg·m²)** | `{_fmt_vec3(report.principal_inertia, 5)}` |")
    lines.append(
        f"| **Links / Joints / DOFs** | "
        f"{report.link_count} / {report.joint_count} / {report.dof_count} |"
    )
    lines.append(
        f"| **Min Link Clearance** | {_fmt_clearance_mm(report.collision_result.min_clearance_m)} |"
    )
    lines.append(f"| **Self-Collisions** | {len(report.collision_result.colliding_pairs)} |")
    lines.append("")

    if report.gravity_loads:
        lines.append("### Static Gravity Torque")
        lines.append("")
        lines.append("| Joint | Static Load | Downstream Mass | Effort Limit | Utilization |")
        lines.append("| :--- | ---: | ---: | ---: | ---: |")
        for gl in report.gravity_loads:
            eff_s = f"{gl.effort_limit:.2f} {gl.unit}" if gl.effort_limit is not None else "-"
            util_s = f"{gl.utilization_pct:.1f}%" if gl.utilization_pct is not None else "-"
            lines.append(
                f"| `{gl.joint_name}` | {gl.torque_nm:.3f} {gl.unit} | "
                f"{gl.downstream_mass_kg:.3f} kg | {eff_s} | {util_s} |"
            )
        lines.append("")

    if report.sensors:
        lines.append("### Sensors")
        lines.append("")
        lines.append("| Sensor | Kind | Parent Link | World XYZ (m) |")
        lines.append("| :--- | :--- | :--- | ---: |")
        for sp in report.sensors:
            lines.append(
                f"| `{sp.name}` | `{sp.kind}` | `{sp.parent_link}` | "
                f"`{_fmt_vec3(sp.world_xyz, 4)}` |"
            )
        lines.append("")

    if report.srdf_model is not None:
        srdf_state = (
            f"FAIL ({len(report.srdf_stale_references)} stale)"
            if report.srdf_stale_references
            else "PASS"
        )
        lines.append("### MoveIt SRDF")
        lines.append("")
        lines.append(
            f"**Groups:** {len(report.srdf_model.groups)} | "
            f"**States:** {len(report.srdf_model.group_states)} | "
            f"**Disabled Collisions:** {len(report.srdf_model.disabled_collisions)} | "
            f"**Validity:** {srdf_state}"
        )
        lines.append("")

    if report.ros2_controls or report.transmissions:
        lines.extend(_format_control_audit_markdown(report.ros2_controls, report.transmissions))

    if report.jacobian_metrics is not None:
        jm = report.jacobian_metrics
        lines.extend(
            [
                f"### Jacobian & Manipulability (EE: `{jm.ee_link}`)",
                "",
                "| Metric | Value |",
                "| :--- | ---: |",
                f"| Chain Active DOFs | {len(jm.active_joints)} |",
                f"| Translational Manipulability (`w_v`) | {_fmt_sci(jm.manipulability_trans)} |",
            ]
        )
        if jm.manipulability_full is not None:
            lines.append(
                f"| Full 6-DOF Manipulability (`w`) | {_fmt_sci(jm.manipulability_full)} |"
            )
        lines.extend(
            [
                f"| Min Singular Value (`sigma_min`) | {_fmt_sci(jm.sigma_min)} |",
                f"| Condition Number (`kappa`) | {_fmt_cond(jm.condition_number)} |",
                "",
            ]
        )

    if report.sweep_summary is not None:
        sw = report.sweep_summary
        lines.extend(
            [
                f"### Workspace & Torque Sweep ({sw.samples} samples, seed={sw.seed})",
                "",
                "| Metric | Value |",
                "| :--- | ---: |",
                f"| End-Effector Link | `{sw.ee_link or '-'}` |",
                f"| Convex Hull Volume | {sw.hull_volume_m3:.4f} m^3 |",
                f"| Bounding Box Volume | {sw.bbox_volume_m3:.4f} m^3 |",
                f"| Swept Max Reach | {sw.max_reach_mm:.1f} mm |",
                "",
            ]
        )
        if sw.joint_peaks:
            lines.extend(
                [
                    "| Joint | Peak Abs | Signed Peak | Effort Limit | Peak Utilization |",
                    "| :--- | ---: | ---: | ---: | ---: |",
                ]
            )
            for pk in sw.joint_peaks.values():
                eff_s = f"{pk.effort_limit:.1f} {pk.unit}" if pk.effort_limit is not None else "-"
                util_s = (
                    f"{pk.peak_utilization_pct:.1f}%"
                    if pk.peak_utilization_pct is not None
                    else "-"
                )
                lines.append(
                    f"| `{pk.joint_name}` | {pk.peak_abs_torque:.2f} {pk.unit} | "
                    f"{pk.signed_peak_torque:+.2f} {pk.unit} | {eff_s} | {util_s} |"
                )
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
            lines.append(f"| {sev_label} | `{reg.code}` | `{reg.target or '-'}` | {reg.message} |")
        lines.append("")

    return "\n".join(lines) + "\n"


def _format_audit_json(report: AuditReport) -> str:
    payload: dict[str, Any] = {
        "schema_version": "1.0",
        "mode": "audit",
        "model_name": report.model_name,
        "source_format": report.source_format,
        "policy_source": report.policy_source,
        "has_errors": report.has_errors,
        "error_count": report.error_count,
        "warning_count": report.warning_count,
        "summary": {
            "total_mass_kg": report.mass_total_kg,
            "com_world_m": report.com_world_m.tolist(),
            "reach_mm": report.reach_mm,
            "inertia_total": report.inertia_total.tolist(),
            "principal_inertia": report.principal_inertia.tolist(),
            "dof_count": report.dof_count,
            "link_count": report.link_count,
            "joint_count": report.joint_count,
            "bbox_min_m": report.kinematics.bbox_min_m.tolist(),
            "bbox_max_m": report.kinematics.bbox_max_m.tolist(),
            "min_clearance_mm": (
                report.collision_result.min_clearance_m * 1000.0
                if report.collision_result.min_clearance_m is not None
                else None
            ),
        },
        "joint_positions": report.joint_positions,
        "gravity_torques": [
            {
                "joint_name": g.joint_name,
                "joint_type": str(g.joint_type),
                "unit": g.unit,
                "torque_nm": g.torque_nm,
                "effort_limit": g.effort_limit,
                "utilization_pct": g.utilization_pct,
                "downstream_mass_kg": g.downstream_mass_kg,
            }
            for g in report.gravity_loads
        ],
        "self_collisions": {
            "colliding_pairs": [
                {
                    "link_a": p.link_a,
                    "link_b": p.link_b,
                    "min_distance_mm": p.min_distance_m * 1000.0,
                }
                for p in report.collision_result.colliding_pairs
            ],
            "min_clearance_mm": (
                report.collision_result.min_clearance_m * 1000.0
                if report.collision_result.min_clearance_m is not None
                else None
            ),
            "checked_pairs_count": report.collision_result.checked_pairs_count,
        },
        "sensors": [
            {
                "name": sp.name,
                "kind": sp.kind,
                "parent_link": sp.parent_link,
                "mount_xyz": sp.mount_xyz.tolist(),
                "mount_rpy": sp.mount_rpy.tolist(),
                "world_xyz": sp.world_xyz.tolist(),
                "world_rpy": sp.world_rpy.tolist(),
            }
            for sp in report.sensors
        ],
        "srdf": (
            None
            if report.srdf_model is None
            else {
                "robot_name": report.srdf_model.robot_name,
                "groups": list(report.srdf_model.groups.keys()),
                "group_states": [
                    f"{s.group}.{s.name}" for s in report.srdf_model.group_states.values()
                ],
                "disabled_collisions_count": len(report.srdf_model.disabled_collisions),
                "stale_references_count": len(report.srdf_stale_references),
            }
        ),
        "jacobian": _jacobian_metrics_to_dict(report.jacobian_metrics),
        "workspace_sweep": _sweep_summary_to_dict(report.sweep_summary),
        "regressions": [_regression_to_dict(r) for r in report.regressions],
        "warnings": [
            {"code": w.code, "line": w.line, "link_name": w.link_name, "message": w.message}
            for w in report.warnings
        ],
    }
    if report.ros2_controls or report.transmissions:
        payload["control_interfaces"] = _control_audit_to_dict(
            report.ros2_controls,
            report.transmissions,
        )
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


_SARIF_SCHEMA_URL = (
    "https://raw.githubusercontent.com/oasis-tcs/sarif-spec/main/sarif-2.1/schema/sarif-2.1.0.json"
)
_SARIF_HELP_URI = "https://github.com/paneendrakumar0/robotdiff#physical--regression-checks"

_SARIF_RULE_DESCRIPTIONS: dict[str, str] = {
    "empty_model": "Robot description contains no links.",
    "orphan_link": "Link is disconnected from the kinematic root.",
    "kinematic_cycle": "Joint graph contains a cycle or duplicate child link.",
    "negative_mass": "Link specifies a negative mass.",
    "zero_mass_moving_link": "Actuated child link has zero or non-positive mass.",
    "asymmetric_inertia": "Link inertia tensor is asymmetric.",
    "non_positive_definite_inertia": "Link inertia matrix is not positive definite.",
    "triangle_inequality_violation": "Principal moments of inertia violate triangle inequality.",
    "missing_mesh": "Referenced mesh file could not be resolved on disk.",
    "inverted_joint_limits": "Joint lower limit exceeds upper limit.",
    "zero_joint_axis": "Moving joint defines a zero-length axis vector.",
    "missing_joint_limits": "Bounded joint is missing lower or upper limits.",
    "gravity_torque_exceeds_effort_limit": "Static gravity load exceeds joint effort limit.",
    "high_gravity_torque_utilization": "Static gravity load exceeds 85% of joint effort limit.",
    "sweep_torque_exceeds_effort_limit": "Swept worst-case gravity load exceeds effort limit.",
    "sweep_high_torque_utilization": "Swept worst-case gravity load exceeds 85% of effort limit.",
    "new_self_collision": "Change introduced a new non-adjacent link self-collision.",
    "existing_self_collision": "Pre-existing non-adjacent link self-collision detected.",
    "self_collision": "Non-adjacent link self-collision detected.",
    "sensor_frame_shifted": "Sensor world pose shifted without an explicit mount change.",
    "stale_srdf_reference": "MoveIt SRDF references a link or joint absent from the robot.",
    "control_joint_not_found": (
        "Control block (<ros2_control> or <transmission>) references a joint absent from the robot."
    ),
    "control_interface_removed": (
        "An existing command, state, or hardware interface was removed from an actuated joint."
    ),
    "hardware_plugin_changed": (
        "Hardware plugin class or transmission mechanicalReduction changed."
    ),
    "singularity_regression": "End-effector manipulability minimum singular value regressed.",
    "policy_budget_exceeded": "Configured .robotdiff.yml engineering budget was exceeded.",
}


def _summarize_ros2_control_diff(rc: Ros2ControlDiff) -> str:
    parts: list[str] = []
    if rc.control_type_old and rc.control_type_new and rc.control_type_old != rc.control_type_new:
        parts.append(f"type: {rc.control_type_old} -> {rc.control_type_new}")
    elif rc.control_type_new or rc.control_type_old:
        parts.append(f"type={rc.control_type_new or rc.control_type_old}")

    if rc.hardware_params_changed:
        parts.append(f"hw_params: {', '.join(sorted(rc.hardware_params_changed))}")

    joint_notes: list[str] = []
    for jd in rc.joint_diffs:
        if jd.status == "added":
            ifaces = "/".join(jd.added_command_interfaces) or "-"
            joint_notes.append(f"+{jd.name}({ifaces})")
        elif jd.status == "removed":
            joint_notes.append(f"-{jd.name}")
        elif jd.status == "modified":
            mods: list[str] = []
            if jd.added_command_interfaces:
                mods.append(f"+cmd({','.join(jd.added_command_interfaces)})")
            if jd.removed_command_interfaces:
                mods.append(f"-cmd({','.join(jd.removed_command_interfaces)})")
            if jd.added_state_interfaces:
                mods.append(f"+state({','.join(jd.added_state_interfaces)})")
            if jd.removed_state_interfaces:
                mods.append(f"-state({','.join(jd.removed_state_interfaces)})")
            if jd.initial_values_changed:
                mods.append("init_val")
            if jd.mimic_changed:
                mods.append(f"mimic:{jd.mimic_old or '-'}->{jd.mimic_new or '-'}")
            if jd.params_changed:
                mods.append("params")
            joint_notes.append(f"~{jd.name}[{', '.join(mods)}]")
    if joint_notes:
        parts.append("; ".join(joint_notes))
    else:
        parts.append(f"{len(rc.joint_diffs)} joint(s)")
    return "; ".join(parts)


def _summarize_transmission_diff(tr: TransmissionDiff) -> str:
    parts: list[str] = []
    joints_str = ", ".join(tr.joint_names_new or tr.joint_names_old)
    if joints_str:
        parts.append(f"joints=[{joints_str}]")
    if tr.mechanical_reduction_old != tr.mechanical_reduction_new:
        parts.append(
            f"reduction: {tr.mechanical_reduction_old} -> {tr.mechanical_reduction_new}"
        )
    elif tr.mechanical_reduction_new is not None:
        parts.append(f"reduction={tr.mechanical_reduction_new}")
    if tr.added_hardware_interfaces:
        parts.append(f"+iface({', '.join(tr.added_hardware_interfaces)})")
    if tr.removed_hardware_interfaces:
        parts.append(f"-iface({', '.join(tr.removed_hardware_interfaces)})")
    return "; ".join(parts) if parts else "unchanged"


def _control_diff_rows(cdiff: ControlDiffResult) -> list[tuple[str, str, str, str, str]]:
    rows: list[tuple[str, str, str, str, str]] = []
    for rc in cdiff.ros2_control_diffs:
        if (
            rc.hardware_plugin_old is not None
            and rc.hardware_plugin_new is not None
            and rc.hardware_plugin_old != rc.hardware_plugin_new
        ):
            plugin = f"{rc.hardware_plugin_old} -> {rc.hardware_plugin_new}"
        else:
            plugin = rc.hardware_plugin_new or rc.hardware_plugin_old or "-"
        rows.append(
            ("ros2_control", rc.name, rc.status.upper(), plugin, _summarize_ros2_control_diff(rc))
        )
    for tr in cdiff.transmission_diffs:
        if (
            tr.transmission_type_old is not None
            and tr.transmission_type_new is not None
            and tr.transmission_type_old != tr.transmission_type_new
        ):
            tr_type = f"{tr.transmission_type_old} -> {tr.transmission_type_new}"
        else:
            tr_type = tr.transmission_type_new or tr.transmission_type_old or "-"
        rows.append(
            ("transmission", tr.name, tr.status.upper(), tr_type, _summarize_transmission_diff(tr))
        )
    return rows


def _control_audit_rows(
    ros2_controls: Sequence[Ros2ControlSystem],
    transmissions: Sequence[Transmission],
) -> list[tuple[str, str, str, str]]:
    rows: list[tuple[str, str, str, str]] = []
    for rc in ros2_controls:
        j_desc = ", ".join(
            f"{jc.name}(cmd={','.join(jc.command_interfaces) or '-'}|"
            f"state={','.join(jc.state_interfaces) or '-'})"
            for jc in rc.joints.values()
        )
        details = f"type={rc.control_type}" + (f"; {j_desc}" if j_desc else "")
        rows.append(("ros2_control", rc.name, rc.hardware_plugin or "-", details))
    for tr in transmissions:
        parts: list[str] = []
        if tr.joint_names:
            parts.append(f"joints=[{', '.join(tr.joint_names)}]")
        if tr.actuator_names:
            parts.append(f"actuators=[{', '.join(tr.actuator_names)}]")
        if tr.hardware_interfaces:
            parts.append(f"iface=[{', '.join(tr.hardware_interfaces)}]")
        if tr.mechanical_reduction is not None:
            parts.append(f"reduction={tr.mechanical_reduction}")
        rows.append(("transmission", tr.name, tr.transmission_type or "-", "; ".join(parts) or "-"))
    return rows


def _render_control_diff_table(cdiff: ControlDiffResult, *, console: Console) -> None:
    tbl = Table(
        title="Control Interfaces",
        box=box.ROUNDED,
        show_header=True,
        header_style="bold cyan",
    )
    tbl.add_column("Kind")
    tbl.add_column("System / Transmission", style="bold")
    tbl.add_column("Status", width=10)
    tbl.add_column("Plugin / Type")
    tbl.add_column("Details")
    status_styles = {
        "ADDED": "[green]ADDED[/]",
        "REMOVED": "[red]REMOVED[/]",
        "MODIFIED": "[yellow]MODIFIED[/]",
        "UNCHANGED": "[dim]UNCHANGED[/]",
    }
    for kind, name, status, plugin, details in _control_diff_rows(cdiff):
        tbl.add_row(kind, name, status_styles.get(status, status), plugin, details)
    console.print(tbl)


def _render_control_audit_table(
    ros2_controls: Sequence[Ros2ControlSystem],
    transmissions: Sequence[Transmission],
    *,
    console: Console,
) -> None:
    tbl = Table(
        title="Control Interfaces",
        box=box.ROUNDED,
        show_header=True,
        header_style="bold cyan",
    )
    tbl.add_column("Kind")
    tbl.add_column("System / Transmission", style="bold")
    tbl.add_column("Plugin / Type")
    tbl.add_column("Details")
    for kind, name, plugin, details in _control_audit_rows(ros2_controls, transmissions):
        tbl.add_row(kind, name, plugin, details)
    console.print(tbl)


def _format_control_diff_markdown(cdiff: ControlDiffResult) -> list[str]:
    lines: list[str] = [
        "### Control Interfaces",
        "",
        "| Kind | Name | Status | Plugin / Type | Details |",
        "| :--- | :--- | :--- | :--- | :--- |",
    ]
    for kind, name, status, plugin, details in _control_diff_rows(cdiff):
        lines.append(f"| `{kind}` | `{name}` | {status} | `{plugin}` | {details} |")
    lines.append("")
    return lines


def _format_control_audit_markdown(
    ros2_controls: Sequence[Ros2ControlSystem],
    transmissions: Sequence[Transmission],
) -> list[str]:
    lines: list[str] = [
        "### Control Interfaces",
        "",
        "| Kind | Name | Plugin / Type | Details |",
        "| :--- | :--- | :--- | :--- |",
    ]
    for kind, name, plugin, details in _control_audit_rows(ros2_controls, transmissions):
        lines.append(f"| `{kind}` | `{name}` | `{plugin}` | {details} |")
    lines.append("")
    return lines


def _control_diff_to_dict(cdiff: ControlDiffResult) -> dict[str, Any]:
    return {
        "ros2_controls": [
            {
                "name": rc.name,
                "status": rc.status,
                "control_type_old": rc.control_type_old,
                "control_type_new": rc.control_type_new,
                "hardware_plugin_old": rc.hardware_plugin_old,
                "hardware_plugin_new": rc.hardware_plugin_new,
                "hardware_params_changed": {
                    k: list(v) for k, v in rc.hardware_params_changed.items()
                },
                "joints": [
                    {
                        "name": jd.name,
                        "status": jd.status,
                        "added_command_interfaces": jd.added_command_interfaces,
                        "removed_command_interfaces": jd.removed_command_interfaces,
                        "added_state_interfaces": jd.added_state_interfaces,
                        "removed_state_interfaces": jd.removed_state_interfaces,
                        "initial_values_changed": {
                            k: list(v) for k, v in jd.initial_values_changed.items()
                        },
                        "mimic_changed": jd.mimic_changed,
                        "mimic_old": jd.mimic_old,
                        "mimic_new": jd.mimic_new,
                        "params_changed": {k: list(v) for k, v in jd.params_changed.items()},
                    }
                    for jd in rc.joint_diffs
                ],
            }
            for rc in cdiff.ros2_control_diffs
        ],
        "transmissions": [
            {
                "name": tr.name,
                "status": tr.status,
                "transmission_type_old": tr.transmission_type_old,
                "transmission_type_new": tr.transmission_type_new,
                "mechanical_reduction_old": tr.mechanical_reduction_old,
                "mechanical_reduction_new": tr.mechanical_reduction_new,
                "joint_names_old": tr.joint_names_old,
                "joint_names_new": tr.joint_names_new,
                "actuator_names_old": tr.actuator_names_old,
                "actuator_names_new": tr.actuator_names_new,
                "added_hardware_interfaces": tr.added_hardware_interfaces,
                "removed_hardware_interfaces": tr.removed_hardware_interfaces,
            }
            for tr in cdiff.transmission_diffs
        ],
    }


def _control_audit_to_dict(
    ros2_controls: Sequence[Ros2ControlSystem],
    transmissions: Sequence[Transmission],
) -> dict[str, Any]:
    return {
        "ros2_controls": [
            {
                "name": rc.name,
                "type": rc.control_type,
                "hardware_plugin": rc.hardware_plugin,
                "hardware_params": rc.hardware_params,
                "joints": {
                    jname: {
                        "command_interfaces": jc.command_interfaces,
                        "state_interfaces": jc.state_interfaces,
                        "initial_values": jc.initial_values,
                        "mimic_joint": jc.mimic_joint,
                        "mimic_multiplier": jc.mimic_multiplier,
                        "mimic_offset": jc.mimic_offset,
                    }
                    for jname, jc in rc.joints.items()
                },
            }
            for rc in ros2_controls
        ],
        "transmissions": [
            {
                "name": tr.name,
                "type": tr.transmission_type,
                "joints": [
                    {"name": j.name, "hardware_interfaces": j.hardware_interfaces}
                    for j in tr.joints
                ],
                "actuators": [
                    {
                        "name": a.name,
                        "hardware_interfaces": a.hardware_interfaces,
                        "mechanical_reduction": a.mechanical_reduction,
                    }
                    for a in tr.actuators
                ],
                "mechanical_reduction": tr.mechanical_reduction,
            }
            for tr in transmissions
        ],
    }


def _regression_to_dict(reg: Regression) -> dict[str, Any]:
    return {
        "severity": str(reg.severity),
        "code": reg.code,
        "target": reg.target,
        "target_kind": reg.target_kind,
        "message": reg.message,
        "source_line": reg.source_line,
    }


def _tool_version() -> str:
    try:
        return importlib.metadata.version("robotdiff")
    except importlib.metadata.PackageNotFoundError:
        return "1.3.0"


def _pascal_case(code: str) -> str:
    return "".join(part.capitalize() for part in code.split("_") if part) or "RobotdiffCheck"


def _normalize_sarif_uri(raw_uri: str | None, *, repo_root: Path | None) -> str | None:
    if raw_uri is None:
        return None
    cleaned = "".join(ch for ch in raw_uri if ord(ch) >= 32).strip()
    if not cleaned:
        return None
    posix = cleaned.replace("\\", "/")
    candidate = Path(cleaned)
    if repo_root is not None and candidate.is_absolute():
        with contextlib.suppress(ValueError):
            posix = candidate.resolve().relative_to(repo_root.resolve()).as_posix()
    while posix.startswith("./"):
        posix = posix[2:]
    return posix


def _report_default_uri(report: DiffReport | AuditReport) -> str | None:
    if isinstance(report, AuditReport):
        return report.source_path
    return report.new_source_path or report.old_source_path


def build_sarif_document(
    items: Sequence[tuple[DiffReport | AuditReport, str | None]],
    *,
    repo_root: Path | None = None,
) -> dict[str, Any]:
    """Build a SARIF 2.1.0 dictionary covering one or more DiffReport/AuditReport objects."""
    rules_map: dict[str, dict[str, Any]] = {}
    results: list[dict[str, Any]] = []
    control_summaries: list[dict[str, Any]] = []

    for report, override_uri in items:
        fallback_uri = override_uri or _report_default_uri(report)
        if isinstance(report, DiffReport):
            if report.control_diff is not None and report.control_diff.has_controls:
                control_summaries.append(_control_diff_to_dict(report.control_diff))
        elif report.ros2_controls or report.transmissions:
            control_summaries.append(
                _control_audit_to_dict(report.ros2_controls, report.transmissions)
            )

        for reg in report.regressions:
            level = "error" if reg.severity == Severity.ERROR else "warning"
            if reg.code not in rules_map:
                desc = _SARIF_RULE_DESCRIPTIONS.get(
                    reg.code, f"robotdiff physical check '{reg.code}'."
                )
                rules_map[reg.code] = {
                    "id": reg.code,
                    "name": _pascal_case(reg.code),
                    "shortDescription": {"text": desc},
                    "defaultConfiguration": {"level": level},
                    "helpUri": _SARIF_HELP_URI,
                }

            raw_uri = (
                reg.source_uri
                if (reg.target_kind == "srdf" and reg.source_uri)
                else (override_uri or reg.source_uri or fallback_uri)
            )
            norm_uri = _normalize_sarif_uri(raw_uri, repo_root=repo_root)

            result: dict[str, Any] = {
                "ruleId": reg.code,
                "level": level,
                "message": {"text": reg.message},
            }
            if norm_uri:
                artifact_loc: dict[str, Any] = {"uri": norm_uri}
                if not norm_uri.startswith("/") and not (
                    len(norm_uri) >= 2 and norm_uri[1] == ":"
                ):
                    artifact_loc["uriBaseId"] = "%SRCROOT%"
                phys_loc: dict[str, Any] = {"artifactLocation": artifact_loc}
                if reg.source_line is not None and reg.source_line >= 1:
                    phys_loc["region"] = {"startLine": int(reg.source_line)}
                result["locations"] = [{"physicalLocation": phys_loc}]

            results.append(result)

    run_entry: dict[str, Any] = {
        "tool": {
            "driver": {
                "name": "robotdiff",
                "semanticVersion": _tool_version(),
                "informationUri": "https://github.com/paneendrakumar0/robotdiff",
                "rules": list(rules_map.values()),
            }
        },
        "results": results,
    }
    if control_summaries:
        run_entry["properties"] = {
            "controlInterfaces": (
                control_summaries[0] if len(control_summaries) == 1 else control_summaries
            )
        }

    return {
        "$schema": _SARIF_SCHEMA_URL,
        "version": "2.1.0",
        "runs": [run_entry],
    }


def format_sarif(
    report: DiffReport | AuditReport,
    *,
    artifact_uri: str | None = None,
    repo_root: Path | None = None,
) -> str:
    """Serialize regressions from a DiffReport or AuditReport as SARIF 2.1.0 JSON."""
    doc = build_sarif_document([(report, artifact_uri)], repo_root=repo_root)
    return json.dumps(doc, indent=2) + "\n"

