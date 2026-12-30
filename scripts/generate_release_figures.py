"""Generate publication-quality Phase 8 compatibility, numerical, and architecture figures."""

from __future__ import annotations

import argparse
import json
from collections import Counter, defaultdict
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import FancyBboxPatch


def plot_format_compatibility(full645: dict, out_dir: Path) -> None:
    """Plot representation-level format outcomes (645) and unique-robot outcomes (500)."""
    reps = full645["results"]
    statuses = ["passed", "partially_supported", "unsupported", "upstream_invalid", "unresolved"]
    status_labels = [
        "Passed",
        "Partially Supported",
        "Unsupported",
        "Upstream Invalid",
        "Unresolved",
    ]
    colors = ["#1b9e77", "#66a61e", "#7570b3", "#e6ab02", "#d95f02"]

    formats = ["urdf", "xacro", "mjcf", "sdf", "usd"]
    fmt_names = ["URDF (225)", "Xacro (259)", "MJCF (109)", "SDF (49)", "OpenUSD (3)"]
    counts: dict[str, Counter[str]] = defaultdict(Counter)
    for row in reps:
        counts[row["format"]][row["status"]] += 1

    fig, (ax1, ax2) = plt.subplots(
        1, 2, figsize=(13.5, 5.4), dpi=220, gridspec_kw={"width_ratios": [1.55, 1.0]}
    )

    x = np.arange(len(formats))
    bottom = np.zeros(len(formats))
    for st, label, color in zip(statuses, status_labels, colors, strict=True):
        vals = np.array([counts[f][st] for f in formats], dtype=float)
        ax1.bar(x, vals, bottom=bottom, label=label, color=color, width=0.58)
        for idx, val in enumerate(vals):
            if val >= 10:
                ax1.text(
                    x[idx],
                    bottom[idx] + val / 2.0,
                    f"{int(val)}",
                    ha="center",
                    va="center",
                    color="white",
                    fontsize=8.5,
                    fontweight="bold",
                )
        bottom += vals

    for idx, tot in enumerate(bottom):
        ax1.text(
            x[idx], tot + 4, f"{int(tot)}", ha="center", va="bottom", fontsize=9, fontweight="bold"
        )

    ax1.set_xticks(x, fmt_names)
    ax1.set_ylabel("Pinned Description Representations (Total = 645)")
    ax1.set_title("A. Representation Outcomes by Format (n = 645)")
    ax1.set_ylim(0, 290)
    ax1.grid(axis="y", linestyle=":", alpha=0.45)
    ax1.spines["top"].set_visible(False)
    ax1.spines["right"].set_visible(False)

    # Panel B: Unique physical robots (500)
    robot_counts = full645["summary"]["physical_robot_statuses"]
    y_pos = np.arange(len(statuses))
    r_vals = [robot_counts.get(st, 0) for st in statuses]
    ax2.barh(y_pos, r_vals, color=colors, height=0.55)
    ax2.invert_yaxis()
    ax2.set_yticks(y_pos, status_labels)
    for idx, val in enumerate(r_vals):
        pct = 100.0 * val / 500.0
        ax2.text(
            val + 4,
            idx,
            f"{val} ({pct:.1f}%)",
            va="center",
            ha="left",
            fontsize=9,
            fontweight="bold",
        )
    ax2.set_xlabel("Distinct Physical Robots (Total = 500)")
    ax2.set_title("B. Physical Robot Outcomes (405 / 500 Operational)")
    ax2.set_xlim(0, 295)
    ax2.grid(axis="x", linestyle=":", alpha=0.45)
    ax2.spines["top"].set_visible(False)
    ax2.spines["right"].set_visible(False)

    handles, labels = ax1.get_legend_handles_labels()
    fig.legend(
        handles, labels, loc="upper center", ncol=5, frameon=False, bbox_to_anchor=(0.5, 0.99)
    )
    fig.suptitle(
        "RobotDiff Model Zoo Compatibility Breakdown (Commit 2971c42, Zero Crashes)",
        fontsize=12.5,
        fontweight="bold",
        y=1.05,
    )
    plt.tight_layout(rect=(0, 0, 1, 0.93))
    for ext in ("png", "svg"):
        fig.savefig(out_dir / f"format_compatibility_645.{ext}", bbox_inches="tight")
    plt.close(fig)


def plot_numerical_validation(num100: dict, out_dir: Path) -> None:
    """Plot measured max errors vs reference tolerances across MuJoCo, Pinocchio, and Coal."""
    rows = num100["results"]

    engine_metrics = {
        "Pinocchio": [
            ("total_mass", "Mass"),
            ("com", "CoM"),
            ("inertia_3x3", "Inertia"),
            ("fk_translation", "FK Pos"),
            ("fk_orientation", "FK Rot"),
            ("jacobian_6xn", "Jacobian"),
            ("gravity_loads", "Gravity"),
        ],
        "MuJoCo": [
            ("total_mass", "Mass"),
            ("com", "CoM"),
            ("inertia_3x3", "Inertia"),
            ("fk_translation", "FK Pos"),
            ("fk_orientation", "FK Rot"),
            ("jacobian_6xn", "Jacobian"),
            ("gravity_loads", "Gravity"),
        ],
    }

    fig, (ax1, ax2) = plt.subplots(
        1, 2, figsize=(13.5, 5.4), dpi=220, gridspec_kw={"width_ratios": [1.5, 1.0]}
    )

    labels_all: list[str] = []
    data_all: list[list[float]] = []
    box_colors: list[str] = []
    positions: list[float] = []
    pos = 0.0
    for engine, color in [("Pinocchio", "#2b8cbe"), ("MuJoCo", "#e6550d")]:
        for qkey, qlabel in engine_metrics[engine]:
            vals: list[float] = []
            for row in rows:
                for chk in row.get("reference_checks", []):
                    if chk.get("reference") == engine:
                        q = chk.get("quantities", {}).get(qkey, {})
                        if q.get("status") in ("passed", "failed") and q.get("max") is not None:
                            vals.append(max(float(q["max"]), 1e-18))
            labels_all.append(f"{engine[:3]}\n{qlabel}")
            data_all.append(vals)
            box_colors.append(color)
            positions.append(pos)
            pos += 1.0
        pos += 0.6

    bp = ax1.boxplot(
        data_all,
        positions=positions,
        widths=0.58,
        patch_artist=True,
        showfliers=True,
        flierprops={"marker": "o", "markersize": 3.5, "alpha": 0.6},
    )
    for patch, color in zip(bp["boxes"], box_colors, strict=True):
        patch.set_facecolor(color)
        patch.set_alpha(0.65)
    for med in bp["medians"]:
        med.set_color("black")
        med.set_linewidth(1.4)

    ax1.axhline(1e-8, color="#d7301f", linestyle="--", linewidth=1.3, label="Pass Tolerance (1e-8)")
    ax1.set_yscale("log")
    ax1.set_ylim(1e-18, 1e-2)
    ax1.set_xticks(positions, labels_all, fontsize=7.5)
    ax1.set_ylabel("Max Absolute / Normalized Error (log10)")
    ax1.set_title("A. Kinematics, Inertial & Gravity Errors (124 Robots, 100 Poses/Robot)")
    ax1.grid(axis="y", linestyle=":", alpha=0.45)
    ax1.legend(loc="upper right", frameon=True, fontsize=8.5)
    ax1.spines["top"].set_visible(False)
    ax1.spines["right"].set_visible(False)

    # Panel B: Category evaluation counts
    cats = num100["summary"]["by_category"]
    cat_names = sorted(cats.keys())
    cat_labels = [c.replace("_", " ").title() for c in cat_names]
    all_passed = [cats[c]["all_passed"] for c in cat_names]
    partial_or_exc = [cats[c]["evaluated"] - cats[c]["all_passed"] for c in cat_names]
    y = np.arange(len(cat_names))

    ax2.barh(y, all_passed, color="#1b9e77", label="All Applicable Checks Passed (111)")
    ax2.barh(
        y,
        partial_or_exc,
        left=all_passed,
        color="#fdae6b",
        label="Documented Exception / Grazing Band (13)",
    )
    ax2.invert_yaxis()
    ax2.set_yticks(y, cat_labels, fontsize=8.5)
    for idx, c in enumerate(cat_names):
        ev = cats[c]["evaluated"]
        ap = cats[c]["all_passed"]
        ax2.text(ev + 0.35, idx, f"{ap}/{ev}", va="center", ha="left", fontsize=8)
    ax2.set_xlim(0, 31)
    ax2.set_xlabel("Evaluated Distinct Physical Robots (Total = 124)")
    ax2.set_title("B. Multi-Engine Pass Rate by Category (MuJoCo + Pinocchio + Coal)")
    ax2.grid(axis="x", linestyle=":", alpha=0.45)
    ax2.legend(loc="lower right", frameon=True, fontsize=8)
    ax2.spines["top"].set_visible(False)
    ax2.spines["right"].set_visible(False)

    fig.suptitle(
        "RobotDiff Independent Multi-Engine Numerical Validation (Seed 20261228)",
        fontsize=12.5,
        fontweight="bold",
        y=1.02,
    )
    plt.tight_layout()
    for ext in ("png", "svg"):
        fig.savefig(out_dir / f"numerical_validation_124.{ext}", bbox_inches="tight")
    plt.close(fig)


def plot_architecture(out_dir: Path) -> None:
    """Render clean system architecture schematic illustrating the 5 layers."""
    fig, ax = plt.subplots(figsize=(12.5, 6.2), dpi=220)
    ax.set_xlim(0, 12.5)
    ax.set_ylim(0, 6.2)
    ax.axis("off")

    def draw_box(x: float, y: float, w: float, h: float, title: str, body: str, color: str) -> None:
        patch = FancyBboxPatch(
            (x, y),
            w,
            h,
            boxstyle="round,pad=0.1,rounding_size=0.14",
            facecolor=color,
            edgecolor="#2f3b4c",
            linewidth=1.3,
        )
        ax.add_patch(patch)
        ax.text(
            x + w / 2,
            y + h - 0.34,
            title,
            ha="center",
            va="top",
            fontsize=9.5,
            fontweight="bold",
            color="#102030",
        )
        ax.text(
            x + w / 2,
            y + (h - 0.45) / 2,
            body,
            ha="center",
            va="center",
            fontsize=8.0,
            color="#203040",
        )

    def arrow(x1: float, y1: float, x2: float, y2: float) -> None:
        ax.annotate(
            "",
            xy=(x2, y2),
            xytext=(x1, y1),
            arrowprops={"arrowstyle": "-|>", "color": "#2f3b4c", "lw": 1.4},
        )

    layer1 = (
        "URDF | Xacro | MJCF | SDF | OpenUSD (.usda/pxr) | Git ref:path | zoo:<id>@<fmt> "
        "(500 robots, 645 reps, 0 bundled assets)\nModelCache: HTTPS + 40-char SHA pins | "
        "git ls-tree preflight (250 MiB) | gzip/zip counters | RLIMIT_FSIZE | 41 gated"
    )
    draw_box(
        0.3,
        4.6,
        11.9,
        1.15,
        "1. Inputs, Git Ref Specs & Bounded Model Zoo (robotdiff.zoo / registry.json)",
        layer1,
        "#e6f2ff",
    )
    layer2 = (
        "urdf_parser | xacro_parser (AST whitelist, insert_block, load_yaml) | "
        "mjcf_parser (defaults, float32 mesh inertia, pivots) | sdf | usd\n"
        "-> Unified RobotModel IR: Links, Mass/CoM/Inertia tensors, Joints, "
        "Geometries, Controls, Transmissions, SRDF, Warnings"
    )
    draw_box(
        0.3,
        3.15,
        11.9,
        1.05,
        "2. Hardened Zero-ROS Parsers & Normalized IR (parsers/, models.py)",
        layer2,
        "#edf8e9",
    )
    layer3a = (
        "kinematics.py | analysis.py | collision.py\n"
        "SE(3) FK, Parallel Axis Inertia, 6xN Jacobian,\n"
        "Gravity Torques, Monte Carlo Sweep, GJK"
    )
    draw_box(0.3, 1.7, 3.7, 1.05, "3A. Analytical Physics Core", layer3a, "#fff7bc")
    layer3b = (
        "diff_engine.py | config.py | srdf.py | impact.py\n"
        "Link/Joint/Control deltas, .robotdiff.yml\n"
        "budgets, SRDF check, cross-format match"
    )
    draw_box(4.4, 1.7, 3.7, 1.05, "3B. Diff & Policy Engine", layer3b, "#fde0dd")
    layer3c = (
        "zoo/cross_format.py | scripts/\n"
        "MuJoCo 4.2.0 | Pinocchio 4.1.0 | Coal 3.0.3\n"
        "Subprocess RLIMIT_AS + timeout isolation"
    )
    draw_box(8.5, 1.7, 3.7, 1.05, "3C. Reference Adapters", layer3c, "#efedf5")
    layer4 = (
        "CLI (robotdiff / robotdiff models) | Headless PNG/SVG (strided decimation) | "
        "Interactive Three.js HTML\n"
        "JSON / Markdown / SARIF 2.1.0 | GitHub Action (robotdiff-ci fork-safe) | "
        "Pre-commit (robotdiff-hook) | Stdio MCP"
    )
    draw_box(
        0.3,
        0.25,
        11.9,
        1.05,
        "4. Renderers, Formatters & Automation Surfaces",
        layer4,
        "#f0f0f0",
    )

    arrow(6.25, 4.6, 6.25, 4.2)
    arrow(2.15, 3.15, 2.15, 2.75)
    arrow(6.25, 3.15, 6.25, 2.75)
    arrow(10.35, 3.15, 10.35, 2.75)
    arrow(2.15, 1.7, 2.15, 1.3)
    arrow(6.25, 1.7, 6.25, 1.3)
    arrow(10.35, 1.7, 10.35, 1.3)

    fig.suptitle(
        "RobotDiff v1.5.0 System & Security Architecture",
        fontsize=12.5,
        fontweight="bold",
        y=0.99,
    )
    for ext in ("png", "svg"):
        fig.savefig(out_dir / f"architecture_diagram.{ext}", bbox_inches="tight")
    plt.close(fig)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--full645", type=Path, default=Path("validation/zoo_full_645_results.json")
    )
    parser.add_argument(
        "--num100", type=Path, default=Path("validation/zoo_numerical_100_results.json")
    )
    parser.add_argument("--out-dir", type=Path, default=Path("docs/figures"))
    args = parser.parse_args()

    args.out_dir.mkdir(parents=True, exist_ok=True)
    full645 = json.loads(args.full645.read_text(encoding="utf-8"))
    num100 = json.loads(args.num100.read_text(encoding="utf-8"))

    plot_format_compatibility(full645, args.out_dir)
    plot_numerical_validation(num100, args.out_dir)
    plot_architecture(args.out_dir)
    print(f"Generated 6 figure files in {args.out_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
