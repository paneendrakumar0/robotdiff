"""Generate RobotDiff architecture diagram assets (PNG and SVG)."""

from __future__ import annotations

import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch


def plot_architecture(out_dir: Path) -> None:
    """Render system architecture schematic illustrating RobotDiff's modular layers."""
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
    parser.add_argument("--out-dir", type=Path, default=Path("docs/figures"))
    args = parser.parse_args()
    args.out_dir.mkdir(parents=True, exist_ok=True)
    plot_architecture(args.out_dir)
    print(f"Generated architecture_diagram PNG/SVG in {args.out_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
