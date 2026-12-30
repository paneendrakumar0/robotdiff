"""Headless 3D ghost-diff renderer producing 1600x900 PNG and SVG visualizations."""

from __future__ import annotations

import math
import os
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import Literal

import numpy as np
import trimesh
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.backends.backend_svg import FigureCanvasSVG
from matplotlib.figure import Figure
from matplotlib.lines import Line2D
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch, Patch
from matplotlib.ticker import MaxNLocator
from mpl_toolkits.mplot3d import proj3d
from mpl_toolkits.mplot3d.art3d import Line3DCollection, Poly3DCollection
from numpy.typing import NDArray

from robotdiff.diff_engine import AuditReport, DiffReport, diff_models
from robotdiff.kinematics import KinematicsSummary, geometry_to_trimesh, se3_from_xyz_rpy
from robotdiff.models import Geometry, GeometryKind, Link, RobotModel, _StrEnum

DEFAULT_MAX_RENDER_TRIANGLES_PER_MESH = 6_000
DEFAULT_MAX_RENDER_SCENE_TRIANGLES = 48_000


def _render_budget(name: str, default: int) -> int:
    raw = os.environ.get(name, str(default)).strip()
    try:
        value = int(raw)
    except ValueError:
        return default
    return value if value > 0 else default


class RenderViews(_StrEnum):
    """Supported camera layout presets for ghost-diff renders."""

    ISO = "iso"
    QUAD = "quad"


_SLATE_HEX = "#64748B"
_SLATE_EDGE = "#1E293B"
_CRIMSON_HEX = "#EF4444"
_CRIMSON_EDGE = "#B91C1C"
_EMERALD_HEX = "#10B981"
_EMERALD_EDGE = "#047857"
_BG_HEX = "#F8FAFC"
_PANEL_HEX = "#FFFFFF"
_GRID_HEX = "#CBD5E1"
_TEXT_HEX = "#0F172A"
_MUTED_HEX = "#475569"

_LIGHT_KEY = np.array([0.45, -0.55, 0.70], dtype=np.float64)
_LIGHT_KEY /= np.linalg.norm(_LIGHT_KEY)
_LIGHT_FILL = np.array([-0.50, 0.45, 0.35], dtype=np.float64)
_LIGHT_FILL /= np.linalg.norm(_LIGHT_FILL)


@dataclass(slots=True)
class _MeshItem:
    vertices: NDArray[np.float64]
    faces: NDArray[np.int64]
    face_normals: NDArray[np.float64]
    feature_edges: NDArray[np.float64]  # shape (E, 2, 3)
    base_rgb: tuple[float, float, float]
    edge_rgba: tuple[float, float, float, float] | None
    alpha: float
    linewidth: float = 0.0


class _Arrow3D(FancyArrowPatch):
    """3D projected arrow for CoM shift visualization."""

    def __init__(
        self,
        xs: tuple[float, float],
        ys: tuple[float, float],
        zs: tuple[float, float],
        **kwargs: object,
    ) -> None:
        super().__init__((0, 0), (0, 0), **kwargs)
        self._verts3d = (xs, ys, zs)

    def do_3d_projection(self, renderer: object = None) -> float:
        xs3d, ys3d, zs3d = self._verts3d
        xs, ys, zs = proj3d.proj_transform(xs3d, ys3d, zs3d, self.axes.M)
        self.set_positions((xs[0], ys[0]), (xs[1], ys[1]))
        return float(np.min(zs))


def _audit_to_diff_shim(audit: AuditReport) -> DiffReport:
    return DiffReport(
        old_name=audit.model_name,
        new_name=audit.model_name,
        old_format=audit.source_format,
        new_format=audit.source_format,
        old_kinematics=audit.kinematics,
        new_kinematics=audit.kinematics,
        mass_old_kg=audit.mass_total_kg,
        mass_new_kg=audit.mass_total_kg,
        mass_delta_kg=0.0,
        mass_delta_pct=0.0,
        com_old_m=audit.com_world_m,
        com_new_m=audit.com_world_m,
        com_shift_vec_m=np.zeros(3, dtype=np.float64),
        com_shift_mm=0.0,
        reach_old_mm=audit.reach_mm,
        reach_new_mm=audit.reach_mm,
        reach_delta_mm=0.0,
        inertia_total_old=audit.inertia_total,
        inertia_total_new=audit.inertia_total,
        inertia_total_delta=np.zeros((3, 3), dtype=np.float64),
        principal_inertia_old=audit.principal_inertia,
        principal_inertia_new=audit.principal_inertia,
        principal_inertia_delta=np.zeros(3, dtype=np.float64),
        dof_old=audit.dof_count,
        dof_new=audit.dof_count,
        dof_delta=0,
        joint_positions=dict(audit.joint_positions),
        regressions=list(audit.regressions),
    )


def render_ghost_diff(
    old_model: RobotModel,
    new_model: RobotModel,
    output_path: str | Path,
    *,
    report: DiffReport | AuditReport | None = None,
    joint_positions: Mapping[str, float] | None = None,
    fmt: Literal["png", "svg"] | None = None,
    views: RenderViews | str = RenderViews.ISO,
    width_px: int | None = None,
    height_px: int | None = None,
    backend: Literal["auto", "matplotlib", "pyrender"] = "auto",
) -> Path:
    """Render a 3D ghost diff (or single-model audit view) to PNG or SVG."""
    out_path = Path(output_path)
    out_fmt = fmt or ("svg" if out_path.suffix.lower() == ".svg" else "png")
    view_mode = RenderViews(views)
    resolved_w = (
        width_px if width_px is not None else (1800 if view_mode == RenderViews.QUAD else 1600)
    )
    resolved_h = (
        height_px if height_px is not None else (1100 if view_mode == RenderViews.QUAD else 900)
    )

    audit_report = report if isinstance(report, AuditReport) else None
    diff_rep = (
        _audit_to_diff_shim(audit_report)
        if audit_report is not None
        else (
            report
            if isinstance(report, DiffReport)
            else diff_models(old_model, new_model, joint_positions=joint_positions)
        )
    )

    if backend == "pyrender" and out_fmt == "png" and _try_pyrender_available():
        return _render_with_matplotlib(
            old_model,
            new_model,
            diff_rep,
            out_path,
            out_fmt=out_fmt,
            view_mode=view_mode,
            width_px=resolved_w,
            height_px=resolved_h,
            audit_report=audit_report,
        )

    return _render_with_matplotlib(
        old_model,
        new_model,
        diff_rep,
        out_path,
        out_fmt=out_fmt,
        view_mode=view_mode,
        width_px=resolved_w,
        height_px=resolved_h,
        audit_report=audit_report,
    )


def _try_pyrender_available() -> bool:
    try:
        import pyrender  # noqa: F401
    except Exception:
        return False
    return True


def _hex_to_rgb(hex_color: str) -> tuple[float, float, float]:
    h = hex_color.lstrip("#")
    return (int(h[0:2], 16) / 255.0, int(h[2:4], 16) / 255.0, int(h[4:6], 16) / 255.0)


def _extract_sharp_edges(mesh: trimesh.Trimesh, angle_deg: float = 25.0) -> NDArray[np.int64]:
    """Return vertex-index pairs for sharp/creased edges so flat faces lack diagonal seams."""
    if len(mesh.faces) == 0 or len(mesh.face_adjacency) == 0:
        return np.empty((0, 2), dtype=np.int64)
    adj_angles = mesh.face_adjacency_angles
    mask = adj_angles >= math.radians(angle_deg)
    if not np.any(mask):
        return np.empty((0, 2), dtype=np.int64)
    return np.asarray(mesh.face_adjacency_edges[mask], dtype=np.int64)


def _downsample_mesh_faces(mesh: trimesh.Trimesh, max_faces: int) -> trimesh.Trimesh:
    if len(mesh.faces) <= max_faces or max_faces <= 0:
        return mesh
    idx = np.linspace(0, len(mesh.faces) - 1, max_faces, dtype=np.int64)
    sampled_faces = np.asarray(mesh.faces[idx], dtype=np.int64)
    uniq, inv = np.unique(sampled_faces.ravel(), return_inverse=True)
    return trimesh.Trimesh(
        vertices=np.asarray(mesh.vertices[uniq], dtype=np.float64),
        faces=inv.reshape(-1, 3),
        process=False,
    )


def _build_geometry_mesh(geom: Geometry) -> tuple[trimesh.Trimesh, bool]:
    """Return a local trimesh and whether sharp crease edges should be stroked."""
    if geom.kind == GeometryKind.BOX:
        mesh = geometry_to_trimesh(geom)
        if mesh is not None:
            return mesh, True
    elif geom.kind == GeometryKind.CYLINDER and geom.radius and geom.length:
        return trimesh.creation.cylinder(radius=geom.radius, height=geom.length, sections=28), True
    elif geom.kind == GeometryKind.SPHERE and geom.radius:
        return trimesh.creation.icosphere(subdivisions=2, radius=geom.radius), False
    elif geom.kind == GeometryKind.CAPSULE and geom.radius and geom.length:
        return (
            trimesh.creation.capsule(radius=geom.radius, height=geom.length, count=(16, 16)),
            False,
        )
    elif geom.kind == GeometryKind.MESH:
        try:
            mesh = geometry_to_trimesh(geom)
            if mesh is not None and len(mesh.faces) > 0:
                per_mesh_cap = _render_budget(
                    "ROBOTDIFF_MAX_RENDER_TRIANGLES_PER_MESH",
                    DEFAULT_MAX_RENDER_TRIANGLES_PER_MESH,
                )
                return _downsample_mesh_faces(mesh, per_mesh_cap), False
        except Exception:
            pass
        sx, sy, sz = (abs(v) * 0.08 or 0.08 for v in geom.scale)
        return trimesh.creation.box(extents=(sx, sy, sz)), True

    return trimesh.creation.box(extents=(0.05, 0.05, 0.05)), True


def _collect_link_meshes(
    link: Link,
    t_link: NDArray[np.float64],
    *,
    color_hex: str,
    edge_hex: str,
    alpha: float,
    linewidth: float,
) -> list[_MeshItem]:
    geoms = link.visuals if link.visuals else link.collisions
    base_rgb = _hex_to_rgb(color_hex)
    er, eg, eb = _hex_to_rgb(edge_hex)
    items: list[_MeshItem] = []

    for geom in geoms:
        mesh, show_edges = _build_geometry_mesh(geom)
        t_geom = t_link @ se3_from_xyz_rpy(geom.origin_xyz, geom.origin_rpy)
        rot = t_geom[:3, :3]
        trans = t_geom[:3, 3]
        verts_world = (rot @ mesh.vertices.T).T + trans
        normals_world = (rot @ mesh.face_normals.T).T
        norms = np.linalg.norm(normals_world, axis=1, keepdims=True)
        norms = np.where(norms > 1e-12, norms, 1.0)
        normals_world = normals_world / norms

        if show_edges:
            edge_idx = _extract_sharp_edges(mesh, angle_deg=30.0)
            feature_edges = (
                verts_world[edge_idx]
                if len(edge_idx) > 0
                else np.empty((0, 2, 3), dtype=np.float64)
            )
            edge_rgba: tuple[float, float, float, float] | None = (
                er,
                eg,
                eb,
                min(1.0, alpha + 0.30),
            )
        else:
            feature_edges = np.empty((0, 2, 3), dtype=np.float64)
            edge_rgba = None

        items.append(
            _MeshItem(
                vertices=verts_world,
                faces=np.asarray(mesh.faces, dtype=np.int64),
                face_normals=normals_world,
                feature_edges=feature_edges,
                base_rgb=base_rgb,
                edge_rgba=edge_rgba,
                alpha=alpha,
                linewidth=linewidth if show_edges else 0.0,
            )
        )
    return items


def _collect_scene_items(
    old_model: RobotModel,
    new_model: RobotModel,
    report: DiffReport,
) -> tuple[list[_MeshItem], KinematicsSummary, KinematicsSummary]:
    old_kin = report.old_kinematics
    new_kin = report.new_kinematics
    modified_names = {ld.name for ld in report.modified_links}
    items: list[_MeshItem] = []

    for name, link in old_model.links.items():
        if name not in old_kin.link_transforms:
            continue
        t_old = old_kin.link_transforms[name]
        if name not in new_model.links:
            items.extend(
                _collect_link_meshes(
                    link,
                    t_old,
                    color_hex=_CRIMSON_HEX,
                    edge_hex=_CRIMSON_EDGE,
                    alpha=0.40,
                    linewidth=1.1,
                )
            )
            continue

        t_new = new_kin.link_transforms.get(name)
        pose_changed = t_new is None or not np.allclose(t_old, t_new, atol=1e-6)
        if name in modified_names or pose_changed:
            items.extend(
                _collect_link_meshes(
                    link,
                    t_old,
                    color_hex=_CRIMSON_HEX,
                    edge_hex=_CRIMSON_EDGE,
                    alpha=0.40,
                    linewidth=1.1,
                )
            )
        else:
            items.extend(
                _collect_link_meshes(
                    link,
                    t_old,
                    color_hex=_SLATE_HEX,
                    edge_hex=_SLATE_EDGE,
                    alpha=0.85,
                    linewidth=1.0,
                )
            )

    for name, link in new_model.links.items():
        if name not in new_kin.link_transforms:
            continue
        t_new = new_kin.link_transforms[name]
        if name not in old_model.links:
            items.extend(
                _collect_link_meshes(
                    link,
                    t_new,
                    color_hex=_EMERALD_HEX,
                    edge_hex=_EMERALD_EDGE,
                    alpha=0.55,
                    linewidth=1.2,
                )
            )
            continue

        t_old = old_kin.link_transforms.get(name)
        pose_changed = t_old is None or not np.allclose(t_old, t_new, atol=1e-6)
        if name in modified_names or pose_changed:
            items.extend(
                _collect_link_meshes(
                    link,
                    t_new,
                    color_hex=_EMERALD_HEX,
                    edge_hex=_EMERALD_EDGE,
                    alpha=0.55,
                    linewidth=1.2,
                )
            )

    return items, old_kin, new_kin


def _shade_faces(item: _MeshItem) -> NDArray[np.float64]:
    key_dot = np.clip(item.face_normals @ _LIGHT_KEY, 0.0, 1.0)
    fill_dot = np.clip(item.face_normals @ _LIGHT_FILL, 0.0, 1.0)
    intensity = np.clip(0.45 + 0.50 * key_dot + 0.18 * fill_dot, 0.0, 1.05)

    n_faces = len(item.faces)
    rgba = np.empty((n_faces, 4), dtype=np.float64)
    rgba[:, 0] = np.clip(item.base_rgb[0] * intensity, 0.0, 1.0)
    rgba[:, 1] = np.clip(item.base_rgb[1] * intensity, 0.0, 1.0)
    rgba[:, 2] = np.clip(item.base_rgb[2] * intensity, 0.0, 1.0)
    rgba[:, 3] = item.alpha
    return rgba


def _collect_audit_items(audit: AuditReport, model: RobotModel) -> list[_MeshItem]:
    kin = audit.kinematics
    colliding = {
        name
        for pair in audit.collision_result.colliding_pairs
        for name in (pair.link_a, pair.link_b)
    }
    items: list[_MeshItem] = []
    for name, link in model.links.items():
        t_world = kin.link_transforms.get(name)
        if t_world is None:
            continue
        is_col = name in colliding
        items.extend(
            _collect_link_meshes(
                link,
                t_world,
                color_hex=_CRIMSON_HEX if is_col else _SLATE_HEX,
                edge_hex=_CRIMSON_EDGE if is_col else _SLATE_EDGE,
                alpha=0.72 if is_col else 0.85,
                linewidth=1.1 if is_col else 1.0,
            )
        )
    return items


def _enforce_scene_triangle_budget(items: list[_MeshItem]) -> None:
    budget = _render_budget(
        "ROBOTDIFF_MAX_RENDER_SCENE_TRIANGLES", DEFAULT_MAX_RENDER_SCENE_TRIANGLES
    )
    total_faces = sum(len(item.faces) for item in items)
    if total_faces <= budget or total_faces == 0:
        return
    ratio = budget / float(total_faces)
    for item in items:
        count = len(item.faces)
        if count <= 200:
            continue
        target = max(200, int(count * ratio))
        if target < count:
            idx = np.linspace(0, count - 1, target, dtype=np.int64)
            item.faces = item.faces[idx]
            item.face_normals = item.face_normals[idx]


def _render_with_matplotlib(
    old_model: RobotModel,
    new_model: RobotModel,
    report: DiffReport,
    output_path: Path,
    *,
    out_fmt: Literal["png", "svg"],
    view_mode: RenderViews,
    width_px: int,
    height_px: int,
    audit_report: AuditReport | None = None,
) -> Path:
    dpi = 100
    fig = Figure(figsize=(width_px / dpi, height_px / dpi), dpi=dpi, facecolor=_BG_HEX)
    if out_fmt == "svg":
        FigureCanvasSVG(fig)
    else:
        FigureCanvasAgg(fig)

    try:
        if audit_report is not None:
            items = _collect_audit_items(audit_report, new_model)
        else:
            items, _, _ = _collect_scene_items(old_model, new_model, report)
        xlim, ylim, zlim, dims = _compute_scene_bounds(items, report)
        _enforce_scene_triangle_budget(items)

        if view_mode == RenderViews.QUAD:
            specs = [
                (
                    "Isometric",
                    [0.020, 0.468, 0.470, 0.395],
                    (0.015, 0.512, 0.478, 0.476),
                    22.0,
                    -52.0,
                    "iso",
                ),
                (
                    "Top (XY)",
                    [0.510, 0.468, 0.470, 0.395],
                    (0.507, 0.512, 0.478, 0.476),
                    90.0,
                    -90.0,
                    "xy",
                ),
                (
                    "Front (XZ)",
                    [0.020, 0.055, 0.470, 0.395],
                    (0.015, 0.008, 0.478, 0.486),
                    0.0,
                    -90.0,
                    "xz",
                ),
                (
                    "Side (YZ)",
                    [0.510, 0.055, 0.470, 0.395],
                    (0.507, 0.008, 0.478, 0.486),
                    0.0,
                    0.0,
                    "yz",
                ),
            ]
            bg_ax = fig.add_axes([0.0, 0.048, 1.0, 0.822], facecolor="none", zorder=0)
            bg_ax.set_xlim(0.0, 1.0)
            bg_ax.set_ylim(0.0, 1.0)
            bg_ax.axis("off")
            for label, rect, (x0, y0, w, h), elev, azim, plane in specs:
                bg_ax.add_patch(
                    FancyBboxPatch(
                        (x0, y0),
                        w,
                        h,
                        boxstyle="round,pad=0.0,rounding_size=0.008",
                        facecolor=_PANEL_HEX,
                        edgecolor="#E2E8F0",
                        linewidth=1.1,
                    )
                )
                bg_ax.text(
                    x0 + 0.016,
                    y0 + h - 0.036,
                    label,
                    fontsize=10.0,
                    fontweight="bold",
                    color=_TEXT_HEX,
                    va="center",
                    bbox={
                        "boxstyle": "round,pad=0.28",
                        "facecolor": "#F1F5F9",
                        "edgecolor": "#CBD5E1",
                        "linewidth": 0.9,
                    },
                )
                ax = fig.add_axes(rect, projection="3d", facecolor="none", zorder=2)
                _populate_axis(
                    ax,
                    items=items,
                    report=report,
                    xlim=xlim,
                    ylim=ylim,
                    zlim=zlim,
                    dims=dims,
                    elev=elev,
                    azim=azim,
                    plane=plane,
                    compact=True,
                    zoom=1.12,
                )
            _draw_header_and_callouts(
                fig, report, header_y=0.878, header_h=0.122, audit_report=audit_report
            )
            _draw_legend(fig, horizontal=True)
        else:
            ax = fig.add_axes([0.02, 0.02, 0.96, 0.83], projection="3d", facecolor=_BG_HEX)
            _populate_axis(
                ax,
                items=items,
                report=report,
                xlim=xlim,
                ylim=ylim,
                zlim=zlim,
                dims=dims,
                elev=22.0,
                azim=-52.0,
                plane="iso",
                compact=False,
                zoom=1.18,
            )
            _draw_header_and_callouts(
                fig, report, header_y=0.86, header_h=0.14, audit_report=audit_report
            )
            _draw_legend(fig, horizontal=False)

        output_path.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(str(output_path), format=out_fmt, dpi=dpi, facecolor=_BG_HEX)
    finally:
        fig.clear()
    return output_path


def _compute_scene_bounds(
    items: list[_MeshItem],
    report: DiffReport,
) -> tuple[
    tuple[float, float],
    tuple[float, float],
    tuple[float, float],
    tuple[float, float, float],
]:
    all_points: list[NDArray[np.float64]] = [
        report.com_old_m.reshape(1, 3),
        report.com_new_m.reshape(1, 3),
    ]
    for item in items:
        all_points.append(item.vertices)

    pts = np.vstack(all_points)
    p_min = pts.min(axis=0)
    p_max = pts.max(axis=0)
    spans = np.maximum(p_max - p_min, 0.20)
    pad = spans * 0.18 + 0.04

    x_min, x_max = float(p_min[0] - pad[0]), float(p_max[0] + pad[0])
    y_min, y_max = float(p_min[1] - pad[1]), float(p_max[1] + pad[1])
    z_ground = min(0.0, float(p_min[2]))
    z_max = float(p_max[2] + pad[2])

    dx = max(x_max - x_min, 0.30)
    dy = max(y_max - y_min, 0.30)
    dz = max(z_max - z_ground, 0.25)
    return (x_min, x_min + dx), (y_min, y_min + dy), (z_ground, z_ground + dz), (dx, dy, dz)


def _populate_axis(
    ax: object,
    *,
    items: list[_MeshItem],
    report: DiffReport,
    xlim: tuple[float, float],
    ylim: tuple[float, float],
    zlim: tuple[float, float],
    dims: tuple[float, float, float],
    elev: float,
    azim: float,
    plane: Literal["iso", "xy", "xz", "yz"],
    compact: bool,
    zoom: float,
) -> None:
    ax.view_init(elev=elev, azim=azim)
    ax.set_proj_type("ortho")

    all_tris: list[NDArray[np.float64]] = []
    all_face_colors: list[NDArray[np.float64]] = []
    for item in items:
        all_tris.append(item.vertices[item.faces])
        all_face_colors.append(_shade_faces(item))
        if len(item.feature_edges) > 0 and item.edge_rgba is not None:
            edge_coll = Line3DCollection(
                item.feature_edges,
                colors=[item.edge_rgba],
                linewidths=item.linewidth,
                zorder=3,
            )
            ax.add_collection3d(edge_coll)

    if all_tris:
        merged_tris = np.concatenate(all_tris, axis=0)
        merged_colors = np.concatenate(all_face_colors, axis=0)
        poly = Poly3DCollection(
            merged_tris,
            facecolors=merged_colors,
            edgecolors="none",
            antialiased=True,
            zsort="average",
            zorder=2,
        )
        ax.add_collection3d(poly)

    _draw_ground_grid(ax, xlim=xlim, ylim=ylim, z_level=zlim[0])

    com_old = report.com_old_m
    com_new = report.com_new_m
    marker_size = 90 if compact else 110
    ax.scatter(
        [com_old[0]],
        [com_old[1]],
        [com_old[2]],
        color=_CRIMSON_HEX,
        edgecolor="#FFFFFF",
        linewidth=1.5,
        s=marker_size,
        depthshade=False,
        zorder=10,
    )
    ax.scatter(
        [com_new[0]],
        [com_new[1]],
        [com_new[2]],
        color=_EMERALD_HEX,
        edgecolor="#FFFFFF",
        linewidth=1.5,
        s=marker_size,
        depthshade=False,
        zorder=11,
    )

    if report.com_shift_mm > 0.5:
        arrow = _Arrow3D(
            (float(com_old[0]), float(com_new[0])),
            (float(com_old[1]), float(com_new[1])),
            (float(com_old[2]), float(com_new[2])),
            mutation_scale=14 if compact else 16,
            lw=2.1 if compact else 2.4,
            arrowstyle="-|>",
            color="#0F172A",
            zorder=12,
        )
        ax.add_artist(arrow)

    ax.set_xlim(xlim)
    ax.set_ylim(ylim)
    ax.set_zlim(zlim)
    ax.set_box_aspect(dims, zoom=zoom)

    pad = 8
    zpad = 13 if compact else 8
    ax.xaxis.set_major_locator(MaxNLocator(nbins=5))
    ax.yaxis.set_major_locator(MaxNLocator(nbins=3))
    ax.zaxis.set_major_locator(MaxNLocator(nbins=4 if compact else 5))
    ax.tick_params(colors=_MUTED_HEX, labelsize=8.0 if compact else 8.5, pad=2)

    if plane == "xy":
        ax.set_xlabel("X (m)", fontsize=8.5, color=_MUTED_HEX, labelpad=pad)
        ax.set_ylabel("Y (m)", fontsize=8.5, color=_MUTED_HEX, labelpad=10)
        ax.set_zlabel("")
        ax.set_zticks([])
    elif plane == "xz":
        ax.set_xlabel("X (m)", fontsize=8.5, color=_MUTED_HEX, labelpad=pad)
        ax.set_zlabel("Z (m)", fontsize=8.5, color=_MUTED_HEX, labelpad=zpad)
        ax.set_ylabel("")
        ax.set_yticks([])
    elif plane == "yz":
        ax.set_ylabel("Y (m)", fontsize=8.5, color=_MUTED_HEX, labelpad=pad)
        ax.set_zlabel("Z (m)", fontsize=8.5, color=_MUTED_HEX, labelpad=zpad)
        ax.set_xlabel("")
        ax.set_xticks([])
    else:
        fs = 9.0 if compact else 9.5
        ax.set_xlabel("X (m)", fontsize=fs, color=_MUTED_HEX, labelpad=pad)
        ax.set_ylabel("Y (m)", fontsize=fs, color=_MUTED_HEX, labelpad=pad)
        ax.set_zlabel("Z (m)", fontsize=fs, color=_MUTED_HEX, labelpad=pad)

    for pane in (ax.xaxis.pane, ax.yaxis.pane, ax.zaxis.pane):
        pane.fill = False
        pane.set_edgecolor("#E2E8F0")
    ax.grid(False)


def _draw_ground_grid(
    ax: object,
    *,
    xlim: tuple[float, float],
    ylim: tuple[float, float],
    z_level: float,
) -> None:
    span = max(xlim[1] - xlim[0], ylim[1] - ylim[0])
    raw_step = span / 8.0
    mag = 10.0 ** math.floor(math.log10(max(raw_step, 1e-6)))
    step = next((f * mag for f in (1.0, 2.0, 5.0, 10.0) if f * mag >= raw_step), mag)

    x_start = math.ceil(xlim[0] / step) * step
    y_start = math.ceil(ylim[0] / step) * step
    xs = np.arange(x_start, xlim[1] + step * 0.1, step)
    ys = np.arange(y_start, ylim[1] + step * 0.1, step)

    for x in xs:
        ax.plot([x, x], [ylim[0], ylim[1]], [z_level, z_level], color=_GRID_HEX, lw=0.6, alpha=0.55)
    for y in ys:
        ax.plot([xlim[0], xlim[1]], [y, y], [z_level, z_level], color=_GRID_HEX, lw=0.6, alpha=0.55)


def _draw_header_and_callouts(
    fig: Figure,
    report: DiffReport,
    *,
    header_y: float = 0.86,
    header_h: float = 0.14,
    audit_report: AuditReport | None = None,
) -> None:
    header_ax = fig.add_axes([0.0, header_y, 1.0, header_h], facecolor=_PANEL_HEX)
    header_ax.set_xlim(0.0, 1.0)
    header_ax.set_ylim(0.0, 1.0)
    header_ax.axis("off")

    header_ax.add_patch(
        FancyBboxPatch(
            (0.0, 0.0),
            1.0,
            1.0,
            boxstyle="square,pad=0",
            facecolor=_PANEL_HEX,
            edgecolor="#E2E8F0",
            linewidth=1.0,
        )
    )
    header_ax.plot([0.0, 1.0], [0.01, 0.01], color="#CBD5E1", lw=1.2)

    if audit_report is not None:
        title = f"robotdiff audit  |  {audit_report.model_name} ({audit_report.source_format})"
    else:
        title = (
            f"robotdiff  |  {report.old_name} ({report.old_format})  ->  "
            f"{report.new_name} ({report.new_format})"
        )
    header_ax.text(
        0.025,
        0.74,
        title,
        fontsize=15,
        fontweight="bold",
        color=_TEXT_HEX,
        va="center",
    )

    if report.has_errors:
        reg_text = f"Regressions: {report.error_count} ERR, {report.warning_count} WARN"
        reg_bg, reg_fg, reg_edge = "#FEE2E2", "#991B1B", "#FCA5A5"
    elif report.warning_count > 0:
        reg_text = f"Warnings: {report.warning_count}"
        reg_bg, reg_fg, reg_edge = "#FEF3C7", "#92400E", "#FCD34D"
    else:
        reg_text = "Regressions: None"
        reg_bg, reg_fg, reg_edge = "#D1FAE5", "#065F46", "#6EE7B7"

    if audit_report is not None:
        col_cnt = len(audit_report.collision_result.colliding_pairs)
        pills = [
            (f"Mass: {audit_report.mass_total_kg:.2f} kg", "#F1F5F9", _TEXT_HEX, "#CBD5E1"),
            (f"Reach: {audit_report.reach_mm:.1f} mm", "#F1F5F9", _TEXT_HEX, "#CBD5E1"),
            (f"DOFs: {audit_report.dof_count}", "#F1F5F9", _TEXT_HEX, "#CBD5E1"),
            (f"Self-Collisions: {col_cnt}", "#F1F5F9", _TEXT_HEX, "#CBD5E1"),
            (reg_text, reg_bg, reg_fg, reg_edge),
        ]
    else:
        mass_pct = f" ({report.mass_delta_pct:+.1f}%)" if report.mass_delta_pct is not None else ""
        pills = [
            (f"Mass: {report.mass_delta_kg:+.2f} kg{mass_pct}", "#F1F5F9", _TEXT_HEX, "#CBD5E1"),
            (f"CoM Shift: {report.com_shift_mm:.1f} mm", "#F1F5F9", _TEXT_HEX, "#CBD5E1"),
            (f"Reach: {report.reach_delta_mm:+.1f} mm", "#F1F5F9", _TEXT_HEX, "#CBD5E1"),
            (f"DOFs: {report.dof_old} -> {report.dof_new}", "#F1F5F9", _TEXT_HEX, "#CBD5E1"),
            (reg_text, reg_bg, reg_fg, reg_edge),
        ]

    x_cursor = 0.025
    gap = 0.012
    for text, bg, fg, edge in pills:
        pill_w = max(0.11, 0.022 + len(text) * 0.0066)
        header_ax.add_patch(
            FancyBboxPatch(
                (x_cursor, 0.14),
                pill_w,
                0.38,
                boxstyle="round,pad=0.0,rounding_size=0.012",
                facecolor=bg,
                edgecolor=edge,
                linewidth=1.1,
            )
        )
        header_ax.text(
            x_cursor + pill_w * 0.5,
            0.33,
            text,
            fontsize=10.5,
            fontweight="bold",
            color=fg,
            ha="center",
            va="center",
        )
        x_cursor += pill_w + gap


def _draw_legend(fig: Figure, *, horizontal: bool = False) -> None:
    handles = [
        Patch(facecolor=_SLATE_HEX, edgecolor=_SLATE_EDGE, alpha=0.85, label="Unchanged Link"),
        Patch(
            facecolor=_CRIMSON_HEX,
            edgecolor=_CRIMSON_EDGE,
            alpha=0.55,
            label="Old / Removed Geometry",
        ),
        Patch(
            facecolor=_EMERALD_HEX,
            edgecolor=_EMERALD_EDGE,
            alpha=0.65,
            label="New / Added Geometry",
        ),
        Line2D(
            [0],
            [0],
            marker="o",
            color="none",
            markerfacecolor=_CRIMSON_HEX,
            markeredgecolor="#FFFFFF",
            markersize=9,
            label="Old CoM",
        ),
        Line2D(
            [0],
            [0],
            marker="o",
            color="none",
            markerfacecolor=_EMERALD_HEX,
            markeredgecolor="#FFFFFF",
            markersize=9,
            label="New CoM",
        ),
        Line2D([0], [0], color="#0F172A", lw=2.2, marker=">", markersize=6, label="CoM Shift"),
    ]
    if horizontal:
        fig.legend(
            handles=handles,
            loc="lower center",
            bbox_to_anchor=(0.5, 0.008),
            frameon=True,
            facecolor=_PANEL_HEX,
            edgecolor="#CBD5E1",
            framealpha=0.96,
            fontsize=9.5,
            ncol=6,
        )
    else:
        fig.legend(
            handles=handles,
            loc="lower left",
            bbox_to_anchor=(0.025, 0.03),
            frameon=True,
            facecolor=_PANEL_HEX,
            edgecolor="#CBD5E1",
            framealpha=0.96,
            fontsize=9.5,
            ncol=1,
        )
