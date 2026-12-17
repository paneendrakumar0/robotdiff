"""Self-contained interactive 3D HTML ghost-diff viewer."""

from __future__ import annotations

import json
import math
from collections.abc import Mapping
from pathlib import Path
from typing import Any

import numpy as np
import trimesh
from numpy.typing import NDArray

from robotdiff.diff_engine import AuditReport, DiffReport, LinkDiff, diff_models
from robotdiff.kinematics import geometry_to_trimesh, se3_from_xyz_rpy
from robotdiff.models import Geometry, Link, RobotModel

_MAX_FACES_PER_GEOM = 6000
_MAX_TOTAL_FACES = 45000


def render_html_diff(
    old_model: RobotModel,
    new_model: RobotModel,
    output_path: str | Path,
    *,
    report: DiffReport | AuditReport | None = None,
    joint_positions: Mapping[str, float] | None = None,
) -> Path:
    """Export a standalone interactive 3D Three.js HTML viewer for old vs. new models."""
    if isinstance(report, AuditReport):
        diff_rep = DiffReport(
            old_name=report.model_name,
            new_name=report.model_name,
            old_format=report.source_format,
            new_format=report.source_format,
            old_kinematics=report.kinematics,
            new_kinematics=report.kinematics,
            mass_old_kg=report.mass_total_kg,
            mass_new_kg=report.mass_total_kg,
            mass_delta_kg=0.0,
            mass_delta_pct=0.0,
            com_old_m=report.com_world_m,
            com_new_m=report.com_world_m,
            com_shift_vec_m=np.zeros(3, dtype=np.float64),
            com_shift_mm=0.0,
            reach_old_mm=report.reach_mm,
            reach_new_mm=report.reach_mm,
            reach_delta_mm=0.0,
            inertia_total_old=report.inertia_total,
            inertia_total_new=report.inertia_total,
            inertia_total_delta=np.zeros((3, 3), dtype=np.float64),
            principal_inertia_old=report.principal_inertia,
            principal_inertia_new=report.principal_inertia,
            principal_inertia_delta=np.zeros(3, dtype=np.float64),
            dof_old=report.dof_count,
            dof_new=report.dof_count,
            dof_delta=0,
            joint_positions=dict(report.joint_positions),
            regressions=list(report.regressions),
        )
        title_str = f"robotdiff audit | {report.model_name}"
    else:
        diff_rep = (
            report
            if report is not None
            else diff_models(old_model, new_model, joint_positions=joint_positions)
        )
        title_str = f"robotdiff | {diff_rep.old_name} -> {diff_rep.new_name}"

    payload = _build_scene_payload(old_model, new_model, diff_rep)
    safe_json = json.dumps(payload, separators=(",", ":")).replace("</", "<\\/")

    html_doc = _HTML_TEMPLATE.replace("__ROBOTDIFF_PAYLOAD_JSON__", safe_json).replace(
        "__PAGE_TITLE__",
        _escape_html(title_str),
    )

    out = Path(output_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(html_doc, encoding="utf-8")
    return out


def _escape_html(text: str) -> str:
    return (
        text.replace("&", "&amp;")
        .replace("<", "&lt;")
        .replace(">", "&gt;")
        .replace('"', "&quot;")
    )


def _build_scene_payload(
    old_model: RobotModel,
    new_model: RobotModel,
    report: DiffReport,
) -> dict[str, Any]:
    old_kin = report.old_kinematics
    new_kin = report.new_kinematics

    modified_map: dict[str, LinkDiff] = {d.name: d for d in report.modified_links}
    added_set = {link.name for link in report.added_links}
    removed_set = {link.name for link in report.removed_links}
    changed_links = set(modified_map) | added_set | removed_set

    mesh_entries: list[dict[str, Any]] = []
    all_pts: list[NDArray[np.float64]] = [
        report.com_old_m.reshape(1, 3),
        report.com_new_m.reshape(1, 3),
    ]

    # Collect link entries across old and new models with stable ordering.
    ordered_link_names: list[str] = list(new_model.links)
    for lname in old_model.links:
        if lname not in new_model.links:
            ordered_link_names.append(lname)

    for link_name in ordered_link_names:
        in_old = link_name in old_model.links
        in_new = link_name in new_model.links

        if in_old and in_new:
            old_link = old_model.links[link_name]
            new_link = new_model.links[link_name]
            t_old = old_kin.link_transforms.get(link_name, np.eye(4))
            t_new = new_kin.link_transforms.get(link_name, np.eye(4))
            same_pose = bool(np.allclose(t_old, t_new, atol=1e-6))

            if link_name not in changed_links and same_pose:
                _append_link_meshes(mesh_entries, all_pts, new_link, t_new, role="unchanged")
            else:
                _append_link_meshes(mesh_entries, all_pts, old_link, t_old, role="old")
                _append_link_meshes(mesh_entries, all_pts, new_link, t_new, role="new")
        elif in_old:
            old_link = old_model.links[link_name]
            t_old = old_kin.link_transforms.get(link_name, np.eye(4))
            _append_link_meshes(mesh_entries, all_pts, old_link, t_old, role="old")
        elif in_new:
            new_link = new_model.links[link_name]
            t_new = new_kin.link_transforms.get(link_name, np.eye(4))
            _append_link_meshes(mesh_entries, all_pts, new_link, t_new, role="new")

    _enforce_face_budget(mesh_entries, _MAX_TOTAL_FACES)

    pts = np.vstack(all_pts) if all_pts else np.array([[0.0, 0.0, 0.0]])
    p_min = pts.min(axis=0)
    p_max = pts.max(axis=0)
    center = 0.5 * (p_min + p_max)
    radius = max(float(np.linalg.norm(p_max - p_min)) * 0.5, 0.25)

    child_to_joint_new = {j.child: j.name for j in new_model.joints.values()}
    child_to_joint_old = {j.child: j.name for j in old_model.joints.values()}
    gravity_by_joint = {g.joint_name: g for g in report.gravity_diffs}

    links_info: dict[str, dict[str, Any]] = {}
    for link_name in ordered_link_names:
        old_link = old_model.links.get(link_name)
        new_link = new_model.links.get(link_name)
        if link_name in added_set:
            status = "added"
        elif link_name in removed_set:
            status = "removed"
        elif link_name in modified_map:
            status = "modified"
        else:
            t_old = old_kin.link_transforms.get(link_name)
            t_new = new_kin.link_transforms.get(link_name)
            moved = (
                t_old is not None
                and t_new is not None
                and not bool(np.allclose(t_old, t_new, atol=1e-6))
            )
            status = "moved" if moved else "unchanged"

        ldiff = modified_map.get(link_name)
        jname = child_to_joint_new.get(link_name) or child_to_joint_old.get(link_name)
        gd = gravity_by_joint.get(jname) if jname else None

        links_info[link_name] = {
            "name": link_name,
            "status": status,
            "mass_old_kg": round(old_link.mass, 6) if old_link else None,
            "mass_new_kg": round(new_link.mass, 6) if new_link else None,
            "mass_delta_kg": (
                round(new_link.mass - old_link.mass, 6) if (old_link and new_link) else None
            ),
            "com_shift_mm": round(ldiff.com_shift_mm, 3) if ldiff else 0.0,
            "inertia_changed": bool(ldiff.inertia_changed) if ldiff else False,
            "principal_inertia_old": (
                [round(float(x), 6) for x in ldiff.principal_inertia_old]
                if ldiff
                else (
                    [round(float(x), 6) for x in _link_principal(old_link)]
                    if old_link
                    else None
                )
            ),
            "principal_inertia_new": (
                [round(float(x), 6) for x in ldiff.principal_inertia_new]
                if ldiff
                else (
                    [round(float(x), 6) for x in _link_principal(new_link)]
                    if new_link
                    else None
                )
            ),
            "visual_changes": ldiff.visual_changes if ldiff else [],
            "collision_changes": ldiff.collision_changes if ldiff else [],
            "joint_name": jname,
            "joint_torque": (
                {
                    "unit": gd.unit,
                    "torque_old": _round_opt(gd.torque_old, 4),
                    "torque_new": _round_opt(gd.torque_new, 4),
                    "torque_delta": _round_opt(gd.torque_delta, 4),
                    "effort_new": _round_opt(gd.effort_new, 3),
                    "utilization_new_pct": _round_opt(gd.utilization_new_pct, 2),
                }
                if gd is not None
                else None
            ),
        }

    col = report.collision_diff
    return {
        "meta": {
            "old_name": report.old_name,
            "new_name": report.new_name,
            "old_format": report.old_format,
            "new_format": report.new_format,
            "joint_positions": {k: round(float(v), 5) for k, v in report.joint_positions.items()},
        },
        "summary": {
            "mass_old_kg": round(report.mass_old_kg, 5),
            "mass_new_kg": round(report.mass_new_kg, 5),
            "mass_delta_kg": round(report.mass_delta_kg, 5),
            "mass_delta_pct": _round_opt(report.mass_delta_pct, 2),
            "com_old_m": [round(float(x), 5) for x in report.com_old_m],
            "com_new_m": [round(float(x), 5) for x in report.com_new_m],
            "com_shift_mm": round(report.com_shift_mm, 3),
            "reach_old_mm": round(report.reach_old_mm, 2),
            "reach_new_mm": round(report.reach_new_mm, 2),
            "reach_delta_mm": round(report.reach_delta_mm, 2),
            "dof_old": report.dof_old,
            "dof_new": report.dof_new,
            "error_count": report.error_count,
            "warning_count": report.warning_count,
            "old_min_clearance_mm": (
                _round_opt(col.old_min_clearance_m * 1000.0, 2)
                if col and col.old_min_clearance_m is not None
                else None
            ),
            "new_min_clearance_mm": (
                _round_opt(col.new_min_clearance_m * 1000.0, 2)
                if col and col.new_min_clearance_m is not None
                else None
            ),
        },
        "regressions": [
            {
                "severity": str(r.severity),
                "code": r.code,
                "target": r.target,
                "message": r.message,
            }
            for r in report.regressions
        ],
        "bounds": {
            "min": [round(float(x), 5) for x in p_min],
            "max": [round(float(x), 5) for x in p_max],
            "center": [round(float(x), 5) for x in center],
            "radius": round(radius, 5),
            "z_ground": round(min(0.0, float(p_min[2])), 5),
        },
        "links": links_info,
        "meshes": mesh_entries,
    }


def _link_principal(link: Link) -> NDArray[np.float64]:
    eigvals = np.linalg.eigvalsh(0.5 * (link.inertia_local_3x3 + link.inertia_local_3x3.T))
    return np.sort(np.real(eigvals))


def _round_opt(val: float | None, digits: int) -> float | None:
    if val is None or not math.isfinite(val):
        return None
    return round(float(val), digits)


def _append_link_meshes(
    entries: list[dict[str, Any]],
    all_pts: list[NDArray[np.float64]],
    link: Link,
    t_link: NDArray[np.float64],
    *,
    role: str,
) -> None:
    for geom in link.visuals:
        entry = _geom_to_entry(geom, t_link, link_name=link.name, role=role, geom_mode="visual")
        if entry is not None:
            entries.append(entry)
            all_pts.append(entry.pop("_pts"))

    col_geoms = link.collisions if link.collisions else link.visuals
    for geom in col_geoms:
        entry = _geom_to_entry(geom, t_link, link_name=link.name, role=role, geom_mode="collision")
        if entry is not None:
            entries.append(entry)
            all_pts.append(entry.pop("_pts"))


def _geom_to_entry(
    geom: Geometry,
    t_link: NDArray[np.float64],
    *,
    link_name: str,
    role: str,
    geom_mode: str,
) -> dict[str, Any] | None:
    mesh = geometry_to_trimesh(geom)
    if mesh is None:
        # Missing meshes fall back to a visible marker box so links stay inspectable.
        mesh = trimesh.creation.box(extents=(0.08, 0.08, 0.08))

    if len(mesh.faces) > _MAX_FACES_PER_GEOM:
        mesh = _decimate_trimesh(mesh, _MAX_FACES_PER_GEOM)

    t_world = t_link @ se3_from_xyz_rpy(geom.origin_xyz, geom.origin_rpy)
    verts = np.asarray(mesh.vertices, dtype=np.float64)
    rot = t_world[:3, :3]
    trans = t_world[:3, 3]
    world_verts = (rot @ verts.T).T + trans
    faces = np.asarray(mesh.faces, dtype=np.int64)
    if len(world_verts) == 0 or len(faces) == 0:
        return None

    return {
        "link": link_name,
        "role": role,
        "geom_mode": geom_mode,
        "pos": [round(float(v), 5) for v in world_verts.reshape(-1)],
        "idx": [int(i) for i in faces.reshape(-1)],
        "_pts": world_verts,
    }


def _decimate_trimesh(mesh: trimesh.Trimesh, target_faces: int) -> trimesh.Trimesh:
    try:
        simplified = mesh.simplify_quadric_decimation(face_count=target_faces)
        if len(simplified.faces) > 0:
            return simplified
    except Exception:
        pass
    # Uniform triangle stride fallback if fast-simplification backend isn't installed.
    faces = np.asarray(mesh.faces, dtype=np.int64)
    step = max(1, len(faces) // target_faces)
    sampled_faces = faces[::step]
    return trimesh.Trimesh(vertices=mesh.vertices, faces=sampled_faces, process=False)


def _enforce_face_budget(entries: list[dict[str, Any]], max_total_faces: int) -> None:
    total_faces = sum(len(e["idx"]) // 3 for e in entries)
    if total_faces <= max_total_faces or total_faces == 0:
        return
    ratio = max_total_faces / float(total_faces)
    for entry in entries:
        idx = entry["idx"]
        n_faces = len(idx) // 3
        if n_faces <= 120:
            continue
        step = max(1, int(round(1.0 / ratio)))
        if step > 1:
            trimmed: list[int] = []
            for f_i in range(0, n_faces, step):
                base = f_i * 3
                trimmed.extend((idx[base], idx[base + 1], idx[base + 2]))
            entry["idx"] = trimmed


_HTML_TEMPLATE = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1.0" />
<title>__PAGE_TITLE__</title>
<style>
  :root {
    --bg: #0f172a;
    --panel: #1e293b;
    --card: #0f172a;
    --border: #334155;
    --text: #f8fafc;
    --muted: #94a3b8;
    --red: #ef4444;
    --green: #10b981;
    --slate: #64748b;
    --amber: #f59e0b;
  }
  * { box-sizing: border-box; }
  html, body {
    margin: 0; padding: 0; width: 100%; height: 100%;
    background: var(--bg); color: var(--text);
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Inter, sans-serif;
    font-size: 13px; overflow: hidden;
  }
  .layout {
    display: grid; grid-template-columns: 340px 1fr; height: 100vh; width: 100vw;
  }
  .sidebar {
    background: var(--panel); border-right: 1px solid var(--border);
    display: flex; flex-direction: column; overflow-y: auto; padding: 14px; gap: 12px;
  }
  .viewport-wrap {
    position: relative; width: 100%; height: 100%;
    background: radial-gradient(circle at 50% 40%, #1e293b 0%, #0f172a 75%);
  }
  #canvas-container { width: 100%; height: 100%; }
  .header-title { font-size: 15px; font-weight: 700; letter-spacing: -0.01em; }
  .header-sub { font-size: 11.5px; color: var(--muted); margin-top: 2px; }
  .card {
    background: var(--card); border: 1px solid var(--border);
    border-radius: 8px; padding: 10px 12px;
  }
  .card-title {
    font-size: 11px; font-weight: 700; text-transform: uppercase;
    letter-spacing: 0.06em; color: var(--muted); margin-bottom: 8px;
  }
  .metrics-grid { display: grid; grid-template-columns: 1fr 1fr; gap: 8px; }
  .metric { background: rgba(30, 41, 59, 0.7); border-radius: 6px; padding: 7px 9px; }
  .metric-label { font-size: 10.5px; color: var(--muted); }
  .metric-value { font-size: 13px; font-weight: 600; margin-top: 2px; }
  .ctrl-row {
    display: flex; align-items: center; justify-content: space-between;
    padding: 4px 0; gap: 8px;
  }
  .ctrl-left { display: flex; align-items: center; gap: 8px; cursor: pointer; }
  .swatch { width: 11px; height: 11px; border-radius: 3px; display: inline-block; }
  .seg-group {
    display: grid; grid-template-columns: 1fr 1fr; gap: 4px;
    background: #1e293b; padding: 3px; border-radius: 6px; margin: 6px 0;
  }
  .seg-btn {
    background: transparent; color: var(--muted); border: 0; padding: 5px 8px;
    border-radius: 4px; font-size: 12px; font-weight: 600; cursor: pointer;
  }
  .seg-btn.active { background: #334155; color: var(--text); }
  .btn-reset {
    width: 100%; margin-top: 6px; padding: 6px 10px;
    background: #334155; color: var(--text); border: 1px solid #475569;
    border-radius: 6px; font-size: 12px; font-weight: 600; cursor: pointer;
  }
  .btn-reset:hover { background: #475569; }
  input[type="range"] { width: 125px; accent-color: var(--green); }
  .badge {
    display: inline-block; padding: 2px 7px; border-radius: 999px;
    font-size: 10.5px; font-weight: 700; text-transform: uppercase;
  }
  .b-ok { background: rgba(16, 185, 129, 0.16); color: #6ee7b7; border: 1px solid #10b981; }
  .b-err { background: rgba(239, 68, 68, 0.18); color: #fca5a5; border: 1px solid #ef4444; }
  .b-warn { background: rgba(245, 158, 11, 0.18); color: #fcd34d; border: 1px solid #f59e0b; }
  .b-muted { background: rgba(100, 116, 139, 0.22); color: #cbd5e1; border: 1px solid #64748b; }
  .link-list {
    display: flex; flex-direction: column; gap: 4px; max-height: 155px; overflow-y: auto;
  }
  .link-item {
    display: flex; align-items: center; justify-content: space-between;
    padding: 5px 8px; border-radius: 5px; background: #162032;
    border: 1px solid transparent; cursor: pointer; text-align: left; color: var(--text);
  }
  .link-item:hover { border-color: #475569; }
  .link-item.selected { border-color: var(--green); background: #1a2d36; }
  .kv-row {
    display: flex; justify-content: space-between; gap: 8px;
    padding: 3px 0; border-bottom: 1px solid rgba(51, 65, 85, 0.45);
  }
  .kv-row:last-child { border-bottom: 0; }
  .kv-k { color: var(--muted); }
  .kv-v { font-weight: 600; text-align: right; }
  .hud-hint {
    position: absolute; bottom: 12px; left: 14px;
    background: rgba(15, 23, 42, 0.78); border: 1px solid var(--border);
    border-radius: 6px; padding: 6px 10px; font-size: 11.5px; color: var(--muted);
    pointer-events: none;
  }
  .fallback-banner {
    position: absolute; inset: 0; display: none; align-items: center;
    justify-content: center; padding: 32px; text-align: center; color: var(--muted);
  }
  ul.notes { margin: 6px 0 0 16px; padding: 0; color: var(--muted); font-size: 11.5px; }
</style>
</head>
<body>
<div class="layout">
  <aside class="sidebar">
    <div>
      <div class="header-title" id="title-line">robotdiff 3D Viewer</div>
      <div class="header-sub" id="subtitle-line"></div>
    </div>

    <div class="card">
      <div class="card-title">Diff Summary</div>
      <div class="metrics-grid" id="summary-metrics"></div>
      <div id="status-row" style="margin-top: 8px;"></div>
    </div>

    <div class="card">
      <div class="card-title">Visibility &amp; Controls</div>
      <label class="ctrl-row ctrl-left">
        <input type="checkbox" id="chk-old" checked />
        <span class="swatch" style="background: var(--red);"></span>
        <span>Old Ghost (Removed / Base)</span>
      </label>
      <label class="ctrl-row ctrl-left">
        <input type="checkbox" id="chk-new" checked />
        <span class="swatch" style="background: var(--green);"></span>
        <span>New Ghost (Added / Updated)</span>
      </label>
      <label class="ctrl-row ctrl-left">
        <input type="checkbox" id="chk-unchanged" checked />
        <span class="swatch" style="background: var(--slate);"></span>
        <span>Unchanged Links</span>
      </label>
      <label class="ctrl-row ctrl-left">
        <input type="checkbox" id="chk-com" checked />
        <span class="swatch" style="background: #f8fafc;"></span>
        <span>CoM Markers &amp; Shift</span>
      </label>
      <div class="seg-group">
        <button class="seg-btn active" id="btn-visual" type="button">Visual</button>
        <button class="seg-btn" id="btn-collision" type="button">Collision</button>
      </div>
      <div class="ctrl-row">
        <span style="color: var(--muted);">Ghost Opacity</span>
        <input type="range" id="rng-opacity" min="0.1" max="1.0" step="0.05" value="0.50" />
      </div>
      <button class="btn-reset" id="btn-reset-cam" type="button">Reset Camera</button>
    </div>

    <div class="card">
      <div class="card-title">Links (Click in 3D or List)</div>
      <div class="link-list" id="link-list"></div>
    </div>

    <div class="card" id="inspector-card">
      <div class="card-title">Link Inspector</div>
      <div id="inspector-body" style="color: var(--muted);">
        Click a link in the 3D scene or list to inspect mass, inertia, and joint torque deltas.
      </div>
    </div>

    <div class="card" id="regressions-card" style="display: none;">
      <div class="card-title">Regressions &amp; Warnings</div>
      <div id="regressions-list"></div>
    </div>
  </aside>

  <main class="viewport-wrap">
    <div id="canvas-container"></div>
    <div class="hud-hint">
      Drag to orbit | Scroll to zoom | Right-drag to pan | Click link to inspect
    </div>
    <div class="fallback-banner" id="webgl-fallback">
      <div>
        <div style="font-size: 15px; font-weight: 700; color: var(--text); margin-bottom: 6px;">
          3D WebGL viewport unavailable offline or without GPU context
        </div>
        <div>
          All link metrics, mass/inertia deltas, torque loads, and regressions remain active.
        </div>
      </div>
    </div>
  </main>
</div>

<script id="robotdiff-data" type="application/json">__ROBOTDIFF_PAYLOAD_JSON__</script>
<script src="https://cdn.jsdelivr.net/npm/three@0.147.0/build/three.min.js"></script>
<script src="https://cdn.jsdelivr.net/npm/three@0.147.0/examples/js/controls/OrbitControls.js"></script>
<script>
(function () {
  const data = JSON.parse(document.getElementById("robotdiff-data").textContent);
  const meta = data.meta;
  const sum = data.summary;

  document.getElementById("title-line").textContent =
    meta.old_name + " (" + meta.old_format + ") -> " + meta.new_name + " (" + meta.new_format + ")";
  const poseKeys = Object.keys(meta.joint_positions || {});
  document.getElementById("subtitle-line").textContent = poseKeys.length
    ? "Pose: " + poseKeys.map((k) => k + "=" + meta.joint_positions[k]).join(", ")
    : "Zero / default joint configuration";

  const pctStr = sum.mass_delta_pct !== null
    ? " (" + (sum.mass_delta_pct >= 0 ? "+" : "") + sum.mass_delta_pct + "%)"
    : "";
  const massDeltaSign = sum.mass_delta_kg >= 0 ? "+" : "";
  const reachDeltaSign = sum.reach_delta_mm >= 0 ? "+" : "";
  const metrics = [
    ["Total Mass", sum.mass_old_kg.toFixed(3) + " -> " + sum.mass_new_kg.toFixed(3) + " kg"],
    ["Mass Delta", massDeltaSign + sum.mass_delta_kg.toFixed(3) + " kg" + pctStr],
    ["CoM Shift", sum.com_shift_mm.toFixed(2) + " mm"],
    ["Reach Delta", reachDeltaSign + sum.reach_delta_mm.toFixed(1) + " mm"],
    ["DOFs", sum.dof_old + " -> " + sum.dof_new],
    [
      "Min Clearance",
      sum.new_min_clearance_mm !== null ? sum.new_min_clearance_mm.toFixed(1) + " mm" : "N/A",
    ],
  ];
  const metricsEl = document.getElementById("summary-metrics");
  metrics.forEach(([k, v]) => {
    const div = document.createElement("div");
    div.className = "metric";
    div.innerHTML = '<div class="metric-label"></div><div class="metric-value"></div>';
    div.firstChild.textContent = k;
    div.lastChild.textContent = v;
    metricsEl.appendChild(div);
  });

  const statusRow = document.getElementById("status-row");
  if (sum.error_count > 0) {
    statusRow.innerHTML =
      '<span class="badge b-err">' + sum.error_count + ' error(s), ' +
      sum.warning_count + ' warning(s)</span>';
  } else if (sum.warning_count > 0) {
    statusRow.innerHTML =
      '<span class="badge b-warn">' + sum.warning_count + ' warning(s)</span>';
  } else {
    statusRow.innerHTML = '<span class="badge b-ok">No regressions</span>';
  }

  if (data.regressions && data.regressions.length) {
    document.getElementById("regressions-card").style.display = "block";
    const regEl = document.getElementById("regressions-list");
    data.regressions.forEach((r) => {
      const row = document.createElement("div");
      row.className = "kv-row";
      const cls = r.severity === "error" ? "b-err" : "b-warn";
      row.innerHTML = '<span class="badge ' + cls + '"></span><span style="flex:1"></span>';
      row.firstChild.textContent = r.severity;
      row.lastChild.textContent = r.message;
      regEl.appendChild(row);
    });
  }

  let selectedLink = null;
  const linkBtns = {};
  const listEl = document.getElementById("link-list");
  Object.values(data.links).forEach((info) => {
    const btn = document.createElement("button");
    btn.type = "button";
    btn.className = "link-item";
    const badgeCls =
      info.status === "added"
        ? "b-ok"
        : info.status === "removed"
        ? "b-err"
        : info.status === "modified" || info.status === "moved"
        ? "b-warn"
        : "b-muted";
    btn.innerHTML = '<span></span><span class="badge ' + badgeCls + '"></span>';
    btn.firstChild.textContent = info.name;
    btn.lastChild.textContent = info.status;
    btn.addEventListener("click", () => selectLink(info.name));
    listEl.appendChild(btn);
    linkBtns[info.name] = btn;
  });

  function renderInspector(info) {
    const body = document.getElementById("inspector-body");
    body.innerHTML = "";
    const addRow = (k, v) => {
      const r = document.createElement("div");
      r.className = "kv-row";
      r.innerHTML = '<span class="kv-k"></span><span class="kv-v"></span>';
      r.firstChild.textContent = k;
      r.lastChild.textContent = v;
      body.appendChild(r);
    };
    addRow("Link", info.name + " (" + info.status + ")");
    if (info.mass_old_kg !== null || info.mass_new_kg !== null) {
      const mo = info.mass_old_kg !== null ? info.mass_old_kg.toFixed(4) : "-";
      const mn = info.mass_new_kg !== null ? info.mass_new_kg.toFixed(4) : "-";
      const dm = info.mass_delta_kg !== null
        ? " (" + (info.mass_delta_kg >= 0 ? "+" : "") + info.mass_delta_kg.toFixed(4) + ")"
        : "";
      addRow("Mass (kg)", mo + " -> " + mn + dm);
    }
    addRow("Local CoM Shift", info.com_shift_mm.toFixed(2) + " mm");
    addRow("Inertia Changed", info.inertia_changed ? "Yes" : "No");
    if (info.principal_inertia_new) {
      addRow("Principal Inertia", "[" + info.principal_inertia_new.join(", ") + "]");
    }
    if (info.joint_torque) {
      const jt = info.joint_torque;
      const to = jt.torque_old !== null ? jt.torque_old.toFixed(3) : "-";
      const tn = jt.torque_new !== null ? jt.torque_new.toFixed(3) : "-";
      const td = jt.torque_delta !== null
        ? " (" + (jt.torque_delta >= 0 ? "+" : "") + jt.torque_delta.toFixed(3) + ")"
        : "";
      addRow("Joint Torque (" + info.joint_name + ")", to + " -> " + tn + " " + jt.unit + td);
      if (jt.utilization_new_pct !== null) {
        addRow("Effort Utilization", jt.utilization_new_pct.toFixed(1) + "%");
      }
    }
    const notes = [...(info.visual_changes || []), ...(info.collision_changes || [])];
    if (notes.length) {
      const ul = document.createElement("ul");
      ul.className = "notes";
      notes.forEach((n) => {
        const li = document.createElement("li");
        li.textContent = n;
        ul.appendChild(li);
      });
      body.appendChild(ul);
    }
  }

  let highlightCb = null;
  function selectLink(name) {
    selectedLink = name;
    Object.entries(linkBtns).forEach(([k, b]) => b.classList.toggle("selected", k === name));
    if (data.links[name]) {
      renderInspector(data.links[name]);
    }
    if (highlightCb) highlightCb(name);
  }

  if (typeof THREE === "undefined" || typeof THREE.OrbitControls === "undefined") {
    document.getElementById("webgl-fallback").style.display = "flex";
    return;
  }

  const container = document.getElementById("canvas-container");
  let renderer;
  try {
    renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
  } catch (e) {
    document.getElementById("webgl-fallback").style.display = "flex";
    return;
  }

  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.setSize(container.clientWidth, container.clientHeight);
  container.appendChild(renderer.domElement);

  const scene = new THREE.Scene();
  const bounds = data.bounds;
  const cx = bounds.center[0], cy = bounds.center[1], cz = bounds.center[2];
  const dist = Math.max(bounds.radius * 2.6, 0.8);

  const aspect = container.clientWidth / Math.max(container.clientHeight, 1);
  const camera = new THREE.PerspectiveCamera(42, aspect, 0.01, 100);
  camera.up.set(0, 0, 1);
  const defaultCamPos = new THREE.Vector3(cx + dist * 0.72, cy - dist * 0.78, cz + dist * 0.52);
  camera.position.copy(defaultCamPos);

  const controls = new THREE.OrbitControls(camera, renderer.domElement);
  controls.target.set(cx, cy, cz);
  controls.enableDamping = true;
  controls.dampingFactor = 0.08;
  controls.update();

  scene.add(new THREE.AmbientLight(0xffffff, 0.58));
  const keyLight = new THREE.DirectionalLight(0xffffff, 0.85);
  keyLight.position.set(cx + dist * 2, cy - dist * 2, cz + dist * 3);
  scene.add(keyLight);
  const fillLight = new THREE.DirectionalLight(0x94a3b8, 0.42);
  fillLight.position.set(cx - dist * 2, cy + dist * 2, cz + dist);
  scene.add(fillLight);

  const gridSize = Math.max(Math.ceil(bounds.radius * 4), 2);
  const grid = new THREE.GridHelper(gridSize, Math.max(gridSize * 4, 12), 0x475569, 0x334155);
  grid.rotation.x = Math.PI / 2;
  grid.position.set(cx, cy, bounds.z_ground);
  scene.add(grid);

  const state = {
    showOld: true,
    showNew: true,
    showUnchanged: true,
    showCom: true,
    mode: "visual",
    opacity: 0.5,
  };
  const meshRecords = [];

  const roleColors = { unchanged: 0x64748b, old: 0xef4444, new: 0x10b981 };
  data.meshes.forEach((m) => {
    const geom = new THREE.BufferGeometry();
    geom.setAttribute("position", new THREE.Float32BufferAttribute(m.pos, 3));
    geom.setIndex(m.idx);
    geom.computeVertexNormals();
    const isGhost = m.role === "old" || m.role === "new";
    const mat = new THREE.MeshStandardMaterial({
      color: roleColors[m.role] || 0x64748b,
      roughness: 0.48,
      metalness: 0.12,
      transparent: isGhost,
      opacity: isGhost ? state.opacity : 0.92,
      depthWrite: !isGhost,
      side: THREE.DoubleSide,
    });
    const threeMesh = new THREE.Mesh(geom, mat);
    threeMesh.userData = { link: m.link, role: m.role, geom_mode: m.geom_mode };
    scene.add(threeMesh);
    meshRecords.push({ mesh: threeMesh, mat: mat, data: m, isGhost: isGhost });
  });

  const comGroup = new THREE.Group();
  const markerR = Math.max(bounds.radius * 0.032, 0.014);
  const sphereGeom = new THREE.SphereGeometry(markerR, 20, 16);
  const oldComMesh = new THREE.Mesh(sphereGeom, new THREE.MeshBasicMaterial({ color: 0xef4444 }));
  oldComMesh.position.set(...sum.com_old_m);
  const newComMesh = new THREE.Mesh(sphereGeom, new THREE.MeshBasicMaterial({ color: 0x10b981 }));
  newComMesh.position.set(...sum.com_new_m);
  comGroup.add(oldComMesh, newComMesh);

  if (sum.com_shift_mm > 0.5) {
    const p0 = new THREE.Vector3(...sum.com_old_m);
    const p1 = new THREE.Vector3(...sum.com_new_m);
    const dir = p1.clone().sub(p0);
    const len = dir.length();
    if (len > 1e-6) {
      const headLen = Math.min(len * 0.35, markerR * 2.5);
      comGroup.add(
        new THREE.ArrowHelper(dir.normalize(), p0, len, 0xf8fafc, headLen, markerR * 1.4)
      );
    }
  }
  scene.add(comGroup);

  function syncVisibility() {
    meshRecords.forEach((rec) => {
      const d = rec.data;
      const modeMatch = d.geom_mode === state.mode;
      const roleMatch =
        (d.role === "old" && state.showOld) ||
        (d.role === "new" && state.showNew) ||
        (d.role === "unchanged" && state.showUnchanged);
      rec.mesh.visible = modeMatch && roleMatch;
      if (rec.isGhost) {
        rec.mat.opacity = state.opacity;
      }
      if (selectedLink && d.link === selectedLink) {
        rec.mat.emissive.setHex(0x334155);
      } else {
        rec.mat.emissive.setHex(0x000000);
      }
    });
    comGroup.visible = state.showCom;
  }
  highlightCb = () => syncVisibility();
  syncVisibility();

  const bindToggle = (id, key) => {
    document.getElementById(id).addEventListener("change", (e) => {
      state[key] = e.target.checked;
      syncVisibility();
    });
  };
  bindToggle("chk-old", "showOld");
  bindToggle("chk-new", "showNew");
  bindToggle("chk-unchanged", "showUnchanged");
  bindToggle("chk-com", "showCom");
  document.getElementById("rng-opacity").addEventListener("input", (e) => {
    state.opacity = parseFloat(e.target.value);
    syncVisibility();
  });

  const btnVis = document.getElementById("btn-visual");
  const btnCol = document.getElementById("btn-collision");
  btnVis.addEventListener("click", () => {
    state.mode = "visual";
    btnVis.classList.add("active"); btnCol.classList.remove("active");
    syncVisibility();
  });
  btnCol.addEventListener("click", () => {
    state.mode = "collision";
    btnCol.classList.add("active"); btnVis.classList.remove("active");
    syncVisibility();
  });

  document.getElementById("btn-reset-cam").addEventListener("click", () => {
    camera.position.copy(defaultCamPos);
    controls.target.set(cx, cy, cz);
    controls.update();
  });

  const raycaster = new THREE.Raycaster();
  const pointer = new THREE.Vector2();
  let downPos = { x: 0, y: 0 };
  renderer.domElement.addEventListener("pointerdown", (e) => {
    downPos = { x: e.clientX, y: e.clientY };
  });
  renderer.domElement.addEventListener("pointerup", (e) => {
    if (Math.hypot(e.clientX - downPos.x, e.clientY - downPos.y) > 5) return;
    const rect = renderer.domElement.getBoundingClientRect();
    pointer.x = ((e.clientX - rect.left) / rect.width) * 2 - 1;
    pointer.y = -((e.clientY - rect.top) / rect.height) * 2 + 1;
    raycaster.setFromCamera(pointer, camera);
    const visibleMeshes = meshRecords.filter((r) => r.mesh.visible).map((r) => r.mesh);
    const hits = raycaster.intersectObjects(visibleMeshes);
    if (hits.length > 0 && hits[0].object.userData.link) {
      selectLink(hits[0].object.userData.link);
    }
  });

  window.addEventListener("resize", () => {
    camera.aspect = container.clientWidth / container.clientHeight;
    camera.updateProjectionMatrix();
    renderer.setSize(container.clientWidth, container.clientHeight);
  });

  function animate() {
    requestAnimationFrame(animate);
    controls.update();
    renderer.render(scene, camera);
  }
  animate();
})();
</script>
</body>
</html>
"""
