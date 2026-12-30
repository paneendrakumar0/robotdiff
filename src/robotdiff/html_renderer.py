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

from robotdiff.analysis import find_default_ee_link
from robotdiff.diff_engine import AuditReport, DiffReport, LinkDiff, diff_models
from robotdiff.exceptions import ParseError
from robotdiff.kinematics import geometry_to_trimesh, se3_from_xyz_rpy
from robotdiff.models import Geometry, JointType, Link, RobotModel

_MAX_FACES_PER_GEOM = 6000
_MAX_TOTAL_FACES = 45000
_ACTUATED_1DOF = frozenset({JointType.REVOLUTE, JointType.CONTINUOUS, JointType.PRISMATIC})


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


def _upstream_path_signature(model: RobotModel, link_name: str) -> tuple[Any, ...]:
    """Return canonical kinematic signature from link_name up to its root for slider sharing."""
    child_to_joint = {j.child: j for j in model.joints.values()}
    steps: list[tuple[Any, ...]] = []
    cur = link_name
    seen: set[str] = set()
    while cur in child_to_joint and cur not in seen:
        seen.add(cur)
        j = child_to_joint[cur]
        steps.append(
            (
                j.name,
                j.parent,
                j.joint_type.value,
                tuple(round(float(x), 5) for x in j.origin_xyz),
                tuple(round(float(x), 5) for x in j.origin_rpy),
                tuple(round(float(x), 5) for x in j.child_origin_xyz),
                tuple(round(float(x), 5) for x in j.child_origin_rpy),
                tuple(round(float(x), 5) for x in j.axis),
                j.mimic_joint,
                round(float(j.mimic_multiplier), 5),
                round(float(j.mimic_offset), 5),
            )
        )
        cur = j.parent
    steps.append((cur,))
    return tuple(steps)


def _serialize_kinematic_tree(
    model: RobotModel,
    *,
    ee_link: str | None = None,
    joint_positions: Mapping[str, float] | None = None,
) -> dict[str, Any]:
    """Serialize topological joints and link inertials for real-time JS forward kinematics."""
    children_map: dict[str, list[Any]] = {}
    for joint in model.joints.values():
        children_map.setdefault(joint.parent, []).append(joint)

    ordered_joints: list[dict[str, Any]] = []
    visited_links: set[str] = set()

    def _bfs(start: str) -> None:
        if start not in model.links or start in visited_links:
            return
        queue = [start]
        visited_links.add(start)
        while queue:
            parent = queue.pop(0)
            for j in children_map.get(parent, []):
                has_child_origin = bool(
                    np.any(j.child_origin_xyz) or np.any(j.child_origin_rpy)
                )
                joint_dict: dict[str, Any] = {
                    "name": j.name,
                    "parent": j.parent,
                    "child": j.child,
                    "type": j.joint_type.value,
                    "xyz": [round(float(v), 6) for v in j.origin_xyz],
                    "rpy": [round(float(v), 6) for v in j.origin_rpy],
                    "axis": [round(float(v), 6) for v in j.axis],
                    "lower": float(j.lower) if j.lower is not None else None,
                    "upper": float(j.upper) if j.upper is not None else None,
                    "default_q": float(joint_positions.get(j.name, 0.0))
                    if joint_positions
                    else 0.0,
                    "mimic_joint": j.mimic_joint,
                    "mimic_multiplier": float(j.mimic_multiplier),
                    "mimic_offset": float(j.mimic_offset),
                }
                if has_child_origin:
                    joint_dict["child_xyz"] = [round(float(v), 6) for v in j.child_origin_xyz]
                    joint_dict["child_rpy"] = [round(float(v), 6) for v in j.child_origin_rpy]
                ordered_joints.append(joint_dict)
                if j.child in model.links and j.child not in visited_links:
                    visited_links.add(j.child)
                    queue.append(j.child)

    if model.root_link in model.links:
        _bfs(model.root_link)
    for lname in model.links:
        if lname not in visited_links:
            _bfs(lname)

    return {
        "root_link": model.root_link,
        "ee_link": ee_link or find_default_ee_link(model),
        "links": {
            lname: {
                "mass": round(float(link.mass), 6),
                "com_local": [round(float(v), 6) for v in link.com_local],
            }
            for lname, link in model.links.items()
        },
        "joints": ordered_joints,
    }


def _build_slider_joints(
    old_model: RobotModel,
    new_model: RobotModel,
    *,
    joint_positions: Mapping[str, float] | None = None,
) -> list[dict[str, Any]]:
    sliders: list[dict[str, Any]] = []
    for jname, nj in new_model.joints.items():
        if jname not in old_model.joints:
            continue
        oj = old_model.joints[jname]
        if nj.joint_type not in _ACTUATED_1DOF or nj.mimic_joint is not None:
            continue
        if oj.joint_type not in _ACTUATED_1DOF or oj.mimic_joint is not None:
            continue
        if nj.joint_type != oj.joint_type:
            continue

        is_prismatic = nj.joint_type == JointType.PRISMATIC
        if nj.joint_type == JointType.CONTINUOUS:
            lo, hi = -math.pi, math.pi
        else:
            lo = nj.lower if nj.lower is not None else oj.lower
            hi = nj.upper if nj.upper is not None else oj.upper
            if lo is None or hi is None or not (math.isfinite(lo) and math.isfinite(hi)):
                lo, hi = (-0.5, 0.5) if is_prismatic else (-math.pi, math.pi)
            elif lo >= hi:
                mid = 0.5 * (lo + hi)
                span = 0.5 if is_prismatic else math.pi
                lo, hi = mid - span, mid + span

        init_q = float(joint_positions.get(jname, 0.0)) if joint_positions else 0.0
        lo = min(float(lo), init_q)
        hi = max(float(hi), init_q)
        sliders.append(
            {
                "name": jname,
                "joint_type": nj.joint_type.value,
                "unit": "m" if is_prismatic else "rad",
                "min_q": round(lo, 4),
                "max_q": round(hi, 4),
                "step": 0.002 if is_prismatic else 0.01,
                "initial_q": round(init_q, 4),
            }
        )
    return sliders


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
            same_chain = _upstream_path_signature(old_model, link_name) == _upstream_path_signature(
                new_model, link_name
            )

            if link_name not in changed_links and same_pose and same_chain:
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

    jdiff = report.jacobian_diff
    ee_old = jdiff.old_metrics.ee_link if (jdiff and jdiff.old_metrics) else None
    ee_new = jdiff.new_metrics.ee_link if (jdiff and jdiff.new_metrics) else None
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
        "kinematic_tree": {
            "old": _serialize_kinematic_tree(
                old_model, ee_link=ee_old, joint_positions=report.joint_positions
            ),
            "new": _serialize_kinematic_tree(
                new_model, ee_link=ee_new, joint_positions=report.joint_positions
            ),
            "slider_joints": _build_slider_joints(
                old_model, new_model, joint_positions=report.joint_positions
            ),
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
    try:
        mesh = geometry_to_trimesh(geom)
    except ParseError:
        raise
    except Exception:
        mesh = None
    if mesh is None:
        # Missing or unsupported meshes fall back to a visible marker box so links stay inspectable.
        mesh = trimesh.creation.box(extents=(0.08, 0.08, 0.08))

    if len(mesh.faces) > _MAX_FACES_PER_GEOM:
        mesh = _decimate_trimesh(mesh, _MAX_FACES_PER_GEOM)

    t_geom = se3_from_xyz_rpy(geom.origin_xyz, geom.origin_rpy)
    verts = np.asarray(mesh.vertices, dtype=np.float64)
    local_verts = (t_geom[:3, :3] @ verts.T).T + t_geom[:3, 3]
    world_verts = (t_link[:3, :3] @ local_verts.T).T + t_link[:3, 3]
    faces = np.asarray(mesh.faces, dtype=np.int64)
    if len(local_verts) == 0 or len(faces) == 0:
        return None

    return {
        "link": link_name,
        "role": role,
        "geom_mode": geom_mode,
        "pos": [round(float(v), 5) for v in local_verts.reshape(-1)],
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
  .hud-readout {
    position: absolute; top: 12px; right: 14px;
    background: rgba(15, 23, 42, 0.86); border: 1px solid var(--border);
    border-radius: 8px; padding: 8px 12px; font-size: 12px; color: var(--text);
    font-family: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace;
    pointer-events: none; min-width: 245px; line-height: 1.45;
  }
  .hud-readout .hud-title {
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Inter, sans-serif;
    font-size: 10.5px; font-weight: 700; text-transform: uppercase;
    letter-spacing: 0.06em; color: var(--muted); margin-bottom: 4px;
  }
  .joint-sliders { display: flex; flex-direction: column; gap: 8px; }
  .joint-row { display: flex; flex-direction: column; gap: 3px; }
  .joint-header {
    display: flex; justify-content: space-between; align-items: center; gap: 8px;
    font-size: 11.5px;
  }
  .joint-name { color: var(--text); font-weight: 600; overflow: hidden; text-overflow: ellipsis; }
  .joint-val {
    color: var(--green); font-family: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace;
    font-size: 11px; white-space: nowrap;
  }
  .joint-row input[type="range"] { width: 100%; margin: 0; }
  .btn-row { display: grid; grid-template-columns: 1fr 1fr; gap: 6px; margin-top: 8px; }
  .btn-row .btn-reset { margin-top: 0; }
  .btn-reset.active { border-color: var(--green); color: #6ee7b7; background: #1a2d36; }
  .btn-reset:disabled { opacity: 0.45; cursor: not-allowed; }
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

    <div class="card" id="joints-card">
      <div class="card-title">Joint Controls</div>
      <div class="joint-sliders" id="joint-sliders"></div>
      <div class="btn-row">
        <button class="btn-reset" id="btn-reset-pose" type="button">Reset to Zero Pose</button>
        <button class="btn-reset" id="btn-animate-sweep" type="button">Animate Sweep</button>
      </div>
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
    <div class="hud-readout" id="ee-hud-readout"></div>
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

  // Pure-JS 4x4 row-major forward kinematics so sliders & EE delta HUD work with or without WebGL.
  const IDENTITY_MAT = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
  function matMul(a, b) {
    const out = new Array(16);
    for (let r = 0; r < 4; r++) {
      const r4 = r * 4;
      for (let c = 0; c < 4; c++) {
        out[r4 + c] =
          a[r4] * b[c] +
          a[r4 + 1] * b[4 + c] +
          a[r4 + 2] * b[8 + c] +
          a[r4 + 3] * b[12 + c];
      }
    }
    return out;
  }
  function matFromXyzRpy(xyz, rpy) {
    const cr = Math.cos(rpy[0]), sr = Math.sin(rpy[0]);
    const cp = Math.cos(rpy[1]), sp = Math.sin(rpy[1]);
    const cy = Math.cos(rpy[2]), sy = Math.sin(rpy[2]);
    return [
      cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, xyz[0],
      sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, xyz[1],
      -sp, cp * sr, cp * cr, xyz[2],
      0, 0, 0, 1,
    ];
  }
  function normAxis(axis) {
    const n = Math.hypot(axis[0], axis[1], axis[2]);
    return n > 1e-12 ? [axis[0] / n, axis[1] / n, axis[2] / n] : [1, 0, 0];
  }
  function matRotAxis(axis, q) {
    const [ux, uy, uz] = normAxis(axis);
    const c = Math.cos(q), s = Math.sin(q), t = 1 - c;
    return [
      t * ux * ux + c, t * ux * uy - s * uz, t * ux * uz + s * uy, 0,
      t * ux * uy + s * uz, t * uy * uy + c, t * uy * uz - s * ux, 0,
      t * ux * uz - s * uy, t * uy * uz + s * ux, t * uz * uz + c, 0,
      0, 0, 0, 1,
    ];
  }
  function matTrans(x, y, z) {
    return [1, 0, 0, x, 0, 1, 0, y, 0, 0, 1, z, 0, 0, 0, 1];
  }
  function transformPt(m, p) {
    return [
      m[0] * p[0] + m[1] * p[1] + m[2] * p[2] + m[3],
      m[4] * p[0] + m[5] * p[1] + m[6] * p[2] + m[7],
      m[8] * p[0] + m[9] * p[1] + m[10] * p[2] + m[11],
    ];
  }
  function evalModelFK(tree, qMap) {
    const transforms = {};
    if (!tree) return { transforms: {}, com: [0, 0, 0], eeLink: null, eePos: null };
    Object.keys(tree.links || {}).forEach((lname) => {
      transforms[lname] = IDENTITY_MAT;
    });
    const defaults = {};
    (tree.joints || []).forEach((j) => {
      defaults[j.name] = j.default_q || 0.0;
    });
    (tree.joints || []).forEach((j) => {
      let q = 0.0;
      if (j.mimic_joint) {
        const baseQ =
          qMap[j.mimic_joint] !== undefined
            ? qMap[j.mimic_joint]
            : (defaults[j.mimic_joint] || 0.0);
        q = j.mimic_multiplier * baseQ + j.mimic_offset;
      } else {
        q = qMap[j.name] !== undefined ? qMap[j.name] : (j.default_q || 0.0);
      }
      const tParent = transforms[j.parent] || IDENTITY_MAT;
      const tOrigin = matFromXyzRpy(j.xyz, j.rpy);
      let tMotion = IDENTITY_MAT;
      if (j.type === "revolute" || j.type === "continuous") {
        tMotion = matRotAxis(j.axis, q);
      } else if (j.type === "prismatic") {
        const u = normAxis(j.axis);
        tMotion = matTrans(u[0] * q, u[1] * q, u[2] * q);
      }
      let tChild = matMul(matMul(tParent, tOrigin), tMotion);
      if (j.child_xyz || j.child_rpy) {
        tChild = matMul(tChild, matFromXyzRpy(j.child_xyz || [0, 0, 0], j.child_rpy || [0, 0, 0]));
      }
      transforms[j.child] = tChild;
    });

    let totalMass = 0.0;
    let mx = 0.0, my = 0.0, mz = 0.0;
    Object.entries(tree.links || {}).forEach(([lname, info]) => {
      const m = info.mass || 0.0;
      if (m <= 0.0) return;
      const p = transformPt(transforms[lname] || IDENTITY_MAT, info.com_local || [0, 0, 0]);
      mx += m * p[0];
      my += m * p[1];
      mz += m * p[2];
      totalMass += m;
    });
    const com = totalMass > 1e-12 ? [mx / totalMass, my / totalMass, mz / totalMass] : [0, 0, 0];

    let eeName = tree.ee_link;
    if (!eeName && tree.joints && tree.joints.length) {
      eeName = tree.joints[tree.joints.length - 1].child;
    } else if (!eeName) {
      eeName = tree.root_link;
    }
    const eeTf = eeName ? transforms[eeName] : null;
    const eePos = eeTf ? [eeTf[3], eeTf[7], eeTf[11]] : null;
    return { transforms, com, eeLink: eeName, eePos };
  }

  const kinTree = data.kinematic_tree || { old: null, new: null, slider_joints: [] };
  const sliderJoints = kinTree.slider_joints || [];
  const qState = {};
  const sliderEls = {};
  const sliderListEl = document.getElementById("joint-sliders");
  const btnResetPose = document.getElementById("btn-reset-pose");
  const btnAnimateSweep = document.getElementById("btn-animate-sweep");
  let sweepAnimating = false;
  let sweepPhase = 0.0;
  let lastSweepTs = null;
  let scenePoseUpdater = null;

  function formatJointVal(val, unit) {
    return (val >= 0 ? "+" : "") + val.toFixed(3) + " " + unit;
  }

  if (sliderJoints.length === 0) {
    sliderListEl.innerHTML =
      '<div style="color: var(--muted); font-size: 11.5px;">No shared actuated joints.</div>';
    btnResetPose.disabled = true;
    btnAnimateSweep.disabled = true;
  } else {
    sliderJoints.forEach((j) => {
      qState[j.name] = j.initial_q || 0.0;
      const row = document.createElement("div");
      row.className = "joint-row";
      const header = document.createElement("div");
      header.className = "joint-header";
      const nameSpan = document.createElement("span");
      nameSpan.className = "joint-name";
      nameSpan.textContent = j.name;
      const valSpan = document.createElement("span");
      valSpan.className = "joint-val";
      valSpan.textContent = formatJointVal(qState[j.name], j.unit);
      header.appendChild(nameSpan);
      header.appendChild(valSpan);

      const input = document.createElement("input");
      input.type = "range";
      input.id = "slider-" + j.name;
      input.min = String(j.min_q);
      input.max = String(j.max_q);
      input.step = String(j.step);
      input.value = String(qState[j.name]);
      input.addEventListener("input", (e) => {
        if (sweepAnimating) {
          sweepAnimating = false;
          btnAnimateSweep.classList.remove("active");
          btnAnimateSweep.textContent = "Animate Sweep";
        }
        const v = parseFloat(e.target.value);
        qState[j.name] = v;
        valSpan.textContent = formatJointVal(v, j.unit);
        applyJointPose();
      });

      row.appendChild(header);
      row.appendChild(input);
      sliderListEl.appendChild(row);
      sliderEls[j.name] = { input, valSpan, spec: j };
    });
  }

  function updateHudReadout(fkOld, fkNew) {
    const hud = document.getElementById("ee-hud-readout");
    if (!hud) return;
    const comShiftMm =
      Math.hypot(
        fkNew.com[0] - fkOld.com[0],
        fkNew.com[1] - fkOld.com[1],
        fkNew.com[2] - fkOld.com[2]
      ) * 1000.0;
    const lines = ['<div class="hud-title">Live Pose Readout</div>'];
    if (fkOld.eePos && fkNew.eePos) {
      const dx = (fkNew.eePos[0] - fkOld.eePos[0]) * 1000.0;
      const dy = (fkNew.eePos[1] - fkOld.eePos[1]) * 1000.0;
      const dz = (fkNew.eePos[2] - fkOld.eePos[2]) * 1000.0;
      const distMm = Math.hypot(dx, dy, dz);
      const eeLabel = fkNew.eeLink || fkOld.eeLink || "EE";
      lines.push("<div>EE (" + eeLabel + ")</div>");
      lines.push(
        "<div>pos: [" +
          fkNew.eePos.map((v) => (v * 1000.0).toFixed(1)).join(", ") +
          "] mm</div>"
      );
      lines.push(
        "<div>delta: " +
          distMm.toFixed(2) +
          " mm (" +
          (dx >= 0 ? "+" : "") +
          dx.toFixed(1) +
          ", " +
          (dy >= 0 ? "+" : "") +
          dy.toFixed(1) +
          ", " +
          (dz >= 0 ? "+" : "") +
          dz.toFixed(1) +
          ")</div>"
      );
    }
    lines.push("<div>CoM shift: " + comShiftMm.toFixed(2) + " mm</div>");
    hud.innerHTML = lines.join("");
  }

  function applyJointPose() {
    const fkOld = evalModelFK(kinTree.old, qState);
    const fkNew = evalModelFK(kinTree.new, qState);
    updateHudReadout(fkOld, fkNew);
    if (scenePoseUpdater) {
      scenePoseUpdater(fkOld, fkNew);
    }
  }

  btnResetPose.addEventListener("click", () => {
    sweepAnimating = false;
    btnAnimateSweep.classList.remove("active");
    btnAnimateSweep.textContent = "Animate Sweep";
    sliderJoints.forEach((j) => {
      const qz = j.min_q <= 0.0 && 0.0 <= j.max_q ? 0.0 : Math.min(j.max_q, Math.max(j.min_q, 0.0));
      qState[j.name] = qz;
      const rec = sliderEls[j.name];
      if (rec) {
        rec.input.value = String(qz);
        rec.valSpan.textContent = formatJointVal(qz, j.unit);
      }
    });
    applyJointPose();
  });

  btnAnimateSweep.addEventListener("click", () => {
    if (!sliderJoints.length) return;
    sweepAnimating = !sweepAnimating;
    lastSweepTs = null;
    btnAnimateSweep.classList.toggle("active", sweepAnimating);
    btnAnimateSweep.textContent = sweepAnimating ? "Stop Sweep" : "Animate Sweep";
  });

  function stepSweep(ts) {
    if (!sweepAnimating || !sliderJoints.length) return;
    if (lastSweepTs === null) lastSweepTs = ts;
    const dt = Math.min((ts - lastSweepTs) * 0.001, 0.1);
    lastSweepTs = ts;
    sweepPhase += dt * 1.15;
    sliderJoints.forEach((j, idx) => {
      const mid = 0.5 * (j.min_q + j.max_q);
      const amp = 0.5 * (j.max_q - j.min_q) * 0.85;
      const q = mid + amp * Math.sin(sweepPhase + idx * 0.65);
      qState[j.name] = q;
      const rec = sliderEls[j.name];
      if (rec) {
        rec.input.value = String(q);
        rec.valSpan.textContent = formatJointVal(q, j.unit);
      }
    });
    applyJointPose();
  }

  // Compute initial HUD state immediately regardless of WebGL availability.
  applyJointPose();

  function startOfflineFallback() {
    document.getElementById("webgl-fallback").style.display = "flex";
    function offlineTick(ts) {
      stepSweep(ts);
      requestAnimationFrame(offlineTick);
    }
    requestAnimationFrame(offlineTick);
  }

  if (typeof THREE === "undefined" || typeof THREE.OrbitControls === "undefined") {
    startOfflineFallback();
    return;
  }

  const container = document.getElementById("canvas-container");
  let renderer;
  try {
    renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
  } catch (e) {
    startOfflineFallback();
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
  const linkGroups = { unchanged: {}, old: {}, new: {} };
  function getLinkGroup(role, linkName) {
    if (!linkGroups[role]) linkGroups[role] = {};
    if (!linkGroups[role][linkName]) {
      const grp = new THREE.Group();
      grp.matrixAutoUpdate = false;
      scene.add(grp);
      linkGroups[role][linkName] = grp;
    }
    return linkGroups[role][linkName];
  }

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
    getLinkGroup(m.role, m.link).add(threeMesh);
    meshRecords.push({ mesh: threeMesh, mat: mat, data: m, isGhost: isGhost });
  });

  const comGroup = new THREE.Group();
  const markerR = Math.max(bounds.radius * 0.032, 0.014);
  const sphereGeom = new THREE.SphereGeometry(markerR, 20, 16);
  const oldComMesh = new THREE.Mesh(sphereGeom, new THREE.MeshBasicMaterial({ color: 0xef4444 }));
  const newComMesh = new THREE.Mesh(sphereGeom, new THREE.MeshBasicMaterial({ color: 0x10b981 }));
  comGroup.add(oldComMesh, newComMesh);
  let comArrow = null;
  scene.add(comGroup);

  function setGroupMatrix(grp, m) {
    grp.matrix.set(
      m[0], m[1], m[2], m[3],
      m[4], m[5], m[6], m[7],
      m[8], m[9], m[10], m[11],
      m[12], m[13], m[14], m[15]
    );
    grp.updateMatrixWorld(true);
  }

  scenePoseUpdater = function (fkOld, fkNew) {
    Object.entries(linkGroups.old).forEach(([lname, grp]) => {
      setGroupMatrix(grp, (fkOld.transforms && fkOld.transforms[lname]) || IDENTITY_MAT);
    });
    Object.entries(linkGroups.new).forEach(([lname, grp]) => {
      setGroupMatrix(grp, (fkNew.transforms && fkNew.transforms[lname]) || IDENTITY_MAT);
    });
    Object.entries(linkGroups.unchanged).forEach(([lname, grp]) => {
      setGroupMatrix(
        grp,
        (fkNew.transforms && fkNew.transforms[lname]) ||
          (fkOld.transforms && fkOld.transforms[lname]) ||
          IDENTITY_MAT
      );
    });

    oldComMesh.position.set(fkOld.com[0], fkOld.com[1], fkOld.com[2]);
    newComMesh.position.set(fkNew.com[0], fkNew.com[1], fkNew.com[2]);
    if (comArrow) {
      comGroup.remove(comArrow);
      comArrow = null;
    }
    const p0 = oldComMesh.position;
    const p1 = newComMesh.position;
    const dir = p1.clone().sub(p0);
    const len = dir.length();
    if (len > 0.0005) {
      const headLen = Math.min(len * 0.35, markerR * 2.5);
      comArrow = new THREE.ArrowHelper(dir.normalize(), p0, len, 0xf8fafc, headLen, markerR * 1.4);
      comGroup.add(comArrow);
    }
  };
  applyJointPose();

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

  function animate(ts) {
    requestAnimationFrame(animate);
    stepSweep(ts);
    controls.update();
    renderer.render(scene, camera);
  }
  requestAnimationFrame(animate);
})();
</script>
</body>
</html>
"""
