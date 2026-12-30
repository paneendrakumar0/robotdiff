"""Subprocess-isolated multi-check validation pipeline for Model Zoo representations."""

from __future__ import annotations

import json
import math
import subprocess
import sys
import tempfile
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

import numpy as np

from robotdiff.analysis import compute_jacobian, find_default_ee_link
from robotdiff.collision import check_self_collisions
from robotdiff.diff_engine import Severity, audit_model, diff_models
from robotdiff.exceptions import ParseError, RobotDiffError, UnsupportedFormatError
from robotdiff.impact import engineering_impact
from robotdiff.kinematics import compute_kinematics
from robotdiff.models import GeometryKind, JointType, RobotModel
from robotdiff.renderer import render_ghost_diff
from robotdiff.zoo.cache import CachedModel, ModelCache, load_cached_robot
from robotdiff.zoo.schema import (
    CheckOutcome,
    ModelRepresentation,
    RepresentationValidation,
    ValidationChecks,
    ValidationMetrics,
    ValidationStatus,
    ZooModelEntry,
)

_ACTUATED_TYPES = frozenset({JointType.REVOLUTE, JointType.CONTINUOUS, JointType.PRISMATIC})
_HIERARCHY_ERROR_CODES = frozenset({"empty_model", "orphan_link", "kinematic_cycle"})
_LIMIT_ERROR_CODES = frozenset({"inverted_joint_limits", "missing_joint_limits"})
_INERTIA_ERROR_CODES = frozenset(
    {
        "negative_mass",
        "zero_mass_moving_link",
        "asymmetric_inertia",
        "non_positive_definite_inertia",
        "triangle_inequality_violation",
    }
)
_INERTIA_WARNING_CODES = frozenset(
    {"unsupported_mjcf_implicit_geom_mass", "unsupported_mjcf_inertiafromgeom_override"}
)


def _sample_valid_pose(model: RobotModel, *, seed: int = 20261223) -> dict[str, float]:
    rng = np.random.default_rng(seed)
    positions: dict[str, float] = {}
    for name, joint in model.joints.items():
        if joint.joint_type not in _ACTUATED_TYPES:
            continue
        if joint.lower is not None and joint.upper is not None and joint.upper > joint.lower:
            mid = 0.5 * (joint.lower + joint.upper)
            half = 0.4 * (joint.upper - joint.lower)
            positions[name] = float(rng.uniform(mid - half, mid + half))
        elif joint.joint_type == JointType.PRISMATIC:
            positions[name] = float(rng.uniform(-0.05, 0.05))
        else:
            positions[name] = float(rng.uniform(-math.pi / 4.0, math.pi / 4.0))
    return positions


def _mesh_stats(model: RobotModel) -> tuple[int, int]:
    total = 0
    missing = 0
    for link in model.links.values():
        for geom in (*link.visuals, *link.collisions):
            if geom.kind == GeometryKind.MESH:
                total += 1
                if geom.mesh_exists is False:
                    missing += 1
    return total, missing


def _derive_supported_operations(checks: ValidationChecks, *, parsed: bool) -> list[str]:
    if not parsed:
        return []
    ops: list[str] = ["parse", "audit"]
    if checks.fk == CheckOutcome.PASSED:
        ops.append("fk")
    if checks.jacobian == CheckOutcome.PASSED:
        ops.append("jacobian")
    if checks.gravity == CheckOutcome.PASSED:
        ops.append("gravity")
    if checks.collision == CheckOutcome.PASSED:
        ops.append("collision")
    if checks.render == CheckOutcome.PASSED:
        ops.append("render")
    if checks.impact == CheckOutcome.PASSED:
        ops.append("impact")
    if checks.fk in (CheckOutcome.PASSED, CheckOutcome.PARTIAL):
        ops.append("diff")
    return ops


def evaluate_cached_model(
    cached: CachedModel,
    *,
    render_enabled: bool = True,
    memory_mib: int | None = None,
) -> RepresentationValidation:
    """Execute all applicable physical, kinematic, mesh, collision, render, and impact checks."""
    if memory_mib is not None:
        try:
            import resource
        except ImportError as exc:
            raise RobotDiffError("Memory limit requires POSIX resource module") from exc
        ceiling = memory_mib * 1024 * 1024
        _, hard_limit = resource.getrlimit(resource.RLIMIT_AS)
        if hard_limit != resource.RLIM_INFINITY:
            ceiling = min(ceiling, hard_limit)
        resource.setrlimit(resource.RLIMIT_AS, (ceiling, hard_limit))

    started = time.perf_counter()
    checks = ValidationChecks()
    metrics = ValidationMetrics()
    now_iso = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")

    try:
        model = load_cached_robot(cached)
    except UnsupportedFormatError as exc:
        checks.parse = CheckOutcome.FAILED
        metrics.execution_seconds = round(time.perf_counter() - started, 4)
        return RepresentationValidation(
            status=ValidationStatus.UNSUPPORTED,
            reason=f"{type(exc).__name__}: {exc}",
            checks=checks,
            metrics=metrics,
            supported_operations=[],
            tested_at=now_iso,
        )
    except ParseError as exc:
        checks.parse = CheckOutcome.FAILED
        msg = str(exc)
        status = (
            ValidationStatus.UNSUPPORTED
            if "Unsupported SDF joint type" in msg
            else ValidationStatus.UNRESOLVED
            if any(
                tok in msg.lower()
                for tok in (
                    "does not exist",
                    "file not found",
                    "included xacro file not found",
                    "undefined xacro arg",
                    "could not resolve '$(",
                    "without ros installed",
                )
            )
            else ValidationStatus.UPSTREAM_INVALID
        )
        metrics.execution_seconds = round(time.perf_counter() - started, 4)
        return RepresentationValidation(
            status=status,
            reason=f"{type(exc).__name__}: {exc}",
            checks=checks,
            metrics=metrics,
            supported_operations=[],
            tested_at=now_iso,
        )
    except RobotDiffError as exc:
        checks.parse = CheckOutcome.FAILED
        metrics.execution_seconds = round(time.perf_counter() - started, 4)
        return RepresentationValidation(
            status=ValidationStatus.UNRESOLVED,
            reason=f"{type(exc).__name__}: {exc}",
            checks=checks,
            metrics=metrics,
            supported_operations=[],
            tested_at=now_iso,
        )
    except MemoryError:
        checks.parse = CheckOutcome.FAILED
        metrics.execution_seconds = round(time.perf_counter() - started, 4)
        return RepresentationValidation(
            status=ValidationStatus.UNRESOLVED,
            reason="Worker virtual-memory limit exhausted during parsing",
            checks=checks,
            metrics=metrics,
            supported_operations=[],
            tested_at=now_iso,
        )
    except Exception as exc:
        checks.parse = CheckOutcome.FAILED
        metrics.execution_seconds = round(time.perf_counter() - started, 4)
        return RepresentationValidation(
            status=ValidationStatus.UPSTREAM_INVALID,
            reason=f"{type(exc).__name__}: {exc}",
            checks=checks,
            metrics=metrics,
            supported_operations=[],
            tested_at=now_iso,
        )

    metrics.links = len(model.links)
    metrics.joints = len(model.joints)
    metrics.actuated_dof = sum(joint.dof for joint in model.joints.values())
    metrics.warning_count = len(model.warnings)

    if not model.links:
        is_xacro_fragment = cached.format == "xacro"
        checks.parse = (
            CheckOutcome.NOT_APPLICABLE if is_xacro_fragment else CheckOutcome.FAILED
        )
        checks.hierarchy = (
            CheckOutcome.NOT_APPLICABLE if is_xacro_fragment else CheckOutcome.FAILED
        )
        metrics.execution_seconds = round(time.perf_counter() - started, 4)
        return RepresentationValidation(
            status=(
                ValidationStatus.UNSUPPORTED
                if is_xacro_fragment
                else ValidationStatus.UPSTREAM_INVALID
            ),
            reason=(
                "Zero-link Xacro macro/dependency fragment; standalone robot hierarchy absent"
                if is_xacro_fragment
                else "Model contains zero links; standalone robot hierarchy absent"
            ),
            checks=checks,
            metrics=metrics,
            supported_operations=[],
            tested_at=now_iso,
        )

    checks.parse = CheckOutcome.PASSED

    warning_codes = {w.code for w in model.warnings}
    audit_report = audit_model(model)
    reg_codes = {r.code for r in audit_report.regressions}
    err_regs = [r for r in audit_report.regressions if r.severity == Severity.ERROR]
    metrics.error_count = len(err_regs)

    if "kinematic_cycle" in reg_codes or "empty_model" in reg_codes:
        checks.hierarchy = CheckOutcome.FAILED
    elif "orphan_link" in reg_codes:
        checks.hierarchy = CheckOutcome.PARTIAL
    else:
        checks.hierarchy = CheckOutcome.PASSED

    if reg_codes & _LIMIT_ERROR_CODES:
        checks.joint_limits = (
            CheckOutcome.FAILED
            if "inverted_joint_limits" in reg_codes
            else CheckOutcome.PARTIAL
        )
    elif metrics.actuated_dof == 0:
        checks.joint_limits = CheckOutcome.NOT_APPLICABLE
    else:
        checks.joint_limits = CheckOutcome.PASSED

    if "negative_mass" in reg_codes or "non_positive_definite_inertia" in reg_codes:
        checks.mass_inertia = CheckOutcome.FAILED
    elif reg_codes & _INERTIA_ERROR_CODES or warning_codes & _INERTIA_WARNING_CODES:
        checks.mass_inertia = CheckOutcome.PARTIAL
    else:
        checks.mass_inertia = CheckOutcome.PASSED

    mesh_total, mesh_missing = _mesh_stats(model)
    missing_warn_count = sum(1 for w in model.warnings if w.code == "missing_mesh")
    metrics.missing_mesh_count = max(mesh_missing, missing_warn_count)
    if mesh_total == 0 and metrics.missing_mesh_count == 0:
        checks.meshes = CheckOutcome.NOT_APPLICABLE
    elif metrics.missing_mesh_count > 0:
        checks.meshes = CheckOutcome.PARTIAL if mesh_missing < mesh_total else CheckOutcome.FAILED
    else:
        checks.meshes = CheckOutcome.PASSED

    # Forward kinematics at zero and seeded poses
    kin_zero = audit_report.kinematics
    metrics.total_mass_kg = round(float(kin_zero.total_mass_kg), 6)
    metrics.com_world_m = [round(float(x), 6) for x in kin_zero.com_world_m.tolist()]
    metrics.reach_mm = round(float(kin_zero.reach_mm), 4)

    fk_ok = True
    try:
        sample_pose = _sample_valid_pose(model)
        kin_pose = compute_kinematics(model, joint_positions=sample_pose)
        all_mats = [*kin_zero.link_transforms.values(), *kin_pose.link_transforms.values()]
        if not all(np.all(np.isfinite(m)) for m in all_mats):
            fk_ok = False
    except Exception:
        fk_ok = False
    checks.fk = CheckOutcome.PASSED if fk_ok else CheckOutcome.FAILED

    # Jacobian
    ee_link = find_default_ee_link(model)
    if ee_link is None or metrics.actuated_dof == 0:
        checks.jacobian = CheckOutcome.NOT_APPLICABLE
    else:
        try:
            jac = compute_jacobian(model, ee_link=ee_link, kinematics=kin_zero)
            if jac is None:
                checks.jacobian = CheckOutcome.NOT_APPLICABLE
            elif np.all(np.isfinite(jac.jacobian)):
                checks.jacobian = CheckOutcome.PASSED
            else:
                checks.jacobian = CheckOutcome.FAILED
        except Exception:
            checks.jacobian = CheckOutcome.FAILED

    # Gravity loads
    if metrics.actuated_dof == 0 or not kin_zero.gravity_loads:
        checks.gravity = CheckOutcome.NOT_APPLICABLE
    else:
        all_finite = all(math.isfinite(g.torque_nm) for g in kin_zero.gravity_loads.values())
        checks.gravity = CheckOutcome.PASSED if all_finite else CheckOutcome.FAILED
    if checks.gravity == CheckOutcome.PASSED and warning_codes & _INERTIA_WARNING_CODES:
        checks.gravity = CheckOutcome.PARTIAL

    # Collision geometry
    try:
        col_res = check_self_collisions(model, kinematics=kin_zero)
        col_finite = (
            col_res.min_clearance_m is None or math.isfinite(col_res.min_clearance_m)
        )
        checks.collision = CheckOutcome.PASSED if col_finite else CheckOutcome.FAILED
    except Exception:
        checks.collision = CheckOutcome.FAILED

    # Visualization render
    if render_enabled:
        try:
            with tempfile.TemporaryDirectory(prefix="rd-zoo-render-") as tmp_dir:
                out_png = Path(tmp_dir) / "preview.png"
                render_ghost_diff(model, model, out_png, report=audit_report, fmt="png")
                checks.render = (
                    CheckOutcome.PASSED
                    if out_png.is_file() and out_png.stat().st_size > 0
                    else CheckOutcome.FAILED
                )
        except Exception:
            checks.render = CheckOutcome.FAILED
    else:
        checks.render = CheckOutcome.SKIPPED

    # Engineering impact analysis
    try:
        self_diff = diff_models(model, model)
        imp = engineering_impact(self_diff)
        checks.impact = (
            CheckOutcome.PASSED if imp.get("schema_version") == "1.0" else CheckOutcome.FAILED
        )
    except Exception:
        checks.impact = CheckOutcome.FAILED

    metrics.execution_seconds = round(time.perf_counter() - started, 4)

    status, reason = _classify_post_parse(
        checks=checks,
        warning_codes=warning_codes,
        reg_codes=reg_codes,
        missing_mesh_count=metrics.missing_mesh_count,
    )
    supported_ops = _derive_supported_operations(checks, parsed=True)
    return RepresentationValidation(
        status=status,
        reason=reason,
        checks=checks,
        metrics=metrics,
        supported_operations=supported_ops,
        tested_at=now_iso,
    )


def _classify_post_parse(
    *,
    checks: ValidationChecks,
    warning_codes: set[str],
    reg_codes: set[str],
    missing_mesh_count: int,
) -> tuple[ValidationStatus, str | None]:
    if "unsupported_mjcf_equality_constraints" in warning_codes:
        return (
            ValidationStatus.UNSUPPORTED,
            "MJCF equality constraints exceed tree-based kinematics scope",
        )
    if "unsupported_closed_loop_articulation" in warning_codes:
        return (
            ValidationStatus.UNSUPPORTED,
            "Closed-loop articulation exceeds tree-based kinematics scope",
        )
    if "unsupported_multi_model_world" in warning_codes:
        return (
            ValidationStatus.UNSUPPORTED,
            "Multi-model SDF world exceeds single-model analysis scope",
        )
    if checks.fk == CheckOutcome.FAILED or "kinematic_cycle" in reg_codes:
        return ValidationStatus.UPSTREAM_INVALID, "Invalid kinematic hierarchy or non-finite FK"

    reasons: list[str] = []
    if missing_mesh_count > 0:
        reasons.append(f"{missing_mesh_count} unresolved mesh URI(s)")
    if checks.hierarchy != CheckOutcome.PASSED:
        reasons.append(f"hierarchy={checks.hierarchy}")
    if checks.mass_inertia not in (CheckOutcome.PASSED, CheckOutcome.NOT_APPLICABLE):
        reasons.append(f"mass_inertia={checks.mass_inertia}")
    if checks.joint_limits not in (CheckOutcome.PASSED, CheckOutcome.NOT_APPLICABLE):
        reasons.append(f"joint_limits={checks.joint_limits}")
    if checks.jacobian not in (CheckOutcome.PASSED, CheckOutcome.NOT_APPLICABLE):
        reasons.append(f"jacobian={checks.jacobian}")
    if checks.gravity not in (CheckOutcome.PASSED, CheckOutcome.NOT_APPLICABLE):
        reasons.append(f"gravity={checks.gravity}")
    if checks.collision != CheckOutcome.PASSED:
        reasons.append(f"collision={checks.collision}")
    if checks.render not in (CheckOutcome.PASSED, CheckOutcome.SKIPPED):
        reasons.append(f"render={checks.render}")
    if checks.impact != CheckOutcome.PASSED:
        reasons.append(f"impact={checks.impact}")

    if reasons:
        return ValidationStatus.PARTIALLY_SUPPORTED, "; ".join(reasons)
    return ValidationStatus.PASSED, "All applicable validation checks passed"


def validate_representation(
    entry: ZooModelEntry,
    rep: ModelRepresentation,
    *,
    cache: ModelCache,
    offline: bool = False,
    isolate: bool = True,
    render_enabled: bool = True,
    timeout_seconds: int = 120,
    memory_mib: int | None = None,
) -> tuple[RepresentationValidation, CachedModel | None]:
    """Fetch (or read from cache) and run full validation checks on a representation."""
    now_iso = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    try:
        cached = cache.fetch(entry, rep, offline=offline, verify_integrity=True)
    except Exception as exc:
        val = RepresentationValidation(
            status=ValidationStatus.UNRESOLVED,
            reason=f"{type(exc).__name__}: {exc}",
            tested_at=now_iso,
        )
        return val, None

    if not isolate:
        res = evaluate_cached_model(
            cached, render_enabled=render_enabled, memory_mib=memory_mib
        )
        return res, cached

    payload = {
        "model_id": cached.model_id,
        "representation_id": cached.representation_id,
        "format": cached.format,
        "checkout_root": str(cached.checkout_root),
        "entry_path": str(cached.entry_path),
        "entry_sha256": cached.entry_sha256,
        "verified_bytes": cached.verified_bytes,
        "archive_sha256": cached.archive_sha256,
        "xacro_args": cached.xacro_args,
        "package_roots": [str(p) for p in cached.package_roots],
        "package_map": {k: str(v) for k, v in cached.package_map.items()},
        "redistribution_allowed": cached.redistribution_allowed,
        "license_blocker": cached.license_blocker,
        "render_enabled": render_enabled,
        "memory_mib": memory_mib,
    }
    try:
        proc = subprocess.run(
            [sys.executable, "-m", "robotdiff.zoo.validator", "--worker"],
            input=json.dumps(payload),
            capture_output=True,
            text=True,
            timeout=timeout_seconds,
            check=False,
        )
    except subprocess.TimeoutExpired:
        return (
            RepresentationValidation(
                status=ValidationStatus.UNRESOLVED,
                reason=f"Worker timed out after {timeout_seconds}s",
                tested_at=now_iso,
            ),
            cached,
        )

    if proc.returncode != 0:
        err_tail = (proc.stderr or proc.stdout or f"exit code {proc.returncode}")[-500:].strip()
        return (
            RepresentationValidation(
                status=ValidationStatus.UPSTREAM_INVALID,
                reason=f"Validation worker error: {err_tail}",
                tested_at=now_iso,
            ),
            cached,
        )

    try:
        out_dict = json.loads(proc.stdout)
    except json.JSONDecodeError as exc:
        return (
            RepresentationValidation(
                status=ValidationStatus.UPSTREAM_INVALID,
                reason=f"Invalid worker JSON output: {exc}",
                tested_at=now_iso,
            ),
            cached,
        )

    return RepresentationValidation.from_dict(out_dict), cached


def _worker_main() -> int:
    raw = sys.stdin.read()
    spec: dict[str, Any] = json.loads(raw)
    cached = CachedModel(
        model_id=str(spec["model_id"]),
        representation_id=str(spec["representation_id"]),
        format=str(spec["format"]),
        checkout_root=Path(spec["checkout_root"]),
        entry_path=Path(spec["entry_path"]),
        entry_sha256=str(spec["entry_sha256"]),
        verified_bytes=int(spec["verified_bytes"]),
        archive_sha256=spec.get("archive_sha256"),
        xacro_args=dict(spec.get("xacro_args", {})),
        package_roots=[Path(p) for p in spec.get("package_roots", [])],
        package_map={str(k): Path(v) for k, v in spec.get("package_map", {}).items()},
        redistribution_allowed=bool(spec.get("redistribution_allowed", False)),
        license_blocker=spec.get("license_blocker"),
    )
    res = evaluate_cached_model(
        cached,
        render_enabled=bool(spec.get("render_enabled", True)),
        memory_mib=spec.get("memory_mib"),
    )
    sys.stdout.write(json.dumps(res.to_dict()) + "\n")
    return 0


if __name__ == "__main__":
    if len(sys.argv) == 2 and sys.argv[1] == "--worker":
        raise SystemExit(_worker_main())
    raise SystemExit("Usage: python -m robotdiff.zoo.validator --worker")
