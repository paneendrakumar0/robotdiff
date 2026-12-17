"""Engineering budget and policy gate configuration (`.robotdiff.yml`)."""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import yaml

from robotdiff.diff_engine import (
    AuditReport,
    DiffReport,
    Regression,
    Severity,
    attach_source_locations,
    audit_model,
    diff_models,
)
from robotdiff.exceptions import RobotDiffError
from robotdiff.git_refs import git_repo_root
from robotdiff.models import RobotModel
from robotdiff.srdf import SrdfModel

DEFAULT_CONFIG_FILENAMES = (".robotdiff.yml", ".robotdiff.yaml")

_POSE_SENSITIVE_CODES = frozenset(
    {
        "self_collision",
        "new_self_collision",
        "existing_self_collision",
        "gravity_torque_exceeds_effort_limit",
        "high_gravity_torque_utilization",
        "sensor_frame_shifted",
        "singularity_regression",
        "policy_budget_exceeded",
    }
)


@dataclass(slots=True)
class BudgetConfig:
    """Quantitative delta and utilization limits enforced on robot diffs."""

    max_mass_delta_kg: float | None = None
    max_mass_delta_pct: float | None = None
    max_com_shift_mm: float | None = None
    max_reach_delta_mm: float | None = None
    # Note: default physical checks warn > 85% and error > 100%; setting this enforces a hard gate.
    max_gravity_torque_utilization_pct: float | None = None


@dataclass(slots=True)
class ChecksConfig:
    """Toggle and filter rules for structural and self-collision checks."""

    fail_on_new_self_collision: bool = True
    ignore_links: list[str] = field(default_factory=list)
    ignore_collision_pairs: list[tuple[str, str]] = field(default_factory=list)


@dataclass(slots=True)
class RobotDiffConfig:
    """Parsed `.robotdiff.yml` policy configuration."""

    budgets: BudgetConfig = field(default_factory=BudgetConfig)
    checks: ChecksConfig = field(default_factory=ChecksConfig)
    poses: dict[str, dict[str, float]] = field(default_factory=dict)
    sweep_samples: int = 0
    source_path: Path | None = None


def discover_config(
    start_dir: Path | None = None,
    *,
    stop_at: Path | None = None,
) -> Path | None:
    """Search start_dir upward (bounded by stop_at or git repo root) for `.robotdiff.yml`."""
    start = (start_dir or Path.cwd()).resolve()
    if not start.is_dir():
        start = start.parent

    boundary = stop_at.resolve() if stop_at is not None else (git_repo_root(start) or start)
    curr = start
    while True:
        for fname in DEFAULT_CONFIG_FILENAMES:
            cand = curr / fname
            if cand.is_file():
                return cand
        if curr == boundary or curr.parent == curr:
            break
        curr = curr.parent
    return None


def load_config(
    config_path: str | Path | None = None,
    *,
    search_dir: Path | None = None,
    stop_at: Path | None = None,
) -> RobotDiffConfig:
    """Load `.robotdiff.yml` from config_path or auto-discover in search_dir/repo root."""
    if config_path is not None:
        resolved = Path(config_path)
        if not resolved.is_file():
            raise RobotDiffError(f"Config file not found: {resolved}")
    else:
        resolved = discover_config(search_dir, stop_at=stop_at)
        if resolved is None:
            return RobotDiffConfig()

    try:
        raw_text = resolved.read_text(encoding="utf-8")
        data = yaml.safe_load(raw_text)
    except (OSError, yaml.YAMLError) as exc:
        raise RobotDiffError(f"Failed to parse config '{resolved}': {exc}") from exc

    if data is None:
        return RobotDiffConfig(source_path=resolved)
    if not isinstance(data, Mapping):
        raise RobotDiffError(f"Config '{resolved}' must contain a YAML mapping at top level")

    return _parse_config_mapping(data, source_path=resolved)


def _parse_config_mapping(data: Mapping[str, Any], *, source_path: Path) -> RobotDiffConfig:
    raw_budgets = data.get("budgets") or {}
    if not isinstance(raw_budgets, Mapping):
        raise RobotDiffError(f"'{source_path}': 'budgets' must be a mapping")

    budgets = BudgetConfig(
        max_mass_delta_kg=_opt_non_negative_float(
            raw_budgets.get("max_mass_delta_kg"), "budgets.max_mass_delta_kg", source_path
        ),
        max_mass_delta_pct=_opt_non_negative_float(
            raw_budgets.get("max_mass_delta_pct"), "budgets.max_mass_delta_pct", source_path
        ),
        max_com_shift_mm=_opt_non_negative_float(
            raw_budgets.get("max_com_shift_mm"), "budgets.max_com_shift_mm", source_path
        ),
        max_reach_delta_mm=_opt_non_negative_float(
            raw_budgets.get("max_reach_delta_mm"), "budgets.max_reach_delta_mm", source_path
        ),
        max_gravity_torque_utilization_pct=_opt_non_negative_float(
            raw_budgets.get("max_gravity_torque_utilization_pct"),
            "budgets.max_gravity_torque_utilization_pct",
            source_path,
        ),
    )

    raw_checks = data.get("checks") or {}
    if not isinstance(raw_checks, Mapping):
        raise RobotDiffError(f"'{source_path}': 'checks' must be a mapping")

    fail_new_col = raw_checks.get("fail_on_new_self_collision", True)
    if not isinstance(fail_new_col, bool):
        raise RobotDiffError(
            f"'{source_path}': 'checks.fail_on_new_self_collision' must be a boolean"
        )

    raw_ignore_links = raw_checks.get("ignore_links") or []
    if not isinstance(raw_ignore_links, list) or not all(
        isinstance(x, str) for x in raw_ignore_links
    ):
        raise RobotDiffError(f"'{source_path}': 'checks.ignore_links' must be a list of strings")

    raw_ignore_pairs = raw_checks.get("ignore_collision_pairs") or []
    if not isinstance(raw_ignore_pairs, list):
        raise RobotDiffError(
            f"'{source_path}': 'checks.ignore_collision_pairs' must be a list of 2-link pairs"
        )
    ignore_pairs: list[tuple[str, str]] = []
    for item in raw_ignore_pairs:
        if (
            not isinstance(item, (list, tuple))
            or len(item) != 2
            or not isinstance(item[0], str)
            or not isinstance(item[1], str)
        ):
            raise RobotDiffError(
                f"'{source_path}': each entry in 'ignore_collision_pairs' must be [link_a, link_b]"
            )
        ignore_pairs.append((item[0], item[1]))

    checks = ChecksConfig(
        fail_on_new_self_collision=fail_new_col,
        ignore_links=list(raw_ignore_links),
        ignore_collision_pairs=ignore_pairs,
    )

    raw_poses = data.get("poses") or {}
    if not isinstance(raw_poses, Mapping):
        raise RobotDiffError(f"'{source_path}': 'poses' must be a mapping of pose_name -> joints")

    poses: dict[str, dict[str, float]] = {}
    for pose_name, joint_map in raw_poses.items():
        if not isinstance(pose_name, str):
            raise RobotDiffError(f"'{source_path}': pose name must be a string")
        if joint_map is None:
            poses[pose_name] = {}
            continue
        if not isinstance(joint_map, Mapping):
            raise RobotDiffError(
                f"'{source_path}': pose '{pose_name}' must map joint names to numbers"
            )
        parsed_joints: dict[str, float] = {}
        for jname, val in joint_map.items():
            parsed_joints[str(jname)] = _finite_float(
                val, f"poses.{pose_name}.{jname}", source_path
            )
        poses[pose_name] = parsed_joints

    raw_sweep = data.get("sweep_samples")
    if raw_sweep is None:
        raw_sweep = raw_checks.get("sweep_samples", 0)
    if isinstance(raw_sweep, bool) or not isinstance(raw_sweep, int) or raw_sweep < 0:
        raise RobotDiffError(f"'{source_path}': 'sweep_samples' must be a non-negative integer")

    return RobotDiffConfig(
        budgets=budgets,
        checks=checks,
        poses=poses,
        sweep_samples=int(raw_sweep),
        source_path=source_path,
    )


def _finite_float(raw: Any, field_name: str, source_path: Path) -> float:
    if isinstance(raw, bool) or not isinstance(raw, (int, float)):
        raise RobotDiffError(f"'{source_path}': '{field_name}' must be numeric")
    val = float(raw)
    if not math.isfinite(val):
        raise RobotDiffError(f"'{source_path}': '{field_name}' must be finite")
    return val


def _opt_non_negative_float(raw: Any, field_name: str, source_path: Path) -> float | None:
    if raw is None:
        return None
    val = _finite_float(raw, field_name, source_path)
    if val < 0.0:
        raise RobotDiffError(f"'{source_path}': '{field_name}' must be non-negative")
    return val


def apply_budget_checks(report: DiffReport, config: RobotDiffConfig) -> list[Regression]:
    """Check DiffReport against configured budgets and append ERROR regressions on breaches."""
    budgets = config.budgets
    added: list[Regression] = []

    if (
        budgets.max_mass_delta_kg is not None
        and abs(report.mass_delta_kg) > budgets.max_mass_delta_kg
    ):
        added.append(
            Regression(
                severity=Severity.ERROR,
                code="policy_budget_exceeded",
                message=(
                    f"Mass delta {report.mass_delta_kg:+.4f} kg exceeds budget "
                    f"of +/-{budgets.max_mass_delta_kg:.4f} kg"
                ),
                target=report.new_name,
                target_kind="model",
            )
        )

    if (
        budgets.max_mass_delta_pct is not None
        and report.mass_delta_pct is not None
        and abs(report.mass_delta_pct) > budgets.max_mass_delta_pct
    ):
        added.append(
            Regression(
                severity=Severity.ERROR,
                code="policy_budget_exceeded",
                message=(
                    f"Mass delta {report.mass_delta_pct:+.2f}% exceeds budget "
                    f"of +/-{budgets.max_mass_delta_pct:.2f}%"
                ),
                target=report.new_name,
                target_kind="model",
            )
        )

    if budgets.max_com_shift_mm is not None and report.com_shift_mm > budgets.max_com_shift_mm:
        added.append(
            Regression(
                severity=Severity.ERROR,
                code="policy_budget_exceeded",
                message=(
                    f"CoM shift {report.com_shift_mm:.2f} mm exceeds budget "
                    f"of {budgets.max_com_shift_mm:.2f} mm"
                ),
                target=report.new_name,
                target_kind="model",
            )
        )

    if (
        budgets.max_reach_delta_mm is not None
        and abs(report.reach_delta_mm) > budgets.max_reach_delta_mm
    ):
        added.append(
            Regression(
                severity=Severity.ERROR,
                code="policy_budget_exceeded",
                message=(
                    f"Workspace reach delta {report.reach_delta_mm:+.2f} mm exceeds budget "
                    f"of +/-{budgets.max_reach_delta_mm:.2f} mm"
                ),
                target=report.new_name,
                target_kind="model",
            )
        )

    if budgets.max_gravity_torque_utilization_pct is not None:
        limit = budgets.max_gravity_torque_utilization_pct
        for gd in report.gravity_diffs:
            if gd.utilization_new_pct is not None and gd.utilization_new_pct > limit:
                added.append(
                    Regression(
                        severity=Severity.ERROR,
                        code="policy_budget_exceeded",
                        message=(
                            f"Joint '{gd.joint_name}' gravity torque utilization "
                            f"{gd.utilization_new_pct:.1f}% exceeds budget of {limit:.1f}%"
                        ),
                        target=gd.joint_name,
                        target_kind="joint",
                    )
                )
        if report.sweep_diff is not None:
            for peak in report.sweep_diff.joint_peaks:
                if peak.utilization_new_pct is not None and peak.utilization_new_pct > limit:
                    added.append(
                        Regression(
                            severity=Severity.ERROR,
                            code="policy_budget_exceeded",
                            message=(
                                f"Swept peak torque utilization on joint '{peak.joint_name}' "
                                f"({peak.utilization_new_pct:.1f}%) exceeds budget of {limit:.1f}%"
                            ),
                            target=peak.joint_name,
                            target_kind="joint",
                        )
                    )

    report.regressions.extend(added)
    return added


def evaluate_policy(
    old_model: RobotModel,
    new_model: RobotModel,
    *,
    config: RobotDiffConfig | None = None,
    joint_positions: Mapping[str, float] | None = None,
    evaluate_extra_poses: bool = True,
    srdf_old: SrdfModel | None = None,
    srdf_new: SrdfModel | None = None,
    ee_link: str | None = None,
    sweep_samples: int | None = None,
) -> DiffReport:
    """Compute diff_models with configured ignores, budget gates, and extra named poses."""
    cfg = config if config is not None else RobotDiffConfig()
    resolved_sweep = sweep_samples if sweep_samples is not None else cfg.sweep_samples

    report = diff_models(
        old_model,
        new_model,
        joint_positions=joint_positions,
        ignore_links=cfg.checks.ignore_links,
        ignore_collision_pairs=cfg.checks.ignore_collision_pairs,
        fail_on_new_self_collision=cfg.checks.fail_on_new_self_collision,
        srdf_old=srdf_old,
        srdf_new=srdf_new,
        ee_link=ee_link,
        sweep_samples=resolved_sweep,
    )
    if cfg.source_path is not None:
        report.policy_source = cfg.source_path.name
    apply_budget_checks(report, cfg)

    if evaluate_extra_poses and cfg.poses and not joint_positions:
        existing_keys = {(r.severity, r.code, r.target) for r in report.regressions}
        for pose_name, pose_map in cfg.poses.items():
            if not pose_map:
                continue
            pose_rep = diff_models(
                old_model,
                new_model,
                joint_positions=pose_map,
                ignore_links=cfg.checks.ignore_links,
                ignore_collision_pairs=cfg.checks.ignore_collision_pairs,
                fail_on_new_self_collision=cfg.checks.fail_on_new_self_collision,
                ee_link=ee_link,
            )
            apply_budget_checks(pose_rep, cfg)
            for reg in pose_rep.regressions:
                key = (reg.severity, reg.code, reg.target)
                if reg.code not in _POSE_SENSITIVE_CODES and key in existing_keys:
                    continue
                if reg.code in _POSE_SENSITIVE_CODES or key not in existing_keys:
                    report.regressions.append(
                        Regression(
                            severity=reg.severity,
                            code=reg.code,
                            message=f"[pose '{pose_name}'] {reg.message}",
                            target=reg.target,
                            target_kind=reg.target_kind,
                            source_line=reg.source_line,
                            source_uri=reg.source_uri,
                        )
                    )

    attach_source_locations(report.regressions, new_model)
    return report


def _check_audit_gravity_budget(report: AuditReport, config: RobotDiffConfig) -> list[Regression]:
    limit = config.budgets.max_gravity_torque_utilization_pct
    if limit is None:
        return []
    added: list[Regression] = []
    for gl in report.gravity_loads:
        if gl.utilization_pct is not None and gl.utilization_pct > limit:
            added.append(
                Regression(
                    severity=Severity.ERROR,
                    code="policy_budget_exceeded",
                    message=(
                        f"Joint '{gl.joint_name}' gravity torque utilization "
                        f"{gl.utilization_pct:.1f}% exceeds budget of {limit:.1f}%"
                    ),
                    target=gl.joint_name,
                    target_kind="joint",
                )
            )
    if report.sweep_summary is not None:
        for peak in report.sweep_summary.joint_peaks.values():
            if peak.peak_utilization_pct is not None and peak.peak_utilization_pct > limit:
                added.append(
                    Regression(
                        severity=Severity.ERROR,
                        code="policy_budget_exceeded",
                        message=(
                            f"Swept peak torque utilization on joint '{peak.joint_name}' "
                            f"({peak.peak_utilization_pct:.1f}%) exceeds budget of {limit:.1f}%"
                        ),
                        target=peak.joint_name,
                        target_kind="joint",
                    )
                )
    report.regressions.extend(added)
    return added


def audit_policy(
    model: RobotModel,
    *,
    config: RobotDiffConfig | None = None,
    joint_positions: Mapping[str, float] | None = None,
    evaluate_extra_poses: bool = True,
    srdf: SrdfModel | None = None,
    ee_link: str | None = None,
    sweep_samples: int | None = None,
) -> AuditReport:
    """Audit a single RobotModel with configured ignores, utilization gates, and extra poses."""
    cfg = config if config is not None else RobotDiffConfig()
    resolved_sweep = sweep_samples if sweep_samples is not None else cfg.sweep_samples

    report = audit_model(
        model,
        joint_positions=joint_positions,
        ignore_links=cfg.checks.ignore_links,
        ignore_collision_pairs=cfg.checks.ignore_collision_pairs,
        fail_on_self_collision=cfg.checks.fail_on_new_self_collision,
        srdf=srdf,
        ee_link=ee_link,
        sweep_samples=resolved_sweep,
    )
    if cfg.source_path is not None:
        report.policy_source = cfg.source_path.name
    _check_audit_gravity_budget(report, cfg)

    if evaluate_extra_poses and cfg.poses and not joint_positions:
        existing_keys = {(r.severity, r.code, r.target) for r in report.regressions}
        for pose_name, pose_map in cfg.poses.items():
            if not pose_map:
                continue
            pose_rep = audit_model(
                model,
                joint_positions=pose_map,
                ignore_links=cfg.checks.ignore_links,
                ignore_collision_pairs=cfg.checks.ignore_collision_pairs,
                fail_on_self_collision=cfg.checks.fail_on_new_self_collision,
                ee_link=ee_link,
            )
            _check_audit_gravity_budget(pose_rep, cfg)
            for reg in pose_rep.regressions:
                key = (reg.severity, reg.code, reg.target)
                if reg.code not in _POSE_SENSITIVE_CODES and key in existing_keys:
                    continue
                if reg.code in _POSE_SENSITIVE_CODES or key not in existing_keys:
                    report.regressions.append(
                        Regression(
                            severity=reg.severity,
                            code=reg.code,
                            message=f"[pose '{pose_name}'] {reg.message}",
                            target=reg.target,
                            target_kind=reg.target_kind,
                            source_line=reg.source_line,
                            source_uri=reg.source_uri,
                        )
                    )

    attach_source_locations(report.regressions, model)
    return report
