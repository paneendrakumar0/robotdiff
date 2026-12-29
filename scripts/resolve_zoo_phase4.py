"""Phase 4 compatibility recovery and MJCF mesh inertia verification."""

from __future__ import annotations

import hashlib
import json
import os
import subprocess
import sys
import time
from collections import Counter
from pathlib import Path
from typing import Any

from robotdiff.zoo.cache import CachedModel, ModelCache
from robotdiff.zoo.registry import (
    detect_registry_duplicates,
    load_registry,
    save_registry,
    summarize_registry,
)
from robotdiff.zoo.schema import ModelRepresentation, validate_registry_schema
from robotdiff.zoo.validator import validate_representation

REGISTRY_PATH = Path("src/robotdiff/zoo/data/registry.json")


def _apply_recoverable_dependency_updates(rep: ModelRepresentation) -> bool:
    changed = False
    rid = rep.id

    # 1. Scope Gepetto/example-robot-data asset_dirs to the specific subpackage(s) (keeps < 250 MiB)
    if "Gepetto/example-robot-data" in rep.repository and rep.asset_dirs == ["robots"]:
        parts = Path(rep.entry_point).parts
        subpkg = f"{parts[0]}/{parts[1]}" if len(parts) >= 2 else "robots"
        new_dirs = [subpkg]
        if rid == "b1_z1@urdf":
            new_dirs.append("robots/z1_description")
        rep.asset_dirs = sorted(set(new_dirs))
        changed = True

    # 2. Recoverable self-contained Xacro args & internal repository package mappings
    if rid == "hello_robot_stretch_4@xacro":
        rep.dependencies.package_map = {"stretch4_urdf": "stretch4_urdf"}
        rep.dependencies.xacro_args = {
            "batch": "francis",
            "tool": "eoa_wrist_dw4_tool_sg4",
            "pkg_path": "$(find stretch4_urdf)",
        }
        changed = True
    elif rid in ("yaskawa_es165@xacro", "yaskawa_es200_120@xacro"):
        if "motoman_es_support/config" not in rep.asset_dirs:
            rep.asset_dirs = sorted([*rep.asset_dirs, "motoman_es_support/config"])
        rep.dependencies.xacro_args = {
            "joint_velocities_file": (
                "$(find motoman_es_support)/config/joint_velocities_dx200.yaml"
            )
        }
        changed = True
    elif rid == "eth_neo9@xacro":
        rep.dependencies.xacro_args = {
            **rep.dependencies.xacro_args,
            "mav_name": "neo9",
            "namespace": "neo9",
        }
        changed = True
    elif rid == "eth_omav@xacro":
        rep.dependencies.xacro_args = {
            **rep.dependencies.xacro_args,
            "mav_name": "omav",
            "namespace": "omav",
        }
        changed = True
    elif rid == "eth_techpod@xacro":
        rep.asset_dirs = ["rotors_description", "rotors_gazebo/resource"]
        rep.dependencies.package_map = {
            "rotors_description": "rotors_description",
            "rotors_gazebo": "rotors_gazebo",
        }
        rep.dependencies.xacro_args = {
            "namespace": "techpod",
            "mav_name": "techpod",
            "aero_params_yaml_file": (
                "$(find rotors_gazebo)/resource/fixed_wing/aero_params_techpod.yaml"
            ),
            "vehicle_params_yaml_file": (
                "$(find rotors_gazebo)/resource/fixed_wing/techpod.yaml"
            ),
            "is_input_joystick": "false",
            "enable_mavlink_interface": "false",
            "enable_ground_truth": "true",
            "enable_logging": "false",
        }
        changed = True
    elif rid in ("hsrb@xacro", "hsrc@xacro"):
        if "hsrb_parts_description" not in rep.asset_dirs:
            rep.asset_dirs = sorted([*rep.asset_dirs, "hsrb_parts_description"])
        rep.dependencies.package_map = {
            **rep.dependencies.package_map,
            "hsrb_parts_description": "hsrb_parts_description",
        }
        changed = True
    elif rid == "rethink_baxter@xacro":
        if "rethink_ee_description" not in rep.asset_dirs:
            rep.asset_dirs = sorted([*rep.asset_dirs, "rethink_ee_description"])
        rep.dependencies.package_map = {
            **rep.dependencies.package_map,
            "rethink_ee_description": "rethink_ee_description",
        }
        changed = True
    elif rid == "husarion_rosbot_xl@xacro":
        if "rosbot_xl_controller" not in rep.asset_dirs:
            rep.asset_dirs = sorted([*rep.asset_dirs, "rosbot_xl_controller"])
        rep.dependencies.package_map = {
            **rep.dependencies.package_map,
            "rosbot_xl_controller": "rosbot_xl_controller",
        }
        changed = True
    elif rep.repository == "https://github.com/clearpathrobotics/clearpath_common":
        if "clearpath_control" not in rep.asset_dirs:
            rep.asset_dirs = sorted([*rep.asset_dirs, "clearpath_control"])
        rep.dependencies.package_map = {
            **rep.dependencies.package_map,
            "clearpath_control": "clearpath_control",
        }
        changed = True

    return changed


def _git_head() -> str:
    return subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip()


def _verify_mujoco_bounded(cached: CachedModel) -> dict[str, Any]:
    payload = {
        "model_id": cached.model_id,
        "representation_id": cached.representation_id,
        "checkout_root": str(cached.checkout_root),
        "entry_path": str(cached.entry_path),
        "entry_sha256": cached.entry_sha256,
        "verified_bytes": cached.verified_bytes,
    }
    def _limit_address_space() -> None:
        import resource

        ceiling = 4096 * 1024 * 1024
        resource.setrlimit(resource.RLIMIT_AS, (ceiling, ceiling))

    try:
        process = subprocess.run(
            [sys.executable, "scripts/check_zoo_mjcf_reference.py"],
            input=json.dumps(payload),
            text=True,
            capture_output=True,
            timeout=180,
            check=False,
            preexec_fn=_limit_address_space if os.name == "posix" else None,
        )
    except subprocess.TimeoutExpired:
        return {"available": True, "passed": False, "error": "MuJoCo worker timed out at 180 s"}
    if process.returncode:
        return {
            "available": True,
            "passed": False,
            "error": f"MuJoCo worker exit {process.returncode}: {process.stderr[-800:]}",
        }
    return json.loads(process.stdout)


def main() -> None:
    reg = load_registry(REGISTRY_PATH)
    cache = ModelCache(
        Path("/dev/shm/robotdiff-zoo-cache"),
        max_cache_mb=8192,
        timeout_seconds=60,
        allow_restricted_downloads=True,
    )

    target_rids: set[str] = set()
    mjcf_inertia_rids: set[str] = set()

    for model in reg.models:
        for rep in model.representations:
            was_status = str(rep.validation.status)
            changed = _apply_recoverable_dependency_updates(rep)
            # Do not re-fetch already-passing example-robot-data reps unless failing
            if changed and "Gepetto/example-robot-data" not in rep.repository:
                target_rids.add(rep.id)
            if was_status in ("unresolved", "upstream_invalid", "unsupported"):
                target_rids.add(rep.id)
            if rep.format == "mjcf" and rep.validation.checks.mass_inertia in (
                "partial",
                "failed",
            ):
                mjcf_inertia_rids.add(rep.id)
                target_rids.add(rep.id)

    mjcf_inertia_rids.update(
        {
            "flexiv_rizon4@mjcf",
            "flybody@mjcf",
            "franka_fr3@mjcf",
            "google_robot@mjcf",
            "isaac_isaacgym_ant@mjcf",
            "isaac_isaacgym_humanoid@mjcf",
            "mujoco_humanoid@mjcf",
            "rainbow_robotics_rby1@mjcf_2",
            "unitree_h2@mjcf",
            "wonik_allegro_hand@mjcf",
        }
    )
    target_rids.update(mjcf_inertia_rids)

    checkpoint_path = Path("validation/zoo_phase4_recovery.partial.json")
    source_paths = (
        Path(__file__),
        Path("src/robotdiff/parsers/mjcf_parser.py"),
        Path("src/robotdiff/parsers/xacro_parser.py"),
        Path("src/robotdiff/zoo/cache.py"),
        Path("src/robotdiff/zoo/validator.py"),
    )
    source_fingerprint = hashlib.sha256(
        b"".join(path.read_bytes() for path in source_paths)
    ).hexdigest()
    if checkpoint_path.exists():
        checkpoint = json.loads(checkpoint_path.read_text(encoding="utf-8"))
        if checkpoint.get("source_fingerprint") != source_fingerprint:
            checkpoint_path.unlink()
            recovery_rows = []
            mjcf_recheck_rows = []
        else:
            recovery_rows = checkpoint["results"]
            mjcf_recheck_rows = checkpoint["mjcf_results"]
    else:
        recovery_rows = []
        mjcf_recheck_rows = []
    completed_rids = {row["representation_id"] for row in recovery_rows}

    pending = [
        (model, rep)
        for model in reg.models
        for rep in model.representations
        if rep.id in target_rids and rep.id not in completed_rids
    ]

    def _priority(item: tuple[Any, ModelRepresentation]) -> tuple[int, str]:
        _, rep = item
        _, slot = cache._slot_dir_and_key(rep)
        if slot.is_dir():
            return (0, rep.id)
        if rep.source_type == "git":
            return (1, rep.id)
        return (2, rep.id)

    for model, rep in sorted(pending, key=_priority):
        prev_status = str(rep.validation.status)
        prev_reason = rep.validation.reason
        prev_parse = str(rep.validation.checks.parse)
        prev_mass_inertia = str(rep.validation.checks.mass_inertia)
        prev_mass = rep.validation.metrics.total_mass_kg

        t0 = time.monotonic()
        rep.validation, cached = validate_representation(
            model,
            rep,
            cache=cache,
            offline=False,
            isolate=True,
            render_enabled=True,
            timeout_seconds=120,
            memory_mib=4096,
        )
        if cached is not None and rep.integrity is not None:
            rep.integrity.entry_sha256 = cached.entry_sha256
            rep.integrity.verified_bytes = cached.verified_bytes
            if cached.archive_sha256:
                rep.integrity.archive_sha256 = cached.archive_sha256

        if rep.id in mjcf_inertia_rids:
            mj_info: dict[str, Any] = {"available": False}
            if cached is not None and rep.format == "mjcf":
                try:
                        mj_info = _verify_mujoco_bounded(cached)
                except Exception as exc:
                    mj_info = {"available": True, "error": str(exc), "passed": False}
            mjcf_recheck_rows.append(
                {
                    "model_id": model.id,
                    "representation_id": rep.id,
                    "prev_status": prev_status,
                    "prev_mass_inertia": prev_mass_inertia,
                    "prev_mass_kg": prev_mass,
                    "new_status": str(rep.validation.status),
                    "new_mass_inertia": str(rep.validation.checks.mass_inertia),
                    "new_mass_kg": rep.validation.metrics.total_mass_kg,
                    "new_reason": rep.validation.reason,
                    "mujoco_100_pose": {
                        "passed": mj_info.get("passed"),
                        "tolerance": mj_info.get("tolerance"),
                        "max_errors": mj_info.get("metrics"),
                        "rms_errors": mj_info.get("rms_errors"),
                        "error": mj_info.get("error"),
                    },
                }
            )

        recovery_rows.append(
            {
                "model_id": model.id,
                "representation_id": rep.id,
                "format": rep.format,
                "prev_status": prev_status,
                "prev_parse": prev_parse,
                "prev_reason": prev_reason,
                "new_status": str(rep.validation.status),
                "new_parse": str(rep.validation.checks.parse),
                "new_reason": rep.validation.reason,
                "links": rep.validation.metrics.links,
                "joints": rep.validation.metrics.joints,
                "elapsed_s": round(time.monotonic() - t0, 3),
            }
        )
        model.refresh_summary_fields()
        save_registry(reg, REGISTRY_PATH)
        checkpoint_payload = {
            "schema_version": "1.0",
            "source_fingerprint": source_fingerprint,
            "results": recovery_rows,
            "mjcf_results": mjcf_recheck_rows,
        }
        temporary_path = checkpoint_path.with_suffix(".json.tmp")
        temporary_path.write_text(
            json.dumps(checkpoint_payload, indent=2) + "\n", encoding="utf-8"
        )
        temporary_path.replace(checkpoint_path)

    schema_errs = validate_registry_schema(reg.to_dict())
    dups = detect_registry_duplicates(reg)
    assert not schema_errs, schema_errs
    assert not dups, dups
    save_registry(reg, REGISTRY_PATH)

    summary = summarize_registry(reg)
    commit_sha = _git_head()

    mj_payload = {
        "schema_version": "1.0",
        "git_commit": commit_sha,
        "count": len(mjcf_recheck_rows),
        "tolerance_note": "Original strict 1e-8 tolerance retained for every quantity.",
        "results": mjcf_recheck_rows,
    }
    Path("validation/zoo_mjcf_mesh_mass_recheck.json").write_text(
        json.dumps(mj_payload, indent=2) + "\n", encoding="utf-8"
    )

    rec_payload = {
        "schema_version": "1.0",
        "git_commit": commit_sha,
        "evaluated_representations": len(recovery_rows),
        "registry_summary": summary,
        "status_transitions": dict(
            Counter(f"{r['prev_status']}->{r['new_status']}" for r in recovery_rows)
        ),
        "results": recovery_rows,
    }
    Path("validation/zoo_phase4_recovery.json").write_text(
        json.dumps(rec_payload, indent=2) + "\n", encoding="utf-8"
    )

    lines = [
        "# Model Zoo Phase 4 Compatibility Recovery and Triage",
        "",
        f"Evaluated {len(recovery_rows)} targeted representations against commit `{commit_sha}` "
        "(baseline triage preserved unchanged in `validation/ZOO_FAILURE_TRIAGE.md`).",
        "",
        f"- **Updated registry physical-robot statuses:** `{summary['statuses']}`",
        f"- **MJCF mesh/capsule inertia rechecks:** {len(mjcf_recheck_rows)} representations",
        "",
        "## Flexiv Rizon4, Franka FR3, and MJCF Mesh/Capsule Inertia Recheck (100 poses vs MuJoCo)",
        "",
        (
            "| Representation | Before | After | Mass (kg) | Max Mass Err (kg) | "
            "Max CoM Err (m) | MuJoCo Pass |"
        ),
        "|---|---|---|---:|---:|---:|:---:|",
    ]
    for row in mjcf_recheck_rows:
        mj = row["mujoco_100_pose"]
        mx = mj.get("max_errors") or {}
        merr = f"{mx['mass_error_kg_max']:.2e}" if "mass_error_kg_max" in mx else "-"
        cerr = f"{mx['com_error_m_max']:.2e}" if "com_error_m_max" in mx else "-"
        lines.append(
            f"| `{row['representation_id']}` | "
            f"{row['prev_mass_inertia']} ({row['prev_mass_kg']}) | "
            f"{row['new_mass_inertia']} ({row['new_mass_kg']}) | {row['new_mass_kg']} | "
            f"{merr} | {cerr} | {mj.get('passed')} |"
        )
    lines.extend(["", "## Status transitions", ""])
    lines.append("| Transition | Count |")
    lines.append("|---|---:|")
    for k, v in sorted(rec_payload["status_transitions"].items()):
        lines.append(f"| `{k}` | {v} |")
    lines.append("")
    Path("validation/ZOO_PHASE4_TRIAGE.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(
        "DONE:",
        json.dumps(
            {"summary": summary["statuses"], "transitions": rec_payload["status_transitions"]},
            indent=2,
        ),
    )


if __name__ == "__main__":
    main()
