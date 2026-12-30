"""Offline tests for Model Zoo cross-format correspondence and reference fallbacks."""

from __future__ import annotations

import importlib.util
from pathlib import Path

from robotdiff.parsers.loader import load_robot
from robotdiff.zoo.cache import CachedModel
from robotdiff.zoo.cross_format import (
    _pin_body_frame_id,
    compare_robot_models,
    match_names,
    verify_against_mujoco,
    verify_against_pinocchio,
)


def test_pinocchio_link_lookup_selects_body_frame() -> None:
    class Pin:
        class FrameType:
            BODY = object()

    class Model:
        def getFrameId(self, name: str, frame_type: object | None = None) -> int:
            assert name == "fsr0"
            assert frame_type is Pin.FrameType.BODY
            return 8

    assert _pin_body_frame_id(Model(), Pin, "fsr0") == 8


def test_match_names_normalizes_link_joint_suffixes() -> None:
    pairs, only_a, only_b = match_names(
        ["base_link", "shoulder_pan_joint", "extra_sensor_link"],
        ["base", "robot::shoulder_pan", "world"],
    )
    assert ("base_link", "base") in pairs
    assert ("shoulder_pan_joint", "robot::shoulder_pan") in pairs
    assert only_a == ["extra_sensor_link"]
    assert only_b == ["world"]


def test_compare_equivalent_urdf_and_mjcf_arm() -> None:
    urdf_model = load_robot("examples/six_dof_arm/v1.urdf")
    mjcf_model = load_robot("examples/six_dof_arm/v1.xml")
    report = compare_robot_models(
        urdf_model,
        mjcf_model,
        robot_id="six_dof_arm",
        rep_a_id="six_dof_arm__urdf",
        rep_b_id="six_dof_arm__mjcf",
    )
    phys = report["physical_comparison"]
    assert phys["actuated_dof_a"] == 6
    assert phys["matched_actuated_joints"] == 6
    assert abs(phys["mass_delta_kg"]) < 1e-6
    assert phys["fk_zero_pose_max_pos_diff_m"] < 1e-5
    assert phys["fk_sampled_pose_max_pos_diff_m"] < 1e-5


def test_optional_reference_verifiers_handle_missing_or_wrong_format(
    monkeypatch: object,
) -> None:
    cached_urdf = CachedModel(
        model_id="demo_arm",
        representation_id="demo_arm__urdf",
        format="urdf",
        checkout_root=Path("examples/six_dof_arm"),
        entry_path=Path("examples/six_dof_arm/v1.urdf"),
        entry_sha256="0" * 64,
        verified_bytes=1,
    )
    wrong_fmt = verify_against_mujoco(cached_urdf)
    if wrong_fmt["available"]:
        assert "skipped" in wrong_fmt

    cached_mjcf = CachedModel(
        model_id="demo_arm",
        representation_id="demo_arm__mjcf",
        format="mjcf",
        checkout_root=Path("examples/six_dof_arm"),
        entry_path=Path("examples/six_dof_arm/v1.xml"),
        entry_sha256="0" * 64,
        verified_bytes=1,
    )
    wrong_pin = verify_against_pinocchio(cached_mjcf)
    if wrong_pin["available"]:
        assert "skipped" in wrong_pin

    # Force unavailable optional reference packages and verify clean graceful fallback
    mp = monkeypatch  # type: ignore[assignment]
    mp.setattr(importlib.util, "find_spec", lambda _name: None)
    mj_missing = verify_against_mujoco(cached_mjcf)
    pin_missing = verify_against_pinocchio(cached_urdf)
    assert mj_missing == {
        "available": False,
        "reference": "MuJoCo",
        "reason": "mujoco not installed",
    }
    assert pin_missing == {
        "available": False,
        "reference": "Pinocchio",
        "reason": "pinocchio not installed",
    }
