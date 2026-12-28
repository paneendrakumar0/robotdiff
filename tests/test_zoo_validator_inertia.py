"""Supported primitive density inertia and unsupported MJCF constraints."""

from __future__ import annotations

from pathlib import Path

from robotdiff.zoo.cache import CachedModel
from robotdiff.zoo.schema import CheckOutcome, ValidationStatus
from robotdiff.zoo.validator import evaluate_cached_model


def test_primitive_density_mjcf_mass_and_gravity_are_checked(tmp_path: Path) -> None:
    model = tmp_path / "implicit.xml"
    model.write_text(
        '<mujoco><worldbody><body name="base">'
        '<geom type="box" size="0.1 0.1 0.1"/>'
        '<body name="tip" pos="0 0 0.3">'
        '<joint name="joint1" axis="0 1 0"/>'
        '<inertial mass="1" pos="0 0 0.1" diaginertia="0.01 0.01 0.01"/>'
        '</body></body></worldbody></mujoco>',
        encoding="utf-8",
    )
    cached = CachedModel(
        model_id="implicit",
        representation_id="implicit@mjcf",
        format="mjcf",
        checkout_root=tmp_path,
        entry_path=model,
        entry_sha256="0" * 64,
        verified_bytes=model.stat().st_size,
    )
    result = evaluate_cached_model(cached, render_enabled=False)
    assert result.checks.parse == CheckOutcome.PASSED
    assert result.checks.mass_inertia == CheckOutcome.PASSED
    assert result.checks.gravity == CheckOutcome.PASSED
    assert result.status == ValidationStatus.PASSED
    assert result.metrics.total_mass_kg == 9.0
    assert "gravity" in result.supported_operations


def test_mjcf_equality_constraint_is_classified_unsupported(tmp_path: Path) -> None:
    model = tmp_path / "loop.xml"
    model.write_text(
        '<mujoco><worldbody><body name="base"/></worldbody>'
        '<equality><connect body1="base" body2="base" anchor="0 0 0"/>'
        '</equality></mujoco>',
        encoding="utf-8",
    )
    cached = CachedModel(
        model_id="loop",
        representation_id="loop@mjcf",
        format="mjcf",
        checkout_root=tmp_path,
        entry_path=model,
        entry_sha256="0" * 64,
        verified_bytes=model.stat().st_size,
    )
    result = evaluate_cached_model(cached, render_enabled=False)
    assert result.checks.parse == CheckOutcome.PASSED
    assert result.status == ValidationStatus.UNSUPPORTED
    assert "equality constraints" in (result.reason or "")


def test_sdf_screw_joint_is_classified_unsupported(tmp_path: Path) -> None:
    model = tmp_path / "screw.sdf"
    model.write_text(
        '<sdf version="1.9"><model name="screw">'
        '<link name="base"/><link name="tip"/>'
        '<joint name="thread" type="screw"><parent>base</parent>'
        '<child>tip</child></joint></model></sdf>',
        encoding="utf-8",
    )
    cached = CachedModel(
        model_id="screw",
        representation_id="screw@sdf",
        format="sdf",
        checkout_root=tmp_path,
        entry_path=model,
        entry_sha256="0" * 64,
        verified_bytes=model.stat().st_size,
    )
    result = evaluate_cached_model(cached, render_enabled=False)
    assert result.checks.parse == CheckOutcome.FAILED
    assert result.status == ValidationStatus.UNSUPPORTED
    assert "Unsupported SDF joint type" in (result.reason or "")
