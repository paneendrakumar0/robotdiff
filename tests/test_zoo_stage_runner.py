"""Regression checks for staged Model Zoo benchmark provenance and locking."""

from __future__ import annotations

import os
import runpy
from pathlib import Path

import pytest

from robotdiff.zoo.schema import IntegrityInfo, ModelRepresentation, ValidationStatus

_RUNNER_PATH = Path(__file__).resolve().parents[1] / "scripts/run_zoo_stages.py"
_STAGE_RUNNER = runpy.run_path(str(_RUNNER_PATH))
_acquire_batch_lock = _STAGE_RUNNER["_acquire_batch_lock"]
_has_completed_evidence = _STAGE_RUNNER["_has_completed_evidence"]


@pytest.mark.skipif(os.name != "posix", reason="The staged runner uses POSIX file locking")
def test_staged_runner_rejects_concurrent_cache_writer(tmp_path: Path) -> None:
    first = _acquire_batch_lock(tmp_path)
    try:
        with pytest.raises(RuntimeError, match="Another Model Zoo batch"):
            _acquire_batch_lock(tmp_path)
    finally:
        first.close()

    second = _acquire_batch_lock(tmp_path)
    second.close()


def test_completed_evidence_requires_result_and_verified_entry_checksum() -> None:
    rep = ModelRepresentation(
        id="test_arm@urdf",
        format="urdf",
        source_ecosystem="manufacturer_repo",
        source_type="git",
        repository="https://github.com/example/test_arm",
        revision="a" * 40,
        entry_point="robot.urdf",
        integrity=IntegrityInfo(revision="a" * 40),
    )
    assert not _has_completed_evidence(rep)
    rep.validation.status = ValidationStatus.PASSED
    assert not _has_completed_evidence(rep)
    rep.integrity.entry_sha256 = "b" * 64
    assert _has_completed_evidence(rep)
