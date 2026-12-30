"""Regression checks for staged Model Zoo benchmark provenance and locking."""

from __future__ import annotations

import os
import runpy
import subprocess
from pathlib import Path

import pytest

from robotdiff.zoo.cache import ModelCache
from robotdiff.zoo.schema import (
    IntegrityInfo,
    ModelRegistry,
    ModelRepresentation,
    ValidationStatus,
    ZooModelEntry,
)

_RUNNER_PATH = Path(__file__).resolve().parents[1] / "scripts/run_zoo_stages.py"
_STAGE_RUNNER = runpy.run_path(str(_RUNNER_PATH))
_acquire_batch_lock = _STAGE_RUNNER["_acquire_batch_lock"]
_has_completed_evidence = _STAGE_RUNNER["_has_completed_evidence"]
_run_stage = _STAGE_RUNNER["run_stage"]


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


def test_budgeted_stage_evaluates_before_eviction(tmp_path: Path) -> None:
    source = Path("examples/six_dof_arm/v1.urdf").read_text(encoding="utf-8")
    models = []
    for number in (1, 2):
        repo = tmp_path / f"repo_{number}"
        repo.mkdir()
        (repo / "robot.urdf").write_text(
            source + "\n<!-- " + ("x" * (600 * 1024)) + " -->\n", encoding="utf-8"
        )
        subprocess.run(["git", "-C", str(repo), "init", "-q"], check=True)
        subprocess.run(["git", "-C", str(repo), "add", "."], check=True)
        subprocess.run(
            ["git", "-C", str(repo), "-c", "user.name=Test", "-c", "user.email=t@x",
             "commit", "-qm", "init"],
            check=True,
        )
        revision = subprocess.check_output(
            ["git", "-C", str(repo), "rev-parse", "HEAD"], text=True
        ).strip()
        rep = ModelRepresentation(
            id=f"robot_{number}@urdf", format="urdf", source_ecosystem="test",
            source_type="git", repository=str(repo), revision=revision,
            entry_point="robot.urdf", integrity=IntegrityInfo(revision=revision),
        )
        models.append(ZooModelEntry(
            id=f"robot_{number}", name=f"Robot {number}", manufacturer="Test",
            category="manipulator", dof=6, variants=[], primary_format="urdf",
            representations=[rep],
        ))
    registry = ModelRegistry(
        schema_version="1.0", registry_version="test", generated_at="2026-01-01T00:00:00Z",
        models=models,
    )
    cache = ModelCache(tmp_path / "cache", max_cache_mb=1, allow_local_remotes=True)
    summary, rows = _run_stage(
        registry, stage_limit=2, cache=cache, offline=False, all_formats=True,
        render_enabled=False, timeout_seconds=30, memory_mib=None, workers=2,
        fetch_workers=2, skip_completed=False,
    )
    assert summary["bounded_cache_worker_mode"] is True
    assert summary["cache_total_bytes"] <= cache.max_cache_bytes
    assert summary["counts"]["successfully_downloaded"] == 2
    assert summary["counts"]["successfully_parsed"] == 2, [r["validation"] for r in rows]
    assert len(rows) == 2
