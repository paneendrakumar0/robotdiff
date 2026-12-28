"""External benchmark package roots stay inside the pinned checkout."""

from __future__ import annotations

import json
import runpy
from pathlib import Path

import pytest


def test_benchmark_package_map_resolves_and_rejects_traversal(tmp_path: Path) -> None:
    script = Path(__file__).resolve().parents[1] / "scripts/benchmark_models.py"
    worker_environment = runpy.run_path(str(script))["_worker_environment"]
    root = tmp_path / "checkout"
    package = root / "kortex_description"
    package.mkdir(parents=True)

    env = worker_environment(
        root, {"package_map": {"kortex_description": "kortex_description"}}
    )
    assert json.loads(env["ROBOTDIFF_PACKAGE_MAP"]) == {
        "kortex_description": str(package.resolve())
    }

    with pytest.raises(ValueError, match="Unsafe package_map"):
        worker_environment(root, {"package_map": {"escape": "../outside"}})
