"""Recheck the new pinned URDF robots against Pinocchio at 100 poses each.

Run: uv run --with pin python validation/check_new_urdf_pinocchio.py
Each reference runs in a subprocess with a timeout. Upstream files are unchanged.
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
from pathlib import Path

from robotdiff.zoo.cache import ModelCache
from robotdiff.zoo.cross_format import verify_against_pinocchio
from robotdiff.zoo.registry import load_registry

IDS = (
    "galaxea_r1_pro",
    "i2rt_big_yam",
    "i2rt_yam_pro",
    "i2rt_yam_ultra_v1",
    "i2rt_yam_ultra_v2",
    "meta_trifinger_edu",
    "poppy_humanoid",
    "psyonic_ability_hand",
)
WORKER_TIMEOUT_SECONDS = 600


def _worker(model_id: str, cache_dir: Path) -> int:
    registry = load_registry()
    model = next(model for model in registry.models if model.id == model_id)
    rep = model.get_representation("urdf")
    cached = ModelCache(cache_dir=cache_dir, max_cache_mb=1024).fetch(
        model, rep, offline=True, verify_integrity=True
    )
    result = verify_against_pinocchio(cached, num_poses=100, tolerance=1e-8)
    result.update(
        {
            "model_id": model_id,
            "representation_id": rep.id,
            "source_revision": rep.revision,
            "entry_sha256": rep.integrity.entry_sha256,
            "license": rep.license,
        }
    )
    print(json.dumps(result))
    return 0


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--worker")
    parser.add_argument("--cache-dir", type=Path, default=Path("/tmp/robotdiff-zoo-pin-100"))
    parser.add_argument(
        "--output", type=Path, default=Path("validation/zoo_new_urdf_pinocchio_100.json")
    )
    args = parser.parse_args()
    if args.worker:
        return _worker(args.worker, args.cache_dir)

    registry = load_registry()
    cache = ModelCache(cache_dir=args.cache_dir, max_cache_mb=1024)
    results = []
    for model_id in IDS:
        model = next(model for model in registry.models if model.id == model_id)
        rep = model.get_representation("urdf")
        try:
            cache.fetch(model, rep, offline=False, verify_integrity=True)
            completed = subprocess.run(
                [sys.executable, __file__, "--worker", model_id,
                 "--cache-dir", str(args.cache_dir)],
                capture_output=True,
                text=True,
                timeout=WORKER_TIMEOUT_SECONDS,
                check=False,
            )
            if completed.returncode:
                raise RuntimeError(completed.stderr[-2000:] or f"exit {completed.returncode}")
            results.append(json.loads(completed.stdout))
        except (OSError, RuntimeError, subprocess.TimeoutExpired, ValueError) as exc:
            results.append(
                {"model_id": model_id, "representation_id": rep.id,
                 "source_revision": rep.revision, "passed": False,
                 "error": f"{type(exc).__name__}: {exc}"}
            )
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(
            json.dumps({"schema_version": "1.0", "reference": "Pinocchio",
                        "requested_configurations_per_model": 100,
                        "timeout_seconds_per_model": WORKER_TIMEOUT_SECONDS,
                        "results": results}, indent=2) + "\n",
            encoding="utf-8",
        )
        print(model_id, "passed" if results[-1].get("passed") else "failed", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
