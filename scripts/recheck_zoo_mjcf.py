"""Recheck selected pinned Zoo MJCF representations against MuJoCo."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from robotdiff.zoo.cache import ModelCache
from robotdiff.zoo.cross_format import verify_against_mujoco
from robotdiff.zoo.registry import load_registry


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model_ids", nargs="+")
    parser.add_argument("--cache-dir", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--poses", type=int, default=25)
    args = parser.parse_args()

    registry = load_registry()
    cache = ModelCache(args.cache_dir)
    rows = []
    for model_id in args.model_ids:
        entry = next(model for model in registry.models if model.id == model_id)
        rep = entry.get_representation("mjcf")
        cached = cache.fetch(entry, rep, offline=True)
        result = verify_against_mujoco(cached, num_poses=args.poses)
        rows.append(
            {
                "model_id": model_id,
                "representation_id": rep.id,
                "repository": rep.repository,
                "revision": rep.revision,
                "entry_sha256": cached.entry_sha256,
                "license": rep.license,
                **result,
            }
        )
    payload = {"schema_version": "1.0", "results": rows}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(payload, indent=2))


if __name__ == "__main__":
    main()
