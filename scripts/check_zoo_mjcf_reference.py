"""Run one pinned MJCF reference comparison in a disposable worker process."""

from __future__ import annotations

import json
import sys
from pathlib import Path

from robotdiff.zoo.cache import CachedModel
from robotdiff.zoo.cross_format import verify_against_mujoco


def main() -> None:
    raw = json.load(sys.stdin)
    cached = CachedModel(
        model_id=raw["model_id"],
        representation_id=raw["representation_id"],
        format="mjcf",
        checkout_root=Path(raw["checkout_root"]),
        entry_path=Path(raw["entry_path"]),
        entry_sha256=raw["entry_sha256"],
        verified_bytes=raw["verified_bytes"],
    )
    result = verify_against_mujoco(cached, num_poses=100, tolerance=1e-8)
    print(json.dumps(result, default=float))


if __name__ == "__main__":
    main()
