"""Offline Model Zoo cache, integrity, confinement, zip-slip, and LRU tests."""

from __future__ import annotations

import io
import os
import shutil
import subprocess
import time
import zipfile
from pathlib import Path, PurePosixPath

import pytest

from robotdiff.exceptions import RobotDiffError
from robotdiff.zoo.cache import ModelCache, _safe_extract_zip, load_cached_robot, sha256_file
from robotdiff.zoo.schema import DependencySpec, IntegrityInfo, ModelRepresentation, ZooModelEntry


def _init_local_git_repo(repo_dir: Path, files: dict[str, str]) -> str:
    repo_dir.mkdir(parents=True, exist_ok=True)
    for rel, content in files.items():
        target = repo_dir / rel
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(content, encoding="utf-8")
    subprocess.run(["git", "-C", str(repo_dir), "init", "-q"], check=True)
    subprocess.run(
        ["git", "-C", str(repo_dir), "config", "user.email", "test@example.com"], check=True
    )
    subprocess.run(["git", "-C", str(repo_dir), "config", "user.name", "Tester"], check=True)
    subprocess.run(["git", "-C", str(repo_dir), "add", "."], check=True)
    subprocess.run(["git", "-C", str(repo_dir), "commit", "-q", "-m", "init"], check=True)
    out = subprocess.run(
        ["git", "-C", str(repo_dir), "rev-parse", "HEAD"],
        check=True,
        capture_output=True,
        text=True,
    )
    return out.stdout.strip()


def _make_git_entry(
    *,
    model_id: str,
    repo_path: Path,
    rev: str,
    entry_point: str,
    entry_sha256: str | None = None,
    package_map: dict[str, str] | None = None,
) -> tuple[ZooModelEntry, ModelRepresentation]:
    rep = ModelRepresentation(
        id=f"{model_id}__urdf",
        format="urdf",
        source_ecosystem="manufacturer_repo",
        source_type="git",
        repository=str(repo_path),
        revision=rev,
        entry_point=entry_point,
        asset_dirs=[str(PurePosixPath(entry_point).parent)],
        dependencies=DependencySpec(package_map=package_map or {}),
        license="MIT",
        asset_license="MIT",
        redistribution_allowed=True,
        integrity=IntegrityInfo(revision=rev, entry_sha256=entry_sha256),
    )
    entry = ZooModelEntry(
        id=model_id,
        name=model_id,
        manufacturer="TestLab",
        category="manipulator",
        dof=6,
        variants=[],
        primary_format="urdf",
        representations=[rep],
    )
    return entry, rep


def test_local_git_fetch_cache_hit_offline_and_sha_check(tmp_path: Path) -> None:
    src_urdf = Path("examples/six_dof_arm/v1.urdf").read_text(encoding="utf-8")
    repo = tmp_path / "upstream_arm"
    rev = _init_local_git_repo(
        repo,
        {
            "pkg_arm/package.xml": "<package><name>pkg_arm</name></package>\n",
            "pkg_arm/urdf/arm.urdf": src_urdf,
        },
    )
    digest, _ = sha256_file(repo / "pkg_arm/urdf/arm.urdf")
    cache = ModelCache(tmp_path / "cache", allow_local_remotes=True)

    entry, rep = _make_git_entry(
        model_id="local_arm",
        repo_path=repo,
        rev=rev,
        entry_point="pkg_arm/urdf/arm.urdf",
        entry_sha256=digest,
        package_map={"pkg_arm": "pkg_arm"},
    )
    cached = cache.fetch(entry, rep)
    assert cached.entry_sha256 == digest
    assert cached.entry_path.is_file()
    assert "pkg_arm" in cached.package_map

    robot = load_cached_robot(cached)
    assert len(robot.links) == 7

    # Offline cache hit succeeds once fetched
    cached_offline = cache.fetch(entry, rep, offline=True)
    assert cached_offline.entry_path == cached.entry_path

    # Tampering or wrong expected SHA-256 fails verification
    bad_rep = ModelRepresentation.from_dict(
        {
            **rep.to_dict(),
            "integrity": {"revision": rev, "entry_sha256": "0" * 64},
        }
    )
    with pytest.raises(RobotDiffError, match="SHA-256 mismatch"):
        cache.fetch(entry, bad_rep, offline=True)


def test_offline_miss_traversal_and_symlink_rejection(tmp_path: Path) -> None:
    cache = ModelCache(tmp_path / "cache", allow_local_remotes=True)
    entry, rep = _make_git_entry(
        model_id="uncached_bot",
        repo_path=tmp_path / "missing_repo",
        rev="a" * 40,
        entry_point="robot.urdf",
    )
    with pytest.raises(RobotDiffError, match="not cached for offline use"):
        cache.fetch(entry, rep, offline=True)

    slot = tmp_path / "slot"
    slot.mkdir()
    outside = tmp_path / "outside.urdf"
    outside.write_text("<robot name='escape'/>", encoding="utf-8")

    with pytest.raises(RobotDiffError):
        cache._resolve_entry_within_root(slot, "../outside.urdf")

    sym = slot / "sym.urdf"
    try:
        sym.symlink_to(outside)
    except OSError:
        pytest.skip("Symlink creation requires privileges on this platform")
    with pytest.raises(RobotDiffError, match="escapes|disallowed"):
        cache._resolve_entry_within_root(slot, "sym.urdf")


def test_zip_slip_and_symlink_rejection_and_lru_prune(tmp_path: Path) -> None:
    bad_zip = tmp_path / "slip.zip"
    with zipfile.ZipFile(bad_zip, "w") as zf:
        zf.writestr("../../evil.txt", "pwn")
    with pytest.raises(RobotDiffError):
        _safe_extract_zip(bad_zip, tmp_path / "out1", max_bytes=1024 * 1024)

    sym_zip = tmp_path / "sym.zip"
    with zipfile.ZipFile(sym_zip, "w") as zf:
        info = zipfile.ZipInfo("link.txt")
        info.create_system = 3
        info.external_attr = (0o120777 << 16)
        zf.writestr(info, "/etc/passwd")
    with pytest.raises(RobotDiffError, match="Symlink"):
        _safe_extract_zip(sym_zip, tmp_path / "out2", max_bytes=1024 * 1024)

    # LRU pruning evicts older cache slot first
    src_urdf = Path("examples/six_dof_arm/v1.urdf").read_text(encoding="utf-8")
    pad = "<!-- " + ("x" * (600 * 1024)) + " -->\n"
    repo_a = tmp_path / "repo_a"
    rev_a = _init_local_git_repo(repo_a, {"a.urdf": src_urdf + pad})
    repo_b = tmp_path / "repo_b"
    rev_b = _init_local_git_repo(repo_b, {"b.urdf": src_urdf + pad})

    cache = ModelCache(tmp_path / "lru_cache", max_cache_mb=1, allow_local_remotes=True)
    e_a, r_a = _make_git_entry(model_id="bot_a", repo_path=repo_a, rev=rev_a, entry_point="a.urdf")
    e_b, r_b = _make_git_entry(model_id="bot_b", repo_path=repo_b, rev=rev_b, entry_point="b.urdf")

    cache.fetch(e_a, r_a)
    time.sleep(0.02)
    cache.fetch(e_b, r_b)
    st = cache.status()
    assert st["total_bytes"] <= 1024 * 1024
    assert st["slot_count"] == 1
    assert not cache._slot_dir_and_key(r_a)[1].exists()
    assert cache._slot_dir_and_key(r_b)[1].exists()
    assert cache.prune(max_bytes=1024 * 1024) == 0

    removed = cache.clear()
    assert removed >= 0
    assert not (tmp_path / "lru_cache/sources").exists()
    assert os.environ.get("ROBOTDIFF_OFFLINE") is None
    shutil.rmtree(tmp_path, ignore_errors=True)


def test_fetch_rejects_oversized_checkout_and_cleans_interrupted_temp(tmp_path: Path) -> None:
    source = Path("examples/six_dof_arm/v1.urdf").read_text(encoding="utf-8")
    # Incompressible input ensures both the sparse Git object and checkout count.
    oversized = source + "\n<!-- " + os.urandom(2 * 1024 * 1024).hex() + " -->\n"
    repo = tmp_path / "large_repo"
    revision = _init_local_git_repo(repo, {"large.urdf": oversized})
    entry, rep = _make_git_entry(
        model_id="large_bot", repo_path=repo, rev=revision, entry_point="large.urdf"
    )
    cache = ModelCache(tmp_path / "small_cache", max_cache_mb=1, allow_local_remotes=True)
    stale = cache.root / "sources" / ".tmp-git-interrupted"
    stale.mkdir(parents=True)
    (stale / "partial").write_bytes(b"partial")

    with pytest.raises(RobotDiffError, match="cache budget"):
        cache.fetch(entry, rep)

    assert not stale.exists()
    assert not cache._slot_dir_and_key(rep)[1].exists()
    assert cache.status()["total_bytes"] <= cache.max_cache_bytes


def test_cache_transaction_lock_rejects_concurrent_writer(tmp_path: Path) -> None:
    first = ModelCache(tmp_path / "shared")
    second = ModelCache(tmp_path / "shared", timeout_seconds=0)
    with (
        first._transaction_lock(),
        pytest.raises(RobotDiffError, match="cache lock"),
        second._transaction_lock(),
    ):
        pass


def test_http_download_counts_temp_bytes_and_cleans_partial_file(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    class Response(io.BytesIO):
        headers: dict[str, str] = {}

    monkeypatch.setattr(
        "robotdiff.zoo.cache.urllib.request.urlopen",
        lambda _request, timeout: Response(b"a" * (2 * 1024 * 1024)),
    )
    cache = ModelCache(tmp_path / "http_cache", max_cache_mb=1, max_model_mb=4)
    cache._ensure_layout()
    temporary = cache.root / "fuel" / "partial.zip"

    with pytest.raises(RobotDiffError, match="cache budget"):
        cache._download_bounded("https://example.com/model.zip", temporary)

    assert not temporary.exists()
    assert cache.status()["total_bytes"] == 0
