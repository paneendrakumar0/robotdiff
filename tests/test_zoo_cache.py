"""Offline Model Zoo cache, integrity, confinement, zip-slip, and LRU tests."""

from __future__ import annotations

import gzip
import io
import os
import shutil
import subprocess
import tarfile
import time
import zipfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path, PurePosixPath

import pytest

from robotdiff.exceptions import RobotDiffError
from robotdiff.zoo.cache import (
    ModelCache,
    _safe_extract_tar_gz,
    _safe_extract_zip,
    load_cached_robot,
    sha256_file,
)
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


def test_git_submodule_and_tree_symlink_rejected_before_checkout(tmp_path: Path) -> None:
    sub_repo = tmp_path / "sub_repo"
    sub_rev = _init_local_git_repo(sub_repo, {"sub.urdf": "<robot name='sub'/>\n"})

    parent_sub = tmp_path / "with_submodule"
    _init_local_git_repo(parent_sub, {"pkg/robot.urdf": "<robot name='top'/>\n"})
    subprocess.run(
        [
            "git",
            "-C",
            str(parent_sub),
            "update-index",
            "--add",
            "--cacheinfo",
            f"160000,{sub_rev},pkg/dep_sub",
        ],
        check=True,
    )
    subprocess.run(
        ["git", "-C", str(parent_sub), "commit", "-q", "-m", "add-submodule"], check=True
    )
    parent_rev = subprocess.run(
        ["git", "-C", str(parent_sub), "rev-parse", "HEAD"],
        check=True,
        capture_output=True,
        text=True,
    ).stdout.strip()

    cache = ModelCache(tmp_path / "cache", allow_local_remotes=True)
    entry_sub, rep_sub = _make_git_entry(
        model_id="sub_bot",
        repo_path=parent_sub,
        rev=parent_rev,
        entry_point="pkg/robot.urdf",
    )
    with pytest.raises(RobotDiffError, match="submodule"):
        cache.fetch(entry_sub, rep_sub)
    assert not cache._slot_dir_and_key(rep_sub)[1].exists()

    # Git tree symlink entry (120000) inside sparse pattern is also rejected in preflight
    sym_repo = tmp_path / "with_symlink"
    sym_repo.mkdir()
    (sym_repo / "pkg").mkdir()
    (sym_repo / "pkg/robot.urdf").write_text("<robot name='sym'/>\n", encoding="utf-8")
    subprocess.run(["git", "-C", str(sym_repo), "init", "-q"], check=True)
    subprocess.run(
        ["git", "-C", str(sym_repo), "config", "user.email", "test@example.com"], check=True
    )
    subprocess.run(["git", "-C", str(sym_repo), "config", "user.name", "Tester"], check=True)
    blob_sha = subprocess.run(
        ["git", "-C", str(sym_repo), "hash-object", "-w", "--stdin"],
        input="/etc/passwd",
        text=True,
        capture_output=True,
        check=True,
    ).stdout.strip()
    subprocess.run(
        [
            "git",
            "-C",
            str(sym_repo),
            "update-index",
            "--add",
            "--cacheinfo",
            f"120000,{blob_sha},pkg/leak",
        ],
        check=True,
    )
    subprocess.run(["git", "-C", str(sym_repo), "add", "pkg/robot.urdf"], check=True)
    subprocess.run(["git", "-C", str(sym_repo), "commit", "-q", "-m", "sym"], check=True)
    sym_rev = subprocess.run(
        ["git", "-C", str(sym_repo), "rev-parse", "HEAD"],
        check=True,
        capture_output=True,
        text=True,
    ).stdout.strip()

    entry_sym, rep_sym = _make_git_entry(
        model_id="sym_bot",
        repo_path=sym_repo,
        rev=sym_rev,
        entry_point="pkg/robot.urdf",
    )
    with pytest.raises(RobotDiffError, match="Symbolic link"):
        cache.fetch(entry_sym, rep_sym)
    assert not cache._slot_dir_and_key(rep_sym)[1].exists()


@pytest.mark.parametrize(
    "bad_url",
    [
        "http://github.com/example/robot",
        "ssh://git@github.com/example/robot.git",
        "git://github.com/example/robot.git",
        "file:///tmp/local_repo",
        "ext::sh -c touch /tmp/pwn",
        "-u/tmp/upload-pack",
    ],
)
def test_unsafe_remote_protocols_and_option_injection_rejected(
    tmp_path: Path, bad_url: str
) -> None:
    cache = ModelCache(tmp_path / "strict_urls", allow_local_remotes=False)
    with pytest.raises(RobotDiffError, match="URL|https"):
        cache._validate_remote_url(bad_url)


def test_strict_storage_limit_fails_safely_unless_bounded_fs_or_stream(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    repo = tmp_path / "src"
    rev = _init_local_git_repo(repo, {"arm.urdf": "<robot name='arm'/>\n"})
    entry, rep = _make_git_entry(
        model_id="arm", repo_path=repo, rev=rev, entry_point="arm.urdf"
    )
    cache = ModelCache(
        tmp_path / "cache",
        max_cache_mb=2,
        max_model_mb=2,
        allow_local_remotes=True,
        strict_storage_limit=True,
    )
    # Normal unbounded host filesystem exceeds 2 MiB -> must fail safely when strict=True
    with pytest.raises(RobotDiffError, match="Hard aggregate storage enforcement unavailable"):
        cache.fetch(entry, rep)

    # Simulated bounded tmpfs mount matching budget -> strict=True succeeds
    monkeypatch.setattr(
        "robotdiff.zoo.cache.shutil.disk_usage",
        lambda _p: shutil._ntuple_diskusage(2 * 1024 * 1024, 512, 2 * 1024 * 1024),
    )
    cache_ok = ModelCache(
        tmp_path / "bounded_cache",
        staging_dir=tmp_path / "bounded_tmpfs",
        max_cache_mb=2,
        max_model_mb=2,
        min_free_mb=1,
        allow_local_remotes=True,
        strict_storage_limit=True,
    )
    cached = cache_ok.fetch(entry, rep)
    assert cached.entry_path.is_file()
    assert cache_ok.last_fetch_stats["enforcement_mechanism"] == "statvfs_bounded_fs"


def test_forged_zip_bomb_and_streamed_tar_gz_security(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # Both normal and forged-header zip bombs must be blocked synchronously
    forged_zip = tmp_path / "forged.zip"
    payload = b"A" * (512 * 1024)
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        zf.writestr("arm.urdf", payload)
    forged_zip.write_bytes(buf.getvalue())
    with pytest.raises(RobotDiffError, match="exceeds max_model_bytes"):
        _safe_extract_zip(forged_zip, tmp_path / "out_zip", max_bytes=128 * 1024)

    orig_infolist = zipfile.ZipFile.infolist

    def _forged_infolist(self: zipfile.ZipFile) -> list[zipfile.ZipInfo]:
        infos = orig_infolist(self)
        for info in infos:
            info.file_size = 10
        return infos

    monkeypatch.setattr(zipfile.ZipFile, "infolist", _forged_infolist)
    with pytest.raises(RobotDiffError, match="Corrupt or forged zip|exceeds max_model_bytes"):
        _safe_extract_zip(forged_zip, tmp_path / "out_zip_forged", max_bytes=128 * 1024)
    monkeypatch.undo()

    # Tar symlink/hardlink rejection
    bad_tar = tmp_path / "bad.tar.gz"
    with tarfile.open(bad_tar, "w:gz") as tf:
        info = tarfile.TarInfo("pkg/sym")
        info.type = tarfile.SYMTYPE
        info.linkname = "/etc/passwd"
        tf.addfile(info)
    with pytest.raises(RobotDiffError, match="Symlink or hardlink"):
        _safe_extract_tar_gz(bad_tar, tmp_path / "out_tar_bad", max_bytes=1024 * 1024)

    # Mocked streamed GitHub tar.gz fetch (zero temp tar archive stored on disk)
    urdf_bytes = Path("examples/six_dof_arm/v1.urdf").read_bytes()
    good_tar_bytes = io.BytesIO()
    with tarfile.open(fileobj=good_tar_bytes, mode="w:gz") as tf:
        tinfo = tarfile.TarInfo("demo_repo-rev/urdf/v1.urdf")
        tinfo.size = len(urdf_bytes)
        tf.addfile(tinfo, io.BytesIO(urdf_bytes))
    raw_tgz = good_tar_bytes.getvalue()

    class _StreamResp(io.BytesIO):
        headers = {"Content-Length": str(len(raw_tgz))}

    monkeypatch.setattr(
        "robotdiff.zoo.cache.urllib.request.urlopen",
        lambda _req, timeout: _StreamResp(raw_tgz),
    )
    rev = "b" * 40
    rep = ModelRepresentation(
        id="stream_bot@urdf",
        format="urdf",
        source_ecosystem="manufacturer_repo",
        source_type="git",
        repository="https://github.com/example/demo_repo",
        revision=rev,
        entry_point="urdf/v1.urdf",
        asset_dirs=["urdf"],
        dependencies=DependencySpec(),
        license="MIT",
        asset_license="MIT",
        redistribution_allowed=True,
    )
    entry = ZooModelEntry(
        id="stream_bot",
        name="stream_bot",
        manufacturer="TestLab",
        category="manipulator",
        dof=6,
        variants=[],
        primary_format="urdf",
        representations=[rep],
    )
    cache = ModelCache(
        tmp_path / "stream_cache",
        max_cache_mb=2,
        max_model_mb=2,
        strict_storage_limit=True,
        prefer_streamed_archive=True,
    )
    cached = cache.fetch(entry, rep)
    assert cached.entry_path.is_file()
    assert cache.last_fetch_stats["enforcement_mechanism"] == "streamed_tar_gz_byte_counter"
    assert not any((tmp_path / "stream_cache/.staging").rglob("*"))

    # Forged tar inflation exceeds max_bytes synchronously
    with pytest.raises(RobotDiffError, match="exceeds max_model_bytes"):
        _safe_extract_tar_gz(
            io.BytesIO(raw_tgz), tmp_path / "out_tar_small", max_bytes=100, strip_top_dir=True
        )


def test_disk_exhaustion_corrupt_cleanup_lru_reserve_and_concurrent_fetches(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    repo = tmp_path / "ok_repo"
    urdf = Path("examples/six_dof_arm/v1.urdf").read_text(encoding="utf-8")
    rev = _init_local_git_repo(repo, {"a.urdf": urdf})
    entry_bad_sha, rep_bad_sha = _make_git_entry(
        model_id="bad_sha",
        repo_path=repo,
        rev=rev,
        entry_point="a.urdf",
        entry_sha256="f" * 64,
    )

    # Corrupt SHA on download removes slot and temp dirs
    cache = ModelCache(tmp_path / "sha_cache", allow_local_remotes=True)
    with pytest.raises(RobotDiffError, match="SHA-256 mismatch"):
        cache.fetch(entry_bad_sha, rep_bad_sha)
    assert not cache._slot_dir_and_key(rep_bad_sha)[1].exists()
    assert cache.status()["slot_count"] == 0

    # Disk exhaustion preflight blocks fetch before touching disk
    monkeypatch.setattr(
        "robotdiff.zoo.cache.shutil.disk_usage",
        lambda _p: shutil._ntuple_diskusage(1024 * 1024 * 1024, 1024, 1024),
    )
    entry_ok, rep_ok = _make_git_entry(
        model_id="low_disk", repo_path=repo, rev=rev, entry_point="a.urdf"
    )
    cache_low = ModelCache(tmp_path / "low_disk", min_free_mb=64, allow_local_remotes=True)
    with pytest.raises(RobotDiffError, match="Insufficient disk space"):
        cache_low.fetch(entry_ok, rep_ok)

    # Restore real disk_usage for concurrency & LRU tests
    monkeypatch.undo()
    pad = "<!-- " + ("z" * (450 * 1024)) + " -->\n"
    r1 = tmp_path / "r1"
    r2 = tmp_path / "r2"
    r3 = tmp_path / "r3"
    rev1 = _init_local_git_repo(r1, {"m.urdf": urdf + pad})
    rev2 = _init_local_git_repo(r2, {"m.urdf": urdf + pad})
    rev3 = _init_local_git_repo(r3, {"m.urdf": urdf + "<!-- " + ("q" * (1200 * 1024)) + " -->\n"})

    lru = ModelCache(
        tmp_path / "concurrent_lru",
        max_cache_mb=2,
        max_model_mb=250,
        allow_local_remotes=True,
    )
    e1, rep1 = _make_git_entry(model_id="m1", repo_path=r1, rev=rev1, entry_point="m.urdf")
    e2, rep2 = _make_git_entry(model_id="m2", repo_path=r2, rev=rev2, entry_point="m.urdf")
    e3, rep3 = _make_git_entry(model_id="m3", repo_path=r3, rev=rev3, entry_point="m.urdf")

    with ThreadPoolExecutor(max_workers=2) as pool:
        f1 = pool.submit(lru.fetch, e1, rep1)
        f2 = pool.submit(lru.fetch, e2, rep2)
        c1 = f1.result()
        c2 = f2.result()
    assert c1.entry_path.is_file() and c2.entry_path.is_file()
    assert lru.status()["slot_count"] == 2
    assert lru.status()["total_bytes"] <= 2 * 1024 * 1024

    # Touch m2 so m1 is unambiguously oldest, then fetch m3 (~1.2 MiB): evicts only m1
    time.sleep(0.02)
    lru.fetch(e2, rep2)
    lru.fetch(e3, rep3)
    st = lru.status()
    assert st["total_bytes"] <= 2 * 1024 * 1024
    assert lru.last_fetch_stats["peak_staging_bytes"] > 0
    cached_ids = {mid for slot in st["slots"] for mid in slot["model_ids"]}
    assert "m3" in cached_ids
    assert "m2" in cached_ids
    assert "m1" not in cached_ids
    assert len(gzip.compress(b"X" * (256 * 1024))) < 2048


def test_restricted_license_blocks_auto_download_unless_explicitly_accepted(tmp_path: Path) -> None:
    repo = tmp_path / "restricted_repo"
    urdf = '<robot name="ur"><link name="base_link"/></robot>\n'
    rev = _init_local_git_repo(repo, {"arm.urdf": urdf})
    entry, rep = _make_git_entry(
        model_id="restricted_arm", repo_path=repo, rev=rev, entry_point="arm.urdf"
    )
    rep.license = "Universal Robots A/S Graphical Documentation T&Cs"
    rep.asset_license = "Universal Robots A/S Graphical Documentation T&Cs"
    rep.redistribution_allowed = False
    rep.auto_download_allowed = False
    rep.download_restriction = "Manufacturer Graphical T&Cs prohibit unrestricted auto-download"

    blocked_cache = ModelCache(tmp_path / "blocked_cache", allow_local_remotes=True)
    with pytest.raises(RobotDiffError, match="Automatic download blocked"):
        blocked_cache.fetch(entry, rep)

    opt_in_cache = ModelCache(
        tmp_path / "opt_in_cache",
        allow_local_remotes=True,
        allow_restricted_downloads=True,
    )
    fetched = opt_in_cache.fetch(entry, rep)
    assert fetched.entry_path.is_file()
    assert rep.redistribution_allowed is False


def test_prune_accounts_for_index_metadata_overhead(tmp_path: Path) -> None:
    """LRU eviction at a tight boundary accounts for index.json/root metadata overhead."""
    tiny_urdf = '<robot name="r"><link name="base_link"/></robot>\n'
    repo_a = tmp_path / "upstream_a"
    rev_a = _init_local_git_repo(
        repo_a,
        {
            "pkg_a/urdf/arm.urdf": tiny_urdf,
            "pkg_a/urdf/pad_a.txt": "x" * 950_000,
        },
    )
    entry_a, rep_a = _make_git_entry(
        model_id="boundary_a",
        repo_path=repo_a,
        rev=rev_a,
        entry_point="pkg_a/urdf/arm.urdf",
    )

    cache = ModelCache(tmp_path / "cache", max_cache_mb=1, allow_local_remotes=True)
    fetched_a = cache.fetch(entry_a, rep_a)
    assert fetched_a.entry_path.is_file()
    slot_a_bytes = sum(
        p.lstat().st_size for p in fetched_a.checkout_root.rglob("*") if p.is_file()
    )

    # Size pad_b so (slot_a + slot_b) stays ~100-300 B under 1 MiB while index.json (~850 B)
    # pushes total cache root over 1 MiB, requiring eviction on boundary_b fetch.
    overhead_probe_len = 1_048_576 - slot_a_bytes - 30_700
    assert overhead_probe_len > 1_000

    repo_b = tmp_path / "upstream_b"
    rev_b = _init_local_git_repo(
        repo_b,
        {
            "pkg_b/urdf/arm.urdf": tiny_urdf,
            "pkg_b/urdf/pad_b.txt": "y" * overhead_probe_len,
        },
    )
    entry_b, rep_b = _make_git_entry(
        model_id="boundary_b",
        repo_path=repo_b,
        rev=rev_b,
        entry_point="pkg_b/urdf/arm.urdf",
    )

    # Fetching boundary_b must evict boundary_a instead of raising a false cache-budget error.
    fetched_b = cache.fetch(entry_b, rep_b)
    assert fetched_b.entry_path.is_file()
    assert not fetched_a.entry_path.exists()
    root_bytes = sum(p.lstat().st_size for p in cache.root.rglob("*") if p.is_file())
    assert root_bytes <= cache.max_cache_bytes


def test_repo_slug_compaction_and_rlimit_fsize_translation(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Long local repository paths stay bounded under Windows MAX_PATH, and fast
    kernel RLIMIT_FSIZE git fetch aborts map cleanly to budget errors on POSIX."""
    from robotdiff.zoo.cache import _repo_slug

    assert _repo_slug("https://github.com/frankaemika/franka_description") == (
        "frankaemika_franka_description"
    )
    long_win = (
        "C:/Users/runneradmin/AppData/Local/Temp/pytest-of-runneradmin/"
        "pytest-0/test_disk_exhaustion_corrupt_cleanup/r2"
    )
    compacted = _repo_slug(long_win)
    assert len(compacted) <= 48
    assert compacted != _repo_slug(long_win + "_other")

    if os.name == "posix":
        class _FakeProc:
            returncode = 128

            def communicate(self, timeout: float | None = None) -> tuple[str, str]:
                return (
                    "",
                    "warning: filtering not recognized by server, ignoring\n"
                    "fatal: fetch-pack: invalid index-pack output\n",
                )

            def kill(self) -> None:
                pass

        cache = ModelCache(tmp_path / "rlimit_cache", max_cache_mb=1, max_model_mb=250)
        monkeypatch.setattr("robotdiff.zoo.cache.subprocess.Popen", lambda *a, **kw: _FakeProc())
        with pytest.raises(RobotDiffError, match="cache budget"):
            cache._run_git(tmp_path, "fetch", "--depth", "1", fsize_limit_bytes=1_048_576)

