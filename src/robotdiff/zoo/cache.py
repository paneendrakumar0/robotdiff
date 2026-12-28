"""Persistent local caching, on-demand retrieval, integrity, and dependency isolation."""

from __future__ import annotations

import hashlib
import json
import os
import re
import shutil
import stat
import subprocess
import sys
import tempfile
import time
import urllib.parse
import urllib.request
import zipfile
from collections.abc import Callable, Iterator, Mapping
from contextlib import contextmanager
from dataclasses import dataclass, field
from pathlib import Path, PurePosixPath
from typing import Any

from robotdiff.exceptions import RobotDiffError
from robotdiff.models import RobotModel
from robotdiff.parsers.loader import load_robot
from robotdiff.zoo.schema import ModelRepresentation, ZooModelEntry, validate_safe_relative_path

_GIT_SHA_RE = re.compile(r"^[0-9a-f]{40}$")
_SAFE_SEGMENT_RE = re.compile(r"[^A-Za-z0-9._-]+")
_DEFAULT_MAX_CACHE_MB = 4096
_DEFAULT_MAX_MODEL_MB = 250
_DEFAULT_TIMEOUT_SECONDS = 180


def _positive_env_int(name: str, default: int) -> int:
    raw = os.environ.get(name, "").strip()
    if not raw:
        return default
    try:
        val = int(raw)
    except ValueError as exc:
        raise RobotDiffError(
            f"Environment variable {name} must be an integer, got {raw!r}"
        ) from exc
    if val < 0:
        raise RobotDiffError(f"Environment variable {name} must be non-negative, got {val}")
    return val


def get_cache_dir(cache_dir: str | Path | None = None) -> Path:
    """Resolve the persistent Model Zoo cache directory across Linux, macOS, and Windows."""
    if cache_dir is not None:
        return Path(cache_dir).expanduser()
    env_dir = os.environ.get("ROBOTDIFF_CACHE_DIR", "").strip()
    if env_dir:
        return Path(env_dir).expanduser()
    if os.name == "nt":
        base = Path(os.environ.get("LOCALAPPDATA") or (Path.home() / "AppData" / "Local"))
        return base / "robotdiff" / "models"
    if sys.platform == "darwin":
        return Path.home() / "Library" / "Caches" / "robotdiff" / "models"
    xdg = os.environ.get("XDG_CACHE_HOME", "").strip()
    base = Path(xdg) if xdg else (Path.home() / ".cache")
    return base / "robotdiff" / "models"


def sha256_file(path: Path) -> tuple[str, int]:
    """Compute SHA-256 hex digest and byte length of a local file."""
    digest = hashlib.sha256()
    total = 0
    with path.open("rb") as handle:
        while chunk := handle.read(65536):
            digest.update(chunk)
            total += len(chunk)
    return digest.hexdigest(), total


def _dir_size_bytes(path: Path) -> int:
    if not path.exists():
        return 0
    if path.is_file():
        return path.stat().st_size
    total = 0
    for root, _, filenames in os.walk(path):
        root_path = Path(root)
        for name in filenames:
            fp = root_path / name
            try:
                if not fp.is_symlink():
                    total += fp.stat().st_size
            except FileNotFoundError:
                # A monitored Git subprocess may replace pack files mid-scan.
                continue
    return total


def _remove_readonly(func: Any, path: str, _exc_info: Any) -> None:
    """Allow explicit cache cleanup to remove Git's read-only Windows files."""
    os.chmod(path, stat.S_IRWXU)
    func(path)


def _repo_slug(repo_url: str) -> str:
    cleaned = (
        repo_url.strip()
        .removeprefix("https://github.com/")
        .removeprefix("https://")
        .removesuffix(".git")
        .strip("/")
    )
    return _SAFE_SEGMENT_RE.sub("_", cleaned) or "repo"


def _sparse_patterns(rep: ModelRepresentation) -> list[str]:
    patterns: set[str] = {"/LICENSE*", "/COPYING*", "/package.xml"}
    rel_entry = validate_safe_relative_path(rep.entry_point, field_name="entry_point")
    entry_posix = PurePosixPath(rel_entry)
    if str(entry_posix.parent) == ".":
        patterns.add(f"/{rel_entry}")
    else:
        patterns.add(f"/{entry_posix.parent.as_posix()}/")

    for raw_dir in rep.asset_dirs:
        rel_dir = validate_safe_relative_path(raw_dir, field_name="asset_dir")
        patterns.add("/*" if rel_dir == "." else f"/{rel_dir}/")

    for target in rep.dependencies.package_map.values():
        rel_target = validate_safe_relative_path(target, field_name="package_map target")
        if rel_target != ".":
            patterns.add(f"/{rel_target}/")

    return sorted(patterns)


def _resolve_package_map(checkout_root: Path, rep: ModelRepresentation) -> dict[str, Path]:
    root_res = checkout_root.resolve()
    resolved_map: dict[str, Path] = {}
    for pkg_name, rel in rep.dependencies.package_map.items():
        safe = validate_safe_relative_path(rel, field_name="package_map target")
        candidate = (root_res / safe).resolve()
        try:
            candidate.relative_to(root_res)
        except ValueError as exc:
            raise RobotDiffError(f"Package map target escapes cache root: '{rel}'") from exc
        if candidate.is_dir():
            resolved_map[pkg_name] = candidate
    return resolved_map


def _discover_package_roots(checkout_root: Path, rep: ModelRepresentation) -> list[Path]:
    roots: list[Path] = []
    seen: set[Path] = set()

    def _add(p: Path) -> None:
        resolved = p.resolve()
        if resolved not in seen and resolved.is_dir():
            seen.add(resolved)
            roots.append(resolved)

    root_res = checkout_root.resolve()
    for candidate in _resolve_package_map(root_res, rep).values():
        _add(candidate)

    _add(root_res)
    for cur_root, dirs, filenames in os.walk(root_res):
        cur_path = Path(cur_root)
        dirs[:] = [d for d in dirs if d != ".git" and not (cur_path / d).is_symlink()]
        if "package.xml" in filenames or "model.config" in filenames:
            _add(cur_path)

    return roots


@dataclass(slots=True)
class CachedModel:
    """Verified local handle to a fetched Model Zoo representation."""

    model_id: str
    representation_id: str
    format: str
    checkout_root: Path
    entry_path: Path
    entry_sha256: str
    verified_bytes: int
    archive_sha256: str | None = None
    xacro_args: dict[str, str] = field(default_factory=dict)
    package_roots: list[Path] = field(default_factory=list)
    package_map: dict[str, Path] = field(default_factory=dict)
    redistribution_allowed: bool = False
    license_blocker: str | None = None


@contextmanager
def scoped_model_environment(cached: CachedModel) -> Iterator[None]:
    """Temporarily expose isolated package/model search roots without touching host ROS setup."""
    if not cached.package_roots and not cached.package_map:
        yield
        return

    joined = os.pathsep.join(str(p) for p in cached.package_roots)
    env_keys = ("ROS_PACKAGE_PATH", "GAZEBO_MODEL_PATH", "GZ_SIM_RESOURCE_PATH")
    previous = {k: os.environ.get(k) for k in (*env_keys, "ROBOTDIFF_PACKAGE_MAP")}
    try:
        if joined:
            for key in env_keys:
                cur = previous[key]
                os.environ[key] = f"{joined}{os.pathsep}{cur}" if cur else joined
        if cached.package_map:
            merged_map: dict[str, str] = {}
            prev_raw = (previous.get("ROBOTDIFF_PACKAGE_MAP") or "").strip()
            if prev_raw:
                try:
                    loaded = json.loads(prev_raw)
                    if isinstance(loaded, dict):
                        merged_map.update({str(k): str(v) for k, v in loaded.items()})
                except ValueError:
                    pass
            merged_map.update({k: str(v) for k, v in cached.package_map.items()})
            os.environ["ROBOTDIFF_PACKAGE_MAP"] = json.dumps(merged_map)
        yield
    finally:
        for key, old_val in previous.items():
            if old_val is None:
                os.environ.pop(key, None)
            else:
                os.environ[key] = old_val


def load_cached_robot(
    cached: CachedModel,
    *,
    use_xacro_cli: bool = True,
    extra_xacro_args: Mapping[str, str] | None = None,
) -> RobotModel:
    """Load a cached Model Zoo representation with isolated package and Xacro resolution."""
    merged_args = dict(cached.xacro_args)
    if extra_xacro_args:
        merged_args.update(extra_xacro_args)
    with scoped_model_environment(cached):
        return load_robot(
            cached.entry_path,
            use_xacro_cli=use_xacro_cli,
            xacro_args=merged_args or None,
        )


class ModelCache:
    """On-demand downloader and persistent cache manager for RobotDiff Model Zoo."""

    def __init__(
        self,
        cache_dir: str | Path | None = None,
        *,
        max_cache_mb: int | None = None,
        max_model_mb: int | None = None,
        timeout_seconds: int = _DEFAULT_TIMEOUT_SECONDS,
        allow_local_remotes: bool = False,
    ) -> None:
        self.root = get_cache_dir(cache_dir)
        self.max_cache_bytes = (
            max_cache_mb
            if max_cache_mb is not None
            else _positive_env_int("ROBOTDIFF_MAX_CACHE_MB", _DEFAULT_MAX_CACHE_MB)
        ) * 1024 * 1024
        self.max_model_bytes = (
            max_model_mb
            if max_model_mb is not None
            else _positive_env_int("ROBOTDIFF_MAX_MODEL_MB", _DEFAULT_MAX_MODEL_MB)
        ) * 1024 * 1024
        self.timeout_seconds = timeout_seconds
        self.allow_local_remotes = allow_local_remotes
        self.index_path = self.root / "index.json"

    def _ensure_layout(self) -> None:
        self.root.mkdir(parents=True, exist_ok=True)
        (self.root / "sources").mkdir(exist_ok=True)
        (self.root / "fuel").mkdir(exist_ok=True)

    @contextmanager
    def _transaction_lock(self) -> Iterator[None]:
        """Serialize cache mutation across processes, including Windows workers."""
        self._ensure_layout()
        handle = (self.root / ".transaction.lock").open("a+b")
        try:
            handle.seek(0)
            handle.write(b"\0")
            handle.flush()
            deadline = time.monotonic() + self.timeout_seconds
            while True:
                try:
                    if os.name == "nt":
                        import msvcrt

                        handle.seek(0)
                        msvcrt.locking(handle.fileno(), msvcrt.LK_NBLCK, 1)
                    else:
                        import fcntl

                        fcntl.flock(handle.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
                    break
                except (BlockingIOError, OSError) as exc:
                    if time.monotonic() >= deadline:
                        raise RobotDiffError(
                            f"Timed out waiting for cache lock at '{self.root}'"
                        ) from exc
                    time.sleep(0.05)
            try:
                yield
            finally:
                if os.name == "nt":
                    handle.seek(0)
                    msvcrt.locking(handle.fileno(), msvcrt.LK_UNLCK, 1)
                else:
                    fcntl.flock(handle.fileno(), fcntl.LOCK_UN)
        finally:
            handle.close()

    def _cleanup_interrupted_downloads(self) -> None:
        for parent in (self.root / "sources", self.root / "fuel"):
            for path in parent.rglob(".tmp-*"):
                if path.is_dir():
                    shutil.rmtree(path, onerror=_remove_readonly)

    def _load_index(self) -> dict[str, dict[str, Any]]:
        if not self.index_path.is_file():
            return {}
        try:
            data = json.loads(self.index_path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            return {}
        return dict(data) if isinstance(data, dict) else {}

    def _save_index(self, index: Mapping[str, dict[str, Any]]) -> None:
        self._ensure_layout()
        tmp = self.index_path.with_suffix(".tmp")
        tmp.write_text(json.dumps(index, indent=2, sort_keys=True) + "\n", encoding="utf-8")
        tmp.replace(self.index_path)

    def _slot_dir_and_key(self, rep: ModelRepresentation) -> tuple[str, Path]:
        if rep.source_type == "fuel":
            owner, name = _parse_fuel_owner_model(rep.repository)
            ver = re.sub(r"[^A-Za-z0-9._-]+", "_", rep.revision.strip()) or "tip"
            key = f"fuel:{owner}/{name}:{ver}"
            slug = _SAFE_SEGMENT_RE.sub("_", name) or "model"
            return key, (self.root / "fuel" / _SAFE_SEGMENT_RE.sub("_", owner) / slug / f"v{ver}")
        slug = _repo_slug(rep.repository)
        rev_short = rep.revision[:12]
        key = f"git:{slug}:{rep.revision}"
        return key, (self.root / "sources" / f"{slug}-{rev_short}")

    def _validate_remote_url(self, url: str) -> None:
        if self.allow_local_remotes and (
            url.startswith("file://") or Path(url).exists()
        ):
            return
        parsed = urllib.parse.urlparse(url)
        if parsed.scheme != "https" or not parsed.netloc:
            raise RobotDiffError(f"Unsupported or insecure source URL '{url}'; expected https://")

    def _resolve_entry_within_root(self, root: Path, entry_point: str) -> Path:
        rel_entry = validate_safe_relative_path(entry_point, field_name="entry_point")
        root_res = root.resolve()
        candidate = (root_res / rel_entry).resolve()
        try:
            candidate.relative_to(root_res)
        except ValueError as exc:
            raise RobotDiffError(f"Entry point '{entry_point}' escapes cache directory") from exc
        if candidate.is_symlink():
            raise RobotDiffError(f"Symlink entry point '{entry_point}' is disallowed")
        return candidate

    def fetch(
        self,
        entry: ZooModelEntry,
        rep: ModelRepresentation,
        *,
        offline: bool = False,
        verify_integrity: bool = True,
        force: bool = False,
    ) -> CachedModel:
        """Retrieve (or reuse cached) files for a ModelRepresentation and verify integrity."""
        with self._transaction_lock():
            if not offline:
                self._cleanup_interrupted_downloads()
            return self._fetch_impl(
                entry, rep, offline=offline, verify_integrity=verify_integrity, force=force
            )

    def _fetch_impl(
        self,
        entry: ZooModelEntry,
        rep: ModelRepresentation,
        *,
        offline: bool,
        verify_integrity: bool,
        force: bool,
    ) -> CachedModel:
        offline_mode = offline or (os.environ.get("ROBOTDIFF_OFFLINE", "").strip() == "1")
        slot_key, slot_root = self._slot_dir_and_key(rep)
        archive_sha256: str | None = None

        if offline_mode:
            if not slot_root.is_dir():
                raise RobotDiffError(
                    f"Model '{entry.id}' ({rep.id}) is not cached for offline use at "
                    f"'{slot_root}'. Run `robotdiff models fetch {entry.id}` first."
                )
            entry_path = self._resolve_entry_within_root(slot_root, rep.entry_point)
            if not entry_path.is_file():
                raise RobotDiffError(
                    f"Cached entry point missing for '{rep.id}' in offline mode: '{entry_path}'"
                )
        else:
            self._ensure_layout()
            self._validate_remote_url(rep.repository)
            if force and slot_root.exists():
                shutil.rmtree(slot_root, ignore_errors=True)
            if self.max_cache_bytes > 0:
                reserve = min(self.max_model_bytes * 2, self.max_cache_bytes)
                self._prune_unlocked(
                    max_bytes=self.max_cache_bytes - reserve, preserve_keys={slot_key}
                )
            if rep.source_type == "git":
                self._fetch_git(rep, slot_root)
            elif rep.source_type == "fuel":
                archive_sha256 = self._fetch_fuel(rep, slot_root)
            elif rep.source_type == "http":
                self._fetch_http_file(rep, slot_root)
            else:
                raise RobotDiffError(f"Unsupported source_type '{rep.source_type}' for '{rep.id}'")
            if self.max_cache_bytes > 0 and _dir_size_bytes(self.root) > self.max_cache_bytes:
                shutil.rmtree(slot_root, onerror=_remove_readonly)
                raise RobotDiffError(
                    f"Model '{rep.id}' exceeds cache budget of {self.max_cache_bytes} bytes"
                )

        entry_path = self._resolve_entry_within_root(slot_root, rep.entry_point)
        if not entry_path.is_file():
            raise RobotDiffError(
                f"Expected model entry point '{rep.entry_point}' missing inside '{slot_root}'"
            )

        entry_sha256, verified_bytes = sha256_file(entry_path)
        if verify_integrity and rep.integrity is not None:
            expected_entry = rep.integrity.entry_sha256
            if expected_entry is not None and entry_sha256 != expected_entry:
                raise RobotDiffError(
                    f"SHA-256 mismatch for '{rep.id}': expected {expected_entry}, "
                    f"measured {entry_sha256}"
                )
            expected_arch = rep.integrity.archive_sha256
            if archive_sha256 is not None and expected_arch is not None and (
                archive_sha256 != expected_arch
            ):
                raise RobotDiffError(
                    f"Archive SHA-256 mismatch for '{rep.id}': expected {expected_arch}, "
                    f"measured {archive_sha256}"
                )

        if not offline_mode:
            self._record_slot_metadata_unlocked(
                slot_key=slot_key,
                slot_root=slot_root,
                entry=entry,
                rep=rep,
                entry_sha256=entry_sha256,
                archive_sha256=archive_sha256,
            )
            if self.max_cache_bytes > 0 and _dir_size_bytes(self.root) > self.max_cache_bytes:
                shutil.rmtree(slot_root, onerror=_remove_readonly)
                index = self._load_index()
                index.pop(slot_key, None)
                self._save_index(index)
                raise RobotDiffError(
                    f"Model '{rep.id}' exceeds cache budget of {self.max_cache_bytes} bytes"
                )

        checkout_root = slot_root.resolve()
        xacro_args = {
            k: v.replace("{repo_root}", str(checkout_root))
            for k, v in rep.dependencies.xacro_args.items()
        }
        pkg_roots = _discover_package_roots(checkout_root, rep)
        pkg_map = _resolve_package_map(checkout_root, rep)
        return CachedModel(
            model_id=entry.id,
            representation_id=rep.id,
            format=rep.format,
            checkout_root=checkout_root,
            entry_path=entry_path,
            entry_sha256=entry_sha256,
            verified_bytes=verified_bytes,
            archive_sha256=archive_sha256,
            xacro_args=xacro_args,
            package_roots=pkg_roots,
            package_map=pkg_map,
            redistribution_allowed=rep.redistribution_allowed,
            license_blocker=rep.license_blocker,
        )

    def _run_git(self, cwd: Path, *args: str) -> str:
        proc = subprocess.Popen(
            ["git", "-C", str(cwd), *args],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        )
        deadline = time.monotonic() + self.timeout_seconds
        while True:
            try:
                stdout, stderr = proc.communicate(timeout=0.05)
                break
            except subprocess.TimeoutExpired as exc:
                if self.max_cache_bytes > 0 and _dir_size_bytes(self.root) > self.max_cache_bytes:
                    proc.kill()
                    proc.communicate()
                    raise RobotDiffError(
                        f"Git checkout exceeded cache budget of {self.max_cache_bytes} bytes"
                    ) from exc
                if time.monotonic() >= deadline:
                    proc.kill()
                    proc.communicate()
                    raise RobotDiffError(
                        f"Git operation timed out after {self.timeout_seconds}s"
                    ) from exc
        if proc.returncode != 0:
            raise RobotDiffError(f"git {' '.join(args[:2])} failed: {stderr[-500:].strip()}")
        return stdout.strip()

    def _check_write_budget(self, incoming_bytes: int) -> None:
        if self.max_cache_bytes > 0 and (
            _dir_size_bytes(self.root) + incoming_bytes > self.max_cache_bytes
        ):
            raise RobotDiffError(
                f"Download or extraction exceeds cache budget of {self.max_cache_bytes} bytes"
            )

    def _fetch_git(self, rep: ModelRepresentation, slot_root: Path) -> None:
        if not self.allow_local_remotes and not _GIT_SHA_RE.match(rep.revision):
            raise RobotDiffError(f"Git revision must be a pinned 40-char SHA, got {rep.revision!r}")
        patterns = _sparse_patterns(rep)

        if slot_root.is_dir() and (slot_root / ".git").exists():
            head = self._run_git(slot_root, "rev-parse", "HEAD")
            if head != rep.revision:
                raise RobotDiffError(
                    f"Cached checkout '{slot_root}' HEAD {head} != expected {rep.revision}"
                )
            existing_raw = self._run_git(slot_root, "sparse-checkout", "list")
            existing = {line.strip() for line in existing_raw.splitlines() if line.strip()}
            missing = [p for p in patterns if p not in existing]
            entry_candidate = slot_root / rep.entry_point
            if missing or not entry_candidate.is_file():
                if missing:
                    self._run_git(slot_root, "sparse-checkout", "add", *missing)
                self._run_git(slot_root, "checkout", "--detach", rep.revision)
            return

        slot_root.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=slot_root.parent, prefix=".tmp-git-") as tmp:
            worktree = Path(tmp)
            self._run_git(worktree, "init", "-q")
            self._run_git(worktree, "remote", "add", "origin", rep.repository)
            self._run_git(
                worktree, "fetch", "--depth", "1", "--filter=blob:none", "origin", rep.revision
            )
            self._run_git(worktree, "sparse-checkout", "init", "--no-cone")
            self._run_git(worktree, "sparse-checkout", "set", "--no-cone", *patterns)
            self._run_git(worktree, "checkout", "--detach", "FETCH_HEAD")
            head = self._run_git(worktree, "rev-parse", "HEAD")
            if _GIT_SHA_RE.match(rep.revision) and head != rep.revision:
                raise RobotDiffError(f"Checked-out commit {head} != pinned {rep.revision}")
            if slot_root.exists():
                shutil.rmtree(slot_root, ignore_errors=True)
            worktree.replace(slot_root)

    def _fetch_fuel(self, rep: ModelRepresentation, slot_root: Path) -> str | None:
        if slot_root.is_dir() and (slot_root / rep.entry_point).is_file():
            return None
        owner, model_name = _parse_fuel_owner_model(rep.repository)
        enc_owner = urllib.parse.quote(owner)
        enc_name = urllib.parse.quote(model_name)
        ver = urllib.parse.quote(rep.revision.strip() or "tip")
        zip_url = f"https://fuel.gazebosim.org/1.0/{enc_owner}/models/{enc_name}/{ver}/{enc_name}.zip"

        slot_root.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=slot_root.parent, prefix=".tmp-fuel-") as tmp:
            tmp_dir = Path(tmp)
            zip_path = tmp_dir / "model.zip"
            archive_sha256 = self._download_bounded(zip_url, zip_path)
            extract_dir = tmp_dir / "extracted"
            extract_dir.mkdir()
            _safe_extract_zip(
                zip_path,
                extract_dir,
                max_bytes=self.max_model_bytes,
                before_write=self._check_write_budget,
            )
            source_dir = extract_dir
            if not (source_dir / rep.entry_point).is_file():
                children = [p for p in source_dir.iterdir() if p.is_dir()]
                if len(children) == 1 and (children[0] / rep.entry_point).is_file():
                    source_dir = children[0]
            if slot_root.exists():
                shutil.rmtree(slot_root, ignore_errors=True)
            source_dir.replace(slot_root)
            return archive_sha256

    def _fetch_http_file(self, rep: ModelRepresentation, slot_root: Path) -> None:
        dest = self._resolve_entry_within_root(slot_root, rep.entry_point)
        if dest.is_file():
            return
        slot_root.mkdir(parents=True, exist_ok=True)
        dest.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=slot_root, prefix=".tmp-http-") as tmp:
            tmp_file = Path(tmp) / dest.name
            self._download_bounded(rep.repository, tmp_file)
            tmp_file.replace(dest)

    def _download_bounded(self, url: str, dest: Path) -> str:
        self._validate_remote_url(url)
        req = urllib.request.Request(url, headers={"User-Agent": "robotdiff-model-cache"})
        digest = hashlib.sha256()
        total = 0
        try:
            with urllib.request.urlopen(req, timeout=self.timeout_seconds) as resp:
                content_len = resp.headers.get("Content-Length")
                if content_len and int(content_len) > self.max_model_bytes:
                    raise RobotDiffError(
                        f"Remote asset '{url}' exceeds max_model_bytes ({self.max_model_bytes})"
                    )
                with dest.open("wb") as handle:
                    while chunk := resp.read(65536):
                        total += len(chunk)
                        if total > self.max_model_bytes:
                            raise RobotDiffError(
                                f"Download from '{url}' exceeded size limit {self.max_model_bytes}"
                            )
                        self._check_write_budget(len(chunk))
                        digest.update(chunk)
                        handle.write(chunk)
        except OSError as exc:
            dest.unlink(missing_ok=True)
            raise RobotDiffError(f"Download failed for '{url}': {exc}") from exc
        except BaseException:
            dest.unlink(missing_ok=True)
            raise
        return digest.hexdigest()

    def _record_slot_metadata(
        self, **kwargs: Any
    ) -> None:
        with self._transaction_lock():
            self._record_slot_metadata_unlocked(**kwargs)

    def _record_slot_metadata_unlocked(
        self,
        *,
        slot_key: str,
        slot_root: Path,
        entry: ZooModelEntry,
        rep: ModelRepresentation,
        entry_sha256: str,
        archive_sha256: str | None,
    ) -> None:
        index = self._load_index()
        record = index.get(slot_key, {})
        model_ids = sorted(set(record.get("model_ids", [])) | {entry.id})
        index[slot_key] = {
            "repository": rep.repository,
            "revision": rep.revision,
            "path": str(slot_root),
            "model_ids": model_ids,
            "size_bytes": _dir_size_bytes(slot_root),
            "last_accessed": time.time(),
            "last_entry_sha256": entry_sha256,
            "archive_sha256": archive_sha256,
        }
        self._save_index(index)
        provenance = slot_root / "PROVENANCE.json"
        if not provenance.exists():
            provenance.write_text(
                json.dumps(
                    {
                        "note": (
                            "Locally cached third-party robot model assets; "
                            "not bundled in the robotdiff package."
                        ),
                        "repository": rep.repository,
                        "revision": rep.revision,
                        "license": rep.license,
                        "asset_license": rep.asset_license,
                        "redistribution_allowed": rep.redistribution_allowed,
                        "license_blocker": rep.license_blocker,
                    },
                    indent=2,
                )
                + "\n",
                encoding="utf-8",
            )

    def status(self) -> dict[str, Any]:
        """Return cache directory statistics and indexed cached entries."""
        index = self._load_index()
        total_bytes = 0
        entries: list[dict[str, Any]] = []
        for slot_key, meta in sorted(index.items()):
            path = Path(str(meta.get("path", "")))
            exists = path.is_dir()
            size_bytes = _dir_size_bytes(path) if exists else 0
            total_bytes += size_bytes
            entries.append(
                {
                    "slot": slot_key,
                    "path": str(path),
                    "exists": exists,
                    "size_bytes": size_bytes,
                    "model_ids": list(meta.get("model_ids", [])),
                    "last_accessed": meta.get("last_accessed"),
                }
            )
        return {
            "cache_dir": str(self.root),
            "exists": self.root.is_dir(),
            "max_cache_bytes": self.max_cache_bytes,
            "total_bytes": total_bytes,
            "slot_count": len(entries),
            "slots": entries,
        }

    def prune(self, *, max_bytes: int | None = None, preserve_keys: set[str] | None = None) -> int:
        """Evict least-recently-used cache slots until total cache size is within budget."""
        with self._transaction_lock():
            return self._prune_unlocked(max_bytes=max_bytes, preserve_keys=preserve_keys)

    def _prune_unlocked(
        self, *, max_bytes: int | None = None, preserve_keys: set[str] | None = None
    ) -> int:
        limit = self.max_cache_bytes if max_bytes is None else max_bytes
        if limit < 0 or not self.root.is_dir():
            return 0
        index = self._load_index()
        preserve = preserve_keys or set()
        sizes = {
            k: _dir_size_bytes(Path(str(v.get("path", ""))))
            for k, v in index.items()
        }
        total = sum(sizes.values())
        if total <= limit:
            return 0

        candidates = sorted(
            ((k, v) for k, v in index.items() if k not in preserve),
            key=lambda kv: float(kv[1].get("last_accessed", 0.0)),
        )
        evicted = 0
        for key, meta in candidates:
            if total <= limit:
                break
            path = Path(str(meta.get("path", "")))
            if path.exists():
                shutil.rmtree(path, onerror=_remove_readonly)
            total -= sizes.get(key, 0)
            index.pop(key, None)
            evicted += 1
        self._save_index(index)
        return evicted

    def clear(self, *, model_id: str | None = None) -> int:
        """Delete cached slots for a single model_id or clear the entire cache."""
        with self._transaction_lock():
            return self._clear_unlocked(model_id=model_id)

    def _clear_unlocked(self, *, model_id: str | None = None) -> int:
        if not self.root.is_dir():
            return 0
        index = self._load_index()
        if model_id is None:
            count = len(index)
            for sub in ("sources", "fuel"):
                target = self.root / sub
                if target.exists():
                    shutil.rmtree(target, onerror=_remove_readonly)
            if self.index_path.exists():
                self.index_path.unlink()
            return count

        removed = 0
        for key in list(index.keys()):
            ids = list(index[key].get("model_ids", []))
            if model_id in ids:
                path = Path(str(index[key].get("path", "")))
                if path.exists():
                    shutil.rmtree(path, onerror=_remove_readonly)
                index.pop(key, None)
                removed += 1
        self._save_index(index)
        return removed


def _parse_fuel_owner_model(repository: str) -> tuple[str, str]:
    parsed = urllib.parse.urlparse(repository)
    parts = [urllib.parse.unquote(p) for p in parsed.path.strip("/").split("/") if p]
    # Expected: 1.0/<owner>/models/<name>
    if len(parts) >= 4 and parts[2] == "models":
        return parts[1], parts[3]
    raise RobotDiffError(
        f"Invalid Gazebo Fuel repository URL '{repository}'; "
        "expected https://fuel.gazebosim.org/1.0/<owner>/models/<name>"
    )


def _safe_extract_zip(
    zip_path: Path,
    dest_dir: Path,
    *,
    max_bytes: int,
    before_write: Callable[[int], None] | None = None,
) -> None:
    dest_res = dest_dir.resolve()
    total_uncompressed = 0
    with zipfile.ZipFile(zip_path, "r") as zf:
        for info in zf.infolist():
            mode_type = (info.external_attr >> 16) & 0o170000
            if mode_type == 0o120000:
                raise RobotDiffError(f"Symlink entry disallowed in archive: '{info.filename}'")
            raw_name = info.filename.replace("\\", "/")
            if not raw_name or raw_name.endswith("/"):
                continue
            rel = validate_safe_relative_path(raw_name, field_name="archive member")
            total_uncompressed += info.file_size
            if total_uncompressed > max_bytes:
                raise RobotDiffError(
                    f"Extracted archive exceeds max_model_bytes ({max_bytes})"
                )
            target = (dest_res / rel).resolve()
            try:
                target.relative_to(dest_res)
            except ValueError as exc:
                raise RobotDiffError(
                    f"Archive entry escapes destination: '{info.filename}'"
                ) from exc
            target.parent.mkdir(parents=True, exist_ok=True)
            with zf.open(info, "r") as src, target.open("wb") as out:
                while chunk := src.read(65536):
                    if before_write is not None:
                        before_write(len(chunk))
                    out.write(chunk)
