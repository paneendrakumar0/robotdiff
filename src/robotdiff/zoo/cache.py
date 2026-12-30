"""Persistent local caching, on-demand retrieval, integrity, and dependency isolation."""

from __future__ import annotations

import hashlib
import json
import os
import re
import shutil
import signal
import stat
import subprocess
import sys
import tarfile
import tempfile
import time
import urllib.parse
import urllib.request
import zipfile
from collections.abc import Callable, Iterator, Mapping
from contextlib import contextmanager, suppress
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
_DEFAULT_MIN_FREE_MB = 64


def _non_negative_env_int(name: str, default: int) -> int:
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


def _bool_env(name: str, default: bool = False) -> bool:
    raw = os.environ.get(name, "").strip().lower()
    if not raw:
        return default
    return raw in {"1", "true", "yes", "on"}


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
    slug = _SAFE_SEGMENT_RE.sub("_", cleaned) or "repo"
    if len(slug) > 48:
        digest = hashlib.sha256(cleaned.encode("utf-8")).hexdigest()[:8]
        tail = slug[-39:].lstrip("_") or "repo"
        return f"{tail}_{digest}"
    return slug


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


def _matches_sparse_patterns(rel_path: str, patterns: list[str]) -> bool:
    import fnmatch

    norm = rel_path.strip("/")
    for pat in patterns:
        if pat == "/*":
            return True
        clean = pat.lstrip("/")
        if clean.endswith("/"):
            prefix = clean.rstrip("/")
            if norm == prefix or norm.startswith(f"{prefix}/"):
                return True
        elif fnmatch.fnmatchcase(norm, clean):
            return True
    return False


def _audit_tree_no_symlinks(root: Path) -> None:
    root_res = root.resolve()
    for cur_root, dirs, filenames in os.walk(root_res):
        cur_path = Path(cur_root)
        if ".git" in dirs:
            dirs.remove(".git")
        for d in dirs:
            cand = cur_path / d
            if cand.is_symlink():
                raise RobotDiffError(f"Symlink directory '{cand.relative_to(root_res)}' disallowed")
        for name in filenames:
            cand = cur_path / name
            if cand.is_symlink():
                raise RobotDiffError(f"Symlink file '{cand.relative_to(root_res)}' disallowed")


def _atomic_install_dir(staging_dir: Path, slot_root: Path) -> None:
    import errno

    if slot_root.exists():
        shutil.rmtree(slot_root, onerror=_remove_readonly)
    try:
        staging_dir.replace(slot_root)
    except OSError as exc:
        if exc.errno != errno.EXDEV:
            raise
        with tempfile.TemporaryDirectory(
            dir=slot_root.parent, prefix=".tmp-install-"
        ) as sibling_tmp:
            tmp_copy = Path(sibling_tmp) / "payload"
            shutil.copytree(staging_dir, tmp_copy, symlinks=False)
            tmp_copy.replace(slot_root)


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
        staging_dir: str | Path | None = None,
        max_cache_mb: int | None = None,
        max_model_mb: int | None = None,
        min_free_mb: int | None = None,
        timeout_seconds: int = _DEFAULT_TIMEOUT_SECONDS,
        allow_local_remotes: bool = False,
        strict_storage_limit: bool | None = None,
        prefer_streamed_archive: bool = False,
        allow_restricted_downloads: bool = False,
    ) -> None:
        self.root = get_cache_dir(cache_dir)
        env_staging = os.environ.get("ROBOTDIFF_STAGING_DIR", "").strip()
        self.staging_root = (
            Path(staging_dir).expanduser()
            if staging_dir is not None
            else (Path(env_staging).expanduser() if env_staging else (self.root / ".staging"))
        )
        self.max_cache_bytes = (
            max_cache_mb
            if max_cache_mb is not None
            else _non_negative_env_int("ROBOTDIFF_MAX_CACHE_MB", _DEFAULT_MAX_CACHE_MB)
        ) * 1024 * 1024
        self.max_model_bytes = (
            max_model_mb
            if max_model_mb is not None
            else _non_negative_env_int("ROBOTDIFF_MAX_MODEL_MB", _DEFAULT_MAX_MODEL_MB)
        ) * 1024 * 1024
        self.min_free_bytes = (
            min_free_mb
            if min_free_mb is not None
            else _non_negative_env_int("ROBOTDIFF_MIN_FREE_MB", _DEFAULT_MIN_FREE_MB)
        ) * 1024 * 1024
        self.timeout_seconds = timeout_seconds
        self.allow_local_remotes = allow_local_remotes
        self.strict_storage_limit = (
            strict_storage_limit
            if strict_storage_limit is not None
            else _bool_env("ROBOTDIFF_STRICT_STORAGE", False)
        )
        self.prefer_streamed_archive = prefer_streamed_archive
        self.allow_restricted_downloads = allow_restricted_downloads
        self.index_path = self.root / "index.json"
        self.last_fetch_stats: dict[str, Any] = {}

    def _ensure_layout(self) -> None:
        self.root.mkdir(parents=True, exist_ok=True)
        (self.root / "sources").mkdir(exist_ok=True)
        (self.root / "fuel").mkdir(exist_ok=True)

    def _existing_anchor(self, path: Path) -> Path:
        cur = path
        while not cur.exists() and cur != cur.parent:
            cur = cur.parent
        return cur if cur.exists() else Path(".")

    def _effective_storage_budget(self) -> int:
        if self.max_cache_bytes > 0 and self.max_model_bytes > 0:
            return min(self.max_cache_bytes, self.max_model_bytes)
        return max(self.max_cache_bytes, self.max_model_bytes)

    def storage_enforcement_capabilities(self) -> dict[str, Any]:
        """Inspect host OS and filesystem enforcement primitives for cache staging."""
        anchor = self._existing_anchor(self.staging_root)
        usage = shutil.disk_usage(anchor)
        effective_budget = self._effective_storage_budget()
        bounded_fs = effective_budget > 0 and usage.total <= effective_budget
        has_rlimit_fsize = False
        if os.name == "posix":
            try:
                import resource

                has_rlimit_fsize = hasattr(resource, "RLIMIT_FSIZE")
            except ImportError:
                has_rlimit_fsize = False
        return {
            "platform": sys.platform,
            "cache_dir": str(self.root),
            "staging_dir": str(self.staging_root),
            "fs_total_bytes": int(usage.total),
            "fs_free_bytes": int(usage.free),
            "effective_budget_bytes": effective_budget,
            "bounded_filesystem": bounded_fs,
            "has_rlimit_fsize": has_rlimit_fsize,
            "prefer_streamed_archive": self.prefer_streamed_archive,
        }

    def _check_disk_headroom(self, target: Path, required_bytes: int = 0) -> None:
        anchor = self._existing_anchor(target)
        usage = shutil.disk_usage(anchor)
        needed = max(required_bytes, self.min_free_bytes)
        if usage.free < needed:
            raise RobotDiffError(
                f"Insufficient disk space at '{anchor}': {usage.free} bytes free, "
                f"requires at least {needed} bytes headroom"
            )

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
        roots = [self.root / "sources", self.root / "fuel", self.staging_root]
        for parent in roots:
            if not parent.exists():
                continue
            for path in list(parent.rglob(".tmp-*")):
                if path.exists() and path.is_dir():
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
        legacy_key = f"git:{slug}:{rep.revision}"
        legacy_slot = self.root / "sources" / f"{slug}-{rev_short}"
        if not rep.asset_dirs:
            return legacy_key, legacy_slot
        rel_entry = Path(rep.entry_point.strip().replace("\\", "/"))
        if (
            legacy_slot.is_dir()
            and not rel_entry.is_absolute()
            and ".." not in rel_entry.parts
            and (legacy_slot / rel_entry).is_file()
        ):
            return legacy_key, legacy_slot
        patterns = _sparse_patterns(rep)
        scope_hash = hashlib.sha256("\0".join(patterns).encode("utf-8")).hexdigest()[:8]
        key = f"git:{slug}:{rep.revision}:{scope_hash}"
        return key, (self.root / "sources" / f"{slug}-{rev_short}-{scope_hash}")

    def _validate_remote_url(self, url: str) -> None:
        cleaned = url.strip()
        if not cleaned or cleaned.startswith("-"):
            raise RobotDiffError(f"Unsafe source URL '{url}'")
        if self.allow_local_remotes and (
            cleaned.startswith("file://") or Path(cleaned).exists()
        ):
            return
        parsed = urllib.parse.urlparse(cleaned)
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
        caps = self.storage_enforcement_capabilities()
        self.last_fetch_stats = {
            "representation_id": rep.id,
            "source_type": rep.source_type,
            "offline": offline_mode,
            "bounded_filesystem": caps["bounded_filesystem"],
            "has_rlimit_fsize": caps["has_rlimit_fsize"],
            "preflight_blob_bytes": None,
            "peak_staging_bytes": 0,
            "peak_cache_bytes": _dir_size_bytes(self.root) if self.root.exists() else 0,
            "enforcement_mechanism": "offline_cache" if offline_mode else "none",
        }

        if offline_mode:
            if not slot_root.is_dir():
                raise RobotDiffError(
                    f"Model '{entry.id}' ({rep.id}) is not cached for offline use at "
                    f"'{slot_root}'. Run `robotdiff models fetch {entry.id}` first."
                )
            _audit_tree_no_symlinks(slot_root)
            entry_path = self._resolve_entry_within_root(slot_root, rep.entry_point)
            if not entry_path.is_file():
                raise RobotDiffError(
                    f"Cached entry point missing for '{rep.id}' in offline mode: '{entry_path}'"
                )
        else:
            if not getattr(rep, "auto_download_allowed", True) and (
                not self.allow_restricted_downloads
            ):
                reason = (
                    getattr(rep, "download_restriction", None)
                    or rep.license_blocker
                    or "Upstream license/asset rights remain unverified or restrict auto-download"
                )
                raise RobotDiffError(
                    f"Automatic download blocked for '{rep.id}': {reason}. "
                    "Use --accept-restricted-license only if upstream terms authorize your use."
                )
            self._ensure_layout()
            self._validate_remote_url(rep.repository)
            self._check_disk_headroom(self.staging_root)
            if force and slot_root.exists():
                shutil.rmtree(slot_root, onerror=_remove_readonly)

            is_stream_archive = (
                rep.source_type in ("fuel", "http")
                or (
                    rep.source_type == "git"
                    and self.prefer_streamed_archive
                    and self._github_tar_url(rep) is not None
                )
            )
            if (
                self.strict_storage_limit
                and not caps["bounded_filesystem"]
                and not is_stream_archive
            ):
                raise RobotDiffError(
                    "Hard aggregate storage enforcement unavailable for multi-file Git checkout on "
                    f"'{self.staging_root}' (filesystem capacity {caps['fs_total_bytes']} bytes "
                    f"exceeds budget {caps['effective_budget_bytes']} bytes). Mount a size-bounded "
                    "staging FS (ROBOTDIFF_STAGING_DIR) or enable streamed archive retrieval."
                )

            if rep.source_type == "git":
                tar_url = self._github_tar_url(rep) if self.prefer_streamed_archive else None
                if tar_url is not None and not (
                    slot_root.is_dir() and (slot_root / rep.entry_point).is_file()
                ):
                    archive_sha256 = self._fetch_git_streamed_archive(rep, slot_root, tar_url)
                else:
                    self._fetch_git(rep, slot_root, slot_key=slot_key)
            elif rep.source_type == "fuel":
                archive_sha256 = self._fetch_fuel(rep, slot_root, slot_key=slot_key)
            elif rep.source_type == "http":
                self._fetch_http_file(rep, slot_root, slot_key=slot_key)
            else:
                raise RobotDiffError(f"Unsupported source_type '{rep.source_type}' for '{rep.id}'")

            if self.max_cache_bytes > 0 and _dir_size_bytes(self.root) > self.max_cache_bytes:
                self._prune_unlocked(max_bytes=self.max_cache_bytes, preserve_keys={slot_key})
            total_after = _dir_size_bytes(self.root)
            self.last_fetch_stats["peak_cache_bytes"] = max(
                int(self.last_fetch_stats["peak_cache_bytes"]), total_after
            )
            if self.max_cache_bytes > 0 and total_after > self.max_cache_bytes:
                shutil.rmtree(slot_root, onerror=_remove_readonly)
                raise RobotDiffError(
                    f"Model '{rep.id}' exceeds cache budget of {self.max_cache_bytes} bytes"
                )

        _audit_tree_no_symlinks(slot_root)
        entry_path = self._resolve_entry_within_root(slot_root, rep.entry_point)
        if not entry_path.is_file():
            raise RobotDiffError(
                f"Expected model entry point '{rep.entry_point}' missing inside '{slot_root}'"
            )

        entry_sha256, verified_bytes = sha256_file(entry_path)
        if verify_integrity and rep.integrity is not None:
            expected_entry = rep.integrity.entry_sha256
            expected_arch = rep.integrity.archive_sha256
            mismatch_msg: str | None = None
            if expected_entry is not None and entry_sha256 != expected_entry:
                mismatch_msg = (
                    f"SHA-256 mismatch for '{rep.id}': expected {expected_entry}, "
                    f"measured {entry_sha256}"
                )
            elif (
                archive_sha256 is not None
                and expected_arch is not None
                and archive_sha256 != expected_arch
            ):
                mismatch_msg = (
                    f"Archive SHA-256 mismatch for '{rep.id}': expected {expected_arch}, "
                    f"measured {archive_sha256}"
                )
            if mismatch_msg is not None:
                if not offline_mode:
                    shutil.rmtree(slot_root, onerror=_remove_readonly)
                    index = self._load_index()
                    index.pop(slot_key, None)
                    self._save_index(index)
                raise RobotDiffError(mismatch_msg)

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
                self._prune_unlocked(max_bytes=self.max_cache_bytes, preserve_keys={slot_key})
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

    def _git_safety_flags(self) -> list[str]:
        flags = [
            "-c",
            "protocol.allow=never",
            "-c",
            "protocol.https.allow=always",
            "-c",
            f"protocol.file.allow={'always' if self.allow_local_remotes else 'never'}",
            "-c",
            "submodule.recurse=false",
            "-c",
            "core.symlinks=false",
            "-c",
            "transfer.fsckObjects=true",
            "-c",
            "fetch.fsckObjects=true",
            "-c",
            "fetch.unpackLimit=1",
            "-c",
            "transfer.unpackLimit=1",
        ]
        return flags

    def _run_git(
        self,
        cwd: Path,
        *args: str,
        staging_dir: Path | None = None,
        fsize_limit_bytes: int | None = None,
        preserve_keys: set[str] | None = None,
    ) -> str:
        preexec = None
        if fsize_limit_bytes is not None and fsize_limit_bytes > 0 and os.name == "posix":
            import resource

            cap = fsize_limit_bytes

            def _apply_fsize() -> None:
                _soft, hard = resource.getrlimit(resource.RLIMIT_FSIZE)
                effective = cap if hard == resource.RLIM_INFINITY else min(cap, hard)
                resource.setrlimit(resource.RLIMIT_FSIZE, (effective, effective))

            preexec = _apply_fsize

        env = {**os.environ, "GIT_TERMINAL_PROMPT": "0"}
        cmd = ["git", "-C", str(cwd), *self._git_safety_flags(), *args]
        proc = subprocess.Popen(
            cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            env=env,
            preexec_fn=preexec,
        )
        deadline = time.monotonic() + self.timeout_seconds
        while True:
            try:
                stdout, stderr = proc.communicate(timeout=0.25)
                break
            except subprocess.TimeoutExpired as exc:
                staged = _dir_size_bytes(staging_dir) if staging_dir and staging_dir.exists() else 0
                if staged > int(self.last_fetch_stats.get("peak_staging_bytes", 0)):
                    self.last_fetch_stats["peak_staging_bytes"] = staged
                cached_total = _dir_size_bytes(self.root) if self.root.exists() else 0
                total_footprint = cached_total + (
                    staged
                    if staging_dir is not None and not staging_dir.is_relative_to(self.root)
                    else 0
                )
                if total_footprint > int(self.last_fetch_stats.get("peak_cache_bytes", 0)):
                    self.last_fetch_stats["peak_cache_bytes"] = total_footprint
                if self.max_cache_bytes > 0 and total_footprint > self.max_cache_bytes:
                    outside = (
                        staging_dir is not None and not staging_dir.is_relative_to(self.root)
                    )
                    headroom = (
                        min(64 * 1024 * 1024, self.max_cache_bytes // 8)
                        if self.max_cache_bytes >= 16 * 1024 * 1024
                        else 0
                    )
                    self._prune_unlocked(
                        max_bytes=self.max_cache_bytes,
                        reserve_bytes=(staged if outside else 0) + headroom,
                        preserve_keys=preserve_keys,
                    )
                    cached_after = _dir_size_bytes(self.root) if self.root.exists() else 0
                    staged_after = (
                        _dir_size_bytes(staging_dir) if staging_dir and staging_dir.exists() else 0
                    )
                    after_footprint = cached_after + (staged_after if outside else 0)
                    if after_footprint > self.max_cache_bytes:
                        proc.kill()
                        proc.communicate()
                        raise RobotDiffError(
                            f"Git checkout exceeded cache budget of {self.max_cache_bytes} bytes"
                        ) from exc
                if self.max_model_bytes > 0 and staged > self.max_model_bytes * 2:
                    proc.kill()
                    proc.communicate()
                    raise RobotDiffError(
                        f"Git staging exceeded max_model_bytes envelope ({self.max_model_bytes})"
                    ) from exc
                if time.monotonic() >= deadline:
                    proc.kill()
                    proc.communicate()
                    raise RobotDiffError(
                        f"Git operation timed out after {self.timeout_seconds}s"
                    ) from exc
        if staging_dir and staging_dir.exists():
            staged = _dir_size_bytes(staging_dir)
            if staged > int(self.last_fetch_stats.get("peak_staging_bytes", 0)):
                self.last_fetch_stats["peak_staging_bytes"] = staged
        if proc.returncode != 0:
            lower_err = stderr.lower()
            sigxfsz = getattr(signal, "SIGXFSZ", 25)
            rlimit_hit = (
                os.name == "posix"
                and fsize_limit_bytes is not None
                and fsize_limit_bytes > 0
                and (
                    proc.returncode in (-sigxfsz, 128 + sigxfsz)
                    or "file too large" in lower_err
                    or "efbig" in lower_err
                    or (
                        "invalid index-pack output" in lower_err
                        and (self.max_cache_bytes > 0 or self.max_model_bytes > 0)
                    )
                )
            )
            if rlimit_hit:
                if self.max_cache_bytes > 0 and (
                    self.max_model_bytes <= 0 or self.max_cache_bytes <= self.max_model_bytes
                ):
                    raise RobotDiffError(
                        f"Git fetch hit RLIMIT_FSIZE ({fsize_limit_bytes} bytes); "
                        f"exceeds cache budget of {self.max_cache_bytes} bytes"
                    )
                raise RobotDiffError(
                    f"Git fetch hit RLIMIT_FSIZE ({fsize_limit_bytes} bytes); "
                    f"exceeds max_model_bytes ({self.max_model_bytes})"
                )
            raise RobotDiffError(f"git {' '.join(args[:2])} failed: {stderr[-500:].strip()}")
        return stdout.strip()

    def _audit_sparse_tree(
        self,
        repo_dir: Path,
        revision: str,
        patterns: list[str],
    ) -> None:
        raw = self._run_git(repo_dir, "ls-tree", "-r", "--full-tree", "-z", revision)
        for rec in raw.split("\0"):
            if not rec:
                continue
            header, _, rel_path = rec.partition("\t")
            parts = header.split()
            if len(parts) < 3 or not rel_path:
                continue
            mode, obj_type = parts[0], parts[1]
            if not _matches_sparse_patterns(rel_path, patterns):
                continue
            validate_safe_relative_path(rel_path, field_name="git tree entry")
            if mode == "160000" or obj_type == "commit":
                raise RobotDiffError(
                    f"Git submodule entry '{rel_path}' is disallowed in Model Zoo downloads"
                )
            if mode == "120000":
                raise RobotDiffError(
                    f"Symbolic link entry '{rel_path}' is disallowed in Model Zoo downloads"
                )

    def _check_checkout_budget(self, worktree_dir: Path, *, slot_key: str) -> int:
        checkout_bytes = 0
        for root, dirs, files in os.walk(worktree_dir, followlinks=False):
            dirs[:] = [d for d in dirs if d != ".git"]
            root_path = Path(root)
            for fname in files:
                fp = root_path / fname
                with suppress(OSError):
                    checkout_bytes += fp.lstat().st_size
        self.last_fetch_stats["preflight_blob_bytes"] = checkout_bytes
        if self.max_model_bytes > 0 and checkout_bytes > self.max_model_bytes:
            raise RobotDiffError(
                f"Model checkout ({checkout_bytes} bytes) exceeds "
                f"max_model_bytes ({self.max_model_bytes})"
            )
        if self.max_cache_bytes > 0 and checkout_bytes > self.max_cache_bytes:
            raise RobotDiffError(
                f"Model checkout ({checkout_bytes} bytes) exceeds "
                f"cache budget of {self.max_cache_bytes} bytes"
            )
        self._check_disk_headroom(self.staging_root, required_bytes=checkout_bytes)
        if self.max_cache_bytes > 0:
            outside = not worktree_dir.is_relative_to(self.root)
            self._prune_unlocked(
                max_bytes=self.max_cache_bytes,
                reserve_bytes=checkout_bytes if outside else 0,
                preserve_keys={slot_key},
            )
        return checkout_bytes

    def _github_tar_url(self, rep: ModelRepresentation) -> str | None:
        if not _GIT_SHA_RE.match(rep.revision):
            return None
        parsed = urllib.parse.urlparse(rep.repository.strip())
        if parsed.scheme != "https" or parsed.netloc.lower() != "github.com":
            return None
        parts = [p for p in parsed.path.strip("/").split("/") if p]
        if len(parts) < 2:
            return None
        owner = parts[0]
        repo_name = parts[1].removesuffix(".git")
        return f"https://codeload.github.com/{owner}/{repo_name}/tar.gz/{rep.revision}"

    def _make_write_budget_checker(
        self,
        *,
        slot_key: str | None = None,
        staging_dir: Path | None = None,
        dest_file: Path | None = None,
    ) -> Callable[[int], None]:
        """Track streaming/extraction growth incrementally without walking cache per chunk."""
        target = staging_dir if staging_dir is not None else dest_file
        inside_root = target is not None and target.is_relative_to(self.root)
        staged_est = _dir_size_bytes(staging_dir) if staging_dir is not None else 0
        other_bytes = 0
        if self.max_cache_bytes > 0:
            root_bytes = _dir_size_bytes(self.root)
            if staging_dir is not None and inside_root:
                other_bytes = max(0, root_bytes - staged_est)
            else:
                other_bytes = root_bytes

        def _check(incoming_bytes: int) -> None:
            nonlocal staged_est, other_bytes
            staged_est += incoming_bytes
            if staging_dir is not None and staged_est > int(
                self.last_fetch_stats.get("peak_staging_bytes", 0)
            ):
                self.last_fetch_stats["peak_staging_bytes"] = staged_est
            if self.max_cache_bytes <= 0 or (other_bytes + staged_est) <= self.max_cache_bytes:
                return
            if staging_dir is not None:
                staged_disk = _dir_size_bytes(staging_dir)
                staged_est = staged_disk + incoming_bytes
                if (other_bytes + staged_est) <= self.max_cache_bytes:
                    return
            self._prune_unlocked(
                max_bytes=self.max_cache_bytes,
                reserve_bytes=incoming_bytes if inside_root else staged_est,
                preserve_keys={slot_key} if slot_key else None,
            )
            root_after = _dir_size_bytes(self.root)
            if staging_dir is not None:
                staged_disk = _dir_size_bytes(staging_dir)
                staged_est = staged_disk + incoming_bytes
                other_bytes = max(0, root_after - staged_disk) if inside_root else root_after
            elif inside_root:
                already_written = staged_est - incoming_bytes
                other_bytes = max(0, root_after - already_written)
            else:
                other_bytes = root_after
            if (other_bytes + staged_est) > self.max_cache_bytes:
                raise RobotDiffError(
                    f"Download or extraction exceeds cache budget of {self.max_cache_bytes} bytes"
                )

        return _check

    def _check_write_budget(
        self,
        incoming_bytes: int,
        *,
        slot_key: str | None = None,
        staging_dir: Path | None = None,
    ) -> None:
        self._make_write_budget_checker(slot_key=slot_key, staging_dir=staging_dir)(incoming_bytes)

    def _fetch_git(
        self, rep: ModelRepresentation, slot_root: Path, *, slot_key: str | None = None
    ) -> None:
        if not self.allow_local_remotes and not _GIT_SHA_RE.match(rep.revision):
            raise RobotDiffError(f"Git revision must be a pinned 40-char SHA, got {rep.revision!r}")
        patterns = _sparse_patterns(rep)
        key = slot_key or self._slot_dir_and_key(rep)[0]
        fsize_cap = self._effective_storage_budget() or None
        self.last_fetch_stats["rlimit_fsize_bytes"] = (
            fsize_cap if (fsize_cap and os.name == "posix") else None
        )
        self.last_fetch_stats["enforcement_mechanism"] = (
            "statvfs_bounded_fs"
            if self.last_fetch_stats.get("bounded_filesystem")
            else (
                "posix_rlimit_fsize+ls_tree_preflight"
                if os.name == "posix"
                else "ls_tree_preflight"
            )
        )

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
                self._audit_sparse_tree(slot_root, rep.revision, patterns)
                if missing:
                    self._run_git(
                        slot_root,
                        "sparse-checkout",
                        "add",
                        *missing,
                        staging_dir=slot_root,
                        fsize_limit_bytes=fsize_cap,
                        preserve_keys={key},
                    )
                self._run_git(
                    slot_root,
                    "checkout",
                    "--detach",
                    rep.revision,
                    staging_dir=slot_root,
                    fsize_limit_bytes=fsize_cap,
                    preserve_keys={key},
                )
                _audit_tree_no_symlinks(slot_root)
                self._check_checkout_budget(slot_root, slot_key=key)
            return

        slot_root.parent.mkdir(parents=True, exist_ok=True)
        self.staging_root.mkdir(parents=True, exist_ok=True)
        tmp_dir = Path(tempfile.mkdtemp(dir=self.staging_root, prefix=".tmp-git-"))
        try:
            self._run_git(tmp_dir, "init", "-q")
            self._run_git(tmp_dir, "remote", "add", "origin", "--", rep.repository)
            self._run_git(
                tmp_dir,
                "fetch",
                "--depth",
                "1",
                "--filter=blob:none",
                "--no-tags",
                "origin",
                rep.revision,
                staging_dir=tmp_dir,
                fsize_limit_bytes=fsize_cap,
                preserve_keys={key},
            )
            self._audit_sparse_tree(tmp_dir, "FETCH_HEAD", patterns)
            self._run_git(tmp_dir, "sparse-checkout", "init", "--no-cone")
            self._run_git(tmp_dir, "sparse-checkout", "set", "--no-cone", *patterns)
            self._run_git(
                tmp_dir,
                "checkout",
                "--detach",
                "FETCH_HEAD",
                staging_dir=tmp_dir,
                fsize_limit_bytes=fsize_cap,
                preserve_keys={key},
            )
            head = self._run_git(tmp_dir, "rev-parse", "HEAD")
            if _GIT_SHA_RE.match(rep.revision) and head != rep.revision:
                raise RobotDiffError(f"Checked-out commit {head} != pinned {rep.revision}")
            _audit_tree_no_symlinks(tmp_dir)
            self._check_checkout_budget(tmp_dir, slot_key=key)
            staged_bytes = _dir_size_bytes(tmp_dir)
            if staged_bytes > int(self.last_fetch_stats.get("peak_staging_bytes", 0)):
                self.last_fetch_stats["peak_staging_bytes"] = staged_bytes
            _atomic_install_dir(tmp_dir, slot_root)
        finally:
            if tmp_dir.exists():
                shutil.rmtree(tmp_dir, onerror=_remove_readonly)

    def _fetch_git_streamed_archive(
        self, rep: ModelRepresentation, slot_root: Path, tar_url: str
    ) -> str:
        patterns = _sparse_patterns(rep)
        key = self._slot_dir_and_key(rep)[0]
        self.last_fetch_stats["enforcement_mechanism"] = "streamed_tar_gz_byte_counter"
        self._validate_remote_url(tar_url)
        slot_root.parent.mkdir(parents=True, exist_ok=True)
        self.staging_root.mkdir(parents=True, exist_ok=True)
        tmp_dir = Path(tempfile.mkdtemp(dir=self.staging_root, prefix=".tmp-tar-"))
        try:
            extract_dir = tmp_dir / "extracted"
            extract_dir.mkdir()
            req = urllib.request.Request(tar_url, headers={"User-Agent": "robotdiff-model-cache"})
            with urllib.request.urlopen(req, timeout=self.timeout_seconds) as resp:
                content_len = resp.headers.get("Content-Length")
                if content_len and int(content_len) > self.max_model_bytes:
                    raise RobotDiffError(
                        f"Remote asset '{tar_url}' exceeds max_model_bytes "
                        f"({self.max_model_bytes})"
                    )
                self._check_disk_headroom(extract_dir, required_bytes=int(content_len or 0))
                stream = _HashingLimitedStream(resp, max_bytes=self.max_model_bytes, url=tar_url)
                max_uncompressed = self._effective_storage_budget() or self.max_model_bytes
                _safe_extract_tar_gz(
                    stream,
                    extract_dir,
                    max_bytes=max_uncompressed,
                    strip_top_dir=True,
                    include_predicate=lambda rel: _matches_sparse_patterns(rel, patterns),
                    before_write=self._make_write_budget_checker(
                        slot_key=key, staging_dir=tmp_dir
                    ),
                )
                archive_sha256 = stream.digest.hexdigest()
            _audit_tree_no_symlinks(extract_dir)
            staged_bytes = _dir_size_bytes(extract_dir)
            if staged_bytes > int(self.last_fetch_stats.get("peak_staging_bytes", 0)):
                self.last_fetch_stats["peak_staging_bytes"] = staged_bytes
            _atomic_install_dir(extract_dir, slot_root)
            return archive_sha256
        finally:
            if tmp_dir.exists():
                shutil.rmtree(tmp_dir, onerror=_remove_readonly)

    def _fetch_fuel(
        self, rep: ModelRepresentation, slot_root: Path, *, slot_key: str | None = None
    ) -> str | None:
        if slot_root.is_dir() and (slot_root / rep.entry_point).is_file():
            return None
        owner, model_name = _parse_fuel_owner_model(rep.repository)
        enc_owner = urllib.parse.quote(owner)
        enc_name = urllib.parse.quote(model_name)
        ver = urllib.parse.quote(rep.revision.strip() or "tip")
        zip_url = f"https://fuel.gazebosim.org/1.0/{enc_owner}/models/{enc_name}/{ver}/{enc_name}.zip"
        key = slot_key or self._slot_dir_and_key(rep)[0]
        self.last_fetch_stats["enforcement_mechanism"] = "streamed_zip_byte_counter"

        slot_root.parent.mkdir(parents=True, exist_ok=True)
        self.staging_root.mkdir(parents=True, exist_ok=True)
        tmp_dir = Path(tempfile.mkdtemp(dir=self.staging_root, prefix=".tmp-fuel-"))
        try:
            zip_path = tmp_dir / "model.zip"
            archive_sha256 = self._download_bounded(
                zip_url, zip_path, slot_key=key, staging_dir=tmp_dir
            )
            extract_dir = tmp_dir / "extracted"
            extract_dir.mkdir()
            _safe_extract_zip(
                zip_path,
                extract_dir,
                max_bytes=self.max_model_bytes,
                before_write=self._make_write_budget_checker(
                    slot_key=key, staging_dir=tmp_dir
                ),
            )
            zip_path.unlink(missing_ok=True)
            source_dir = extract_dir
            if not (source_dir / rep.entry_point).is_file():
                children = [p for p in source_dir.iterdir() if p.is_dir()]
                if len(children) == 1 and (children[0] / rep.entry_point).is_file():
                    source_dir = children[0]
            _audit_tree_no_symlinks(source_dir)
            staged_bytes = _dir_size_bytes(source_dir)
            if staged_bytes > int(self.last_fetch_stats.get("peak_staging_bytes", 0)):
                self.last_fetch_stats["peak_staging_bytes"] = staged_bytes
            _atomic_install_dir(source_dir, slot_root)
            return archive_sha256
        finally:
            if tmp_dir.exists():
                shutil.rmtree(tmp_dir, onerror=_remove_readonly)

    def _fetch_http_file(
        self, rep: ModelRepresentation, slot_root: Path, *, slot_key: str | None = None
    ) -> None:
        dest = self._resolve_entry_within_root(slot_root, rep.entry_point)
        if dest.is_file():
            return
        key = slot_key or self._slot_dir_and_key(rep)[0]
        self.last_fetch_stats["enforcement_mechanism"] = "streamed_http_byte_counter"
        slot_root.mkdir(parents=True, exist_ok=True)
        dest.parent.mkdir(parents=True, exist_ok=True)
        self.staging_root.mkdir(parents=True, exist_ok=True)
        tmp_dir = Path(tempfile.mkdtemp(dir=self.staging_root, prefix=".tmp-http-"))
        try:
            tmp_file = tmp_dir / dest.name
            self._download_bounded(rep.repository, tmp_file, slot_key=key, staging_dir=tmp_dir)
            self.last_fetch_stats["peak_staging_bytes"] = max(
                int(self.last_fetch_stats.get("peak_staging_bytes", 0)),
                tmp_file.stat().st_size,
            )
            shutil.move(str(tmp_file), str(dest))
        finally:
            if tmp_dir.exists():
                shutil.rmtree(tmp_dir, onerror=_remove_readonly)

    def _download_bounded(
        self,
        url: str,
        dest: Path,
        *,
        slot_key: str | None = None,
        staging_dir: Path | None = None,
    ) -> str:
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
                self._check_disk_headroom(dest.parent, required_bytes=int(content_len or 0))
                budget_check = self._make_write_budget_checker(
                    slot_key=slot_key, staging_dir=staging_dir, dest_file=dest
                )
                with dest.open("wb") as handle:
                    while chunk := resp.read(65536):
                        total += len(chunk)
                        if total > self.max_model_bytes:
                            raise RobotDiffError(
                                f"Download from '{url}' exceeded size limit {self.max_model_bytes}"
                            )
                        budget_check(len(chunk))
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
        self,
        *,
        max_bytes: int | None = None,
        reserve_bytes: int = 0,
        preserve_keys: set[str] | None = None,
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
        total = _dir_size_bytes(self.root) + max(0, reserve_bytes)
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
            for sub in ("sources", "fuel", ".staging"):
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
    declared_uncompressed = 0
    actual_uncompressed = 0
    try:
        with zipfile.ZipFile(zip_path, "r") as zf:
            for info in zf.infolist():
                mode_type = (info.external_attr >> 16) & 0o170000
                if mode_type == 0o120000:
                    raise RobotDiffError(f"Symlink entry disallowed in archive: '{info.filename}'")
                raw_name = info.filename.replace("\\", "/")
                if not raw_name or raw_name.endswith("/"):
                    continue
                rel = validate_safe_relative_path(raw_name, field_name="archive member")
                declared_uncompressed += info.file_size
                if max_bytes > 0 and declared_uncompressed > max_bytes:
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
                        actual_uncompressed += len(chunk)
                        if max_bytes > 0 and actual_uncompressed > max_bytes:
                            raise RobotDiffError(
                                f"Extracted archive exceeds max_model_bytes ({max_bytes})"
                            )
                        if before_write is not None:
                            before_write(len(chunk))
                        out.write(chunk)
    except zipfile.BadZipFile as exc:
        raise RobotDiffError(f"Corrupt or forged zip archive '{zip_path.name}': {exc}") from exc


class _HashingLimitedStream:
    """Stream wrapper enforcing compressed download byte limits while hashing SHA-256."""

    def __init__(self, raw: Any, *, max_bytes: int, url: str) -> None:
        self._raw = raw
        self._max_bytes = max_bytes
        self._url = url
        self.total = 0
        self.digest = hashlib.sha256()

    def read(self, size: int = -1) -> bytes:
        chunk = self._raw.read(size)
        if chunk:
            self.total += len(chunk)
            if self._max_bytes > 0 and self.total > self._max_bytes:
                raise RobotDiffError(
                    f"Download from '{self._url}' exceeded size limit {self._max_bytes}"
                )
            self.digest.update(chunk)
        return bytes(chunk)


def _safe_extract_tar_gz(
    tar_source: Path | Any,
    dest_dir: Path,
    *,
    max_bytes: int,
    strip_top_dir: bool = False,
    include_predicate: Callable[[str], bool] | None = None,
    before_write: Callable[[int], None] | None = None,
) -> None:
    dest_res = dest_dir.resolve()
    declared_uncompressed = 0
    actual_uncompressed = 0
    with tarfile.open(
        name=tar_source if isinstance(tar_source, Path) else None,
        mode="r|gz",
        fileobj=None if isinstance(tar_source, Path) else tar_source,
    ) as tf:
        for member in tf:
            if member.issym() or member.islnk():
                raise RobotDiffError(
                    f"Symlink or hardlink entry disallowed in tar archive: '{member.name}'"
                )
            if member.isdev() or member.ischr() or member.isblk() or member.isfifo():
                raise RobotDiffError(
                    f"Special device entry disallowed in tar archive: '{member.name}'"
                )
            raw_name = member.name.replace("\\", "/").lstrip("./")
            if strip_top_dir and "/" in raw_name:
                raw_name = raw_name.split("/", 1)[1]
            elif strip_top_dir:
                continue
            if not raw_name or member.isdir() or raw_name.endswith("/"):
                continue
            if not member.isreg():
                raise RobotDiffError(
                    f"Unsupported archive entry type for '{member.name}' in tar archive"
                )
            rel = validate_safe_relative_path(raw_name, field_name="archive member")
            if include_predicate is not None and not include_predicate(rel):
                continue
            declared_uncompressed += member.size
            if max_bytes > 0 and declared_uncompressed > max_bytes:
                raise RobotDiffError(
                    f"Extracted tar archive exceeds max_model_bytes ({max_bytes})"
                )
            target = (dest_res / rel).resolve()
            try:
                target.relative_to(dest_res)
            except ValueError as exc:
                raise RobotDiffError(
                    f"Tar archive entry escapes destination: '{member.name}'"
                ) from exc
            target.parent.mkdir(parents=True, exist_ok=True)
            src = tf.extractfile(member)
            if src is None:
                continue
            with src, target.open("wb") as out:
                while chunk := src.read(65536):
                    actual_uncompressed += len(chunk)
                    if max_bytes > 0 and actual_uncompressed > max_bytes:
                        raise RobotDiffError(
                            f"Extracted tar archive exceeds max_model_bytes ({max_bytes})"
                        )
                    if before_write is not None:
                        before_write(len(chunk))
                    out.write(chunk)
