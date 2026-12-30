"""Typer CLI subcommands for Model Zoo discovery, caching, validation, and benchmarking."""

from __future__ import annotations

import json
import sys
from contextlib import ExitStack
from pathlib import Path
from typing import Annotated, Any

import typer
from rich import box
from rich.console import Console
from rich.table import Table

from robotdiff.exceptions import RobotDiffError
from robotdiff.zoo.cache import CachedModel, ModelCache, get_cache_dir, scoped_model_environment
from robotdiff.zoo.registry import (
    get_model,
    load_registry,
    parse_model_ref,
    save_registry,
    search_models,
    summarize_registry,
)
from robotdiff.zoo.schema import ModelRegistry, ValidationStatus, ZooModelEntry
from robotdiff.zoo.validator import validate_representation

models_app = typer.Typer(
    name="models",
    help="Browse, search, fetch, cache, and validate curated RobotDiff Model Zoo models.",
    add_completion=False,
)

_BENCHMARK_STAGES: frozenset[int] = frozenset(range(50, 501, 50))


def _write_json(payload: Any, output: Path | None = None) -> None:
    text = json.dumps(payload, indent=2) + "\n"
    if output is not None:
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(text, encoding="utf-8")
    else:
        try:
            sys.stdout.write(text)
        except UnicodeEncodeError:
            buf = getattr(sys.stdout, "buffer", None)
            if buf is not None:
                buf.write(text.encode("utf-8"))
                buf.flush()
            else:
                sys.stdout.write(text.encode("ascii", errors="replace").decode("ascii"))


def resolve_zoo_robot_input(
    spec: str,
    *,
    stack: ExitStack,
    cache_dir: Path | None = None,
    offline: bool = False,
    registry_path: Path | None = None,
) -> tuple[Path, str, dict[str, str]] | None:
    """Resolve `zoo:<id>[@fmt]`, `model:<id>[@fmt]`, or bare registry ID when local path absent."""
    local = Path(spec)
    if local.exists():
        return None
    parsed = parse_model_ref(spec)
    if parsed is None:
        return None
    registry = load_registry(registry_path)
    try:
        entry, rep = get_model(registry, parsed.model_id, fmt=parsed.fmt)
    except RobotDiffError:
        if parsed.explicit_prefix:
            raise
        return None

    cache = ModelCache(cache_dir=cache_dir)
    cached = cache.fetch(entry, rep, offline=offline, verify_integrity=True)
    stack.enter_context(scoped_model_environment(cached))
    return cached.entry_path, f"{entry.id} ({rep.format})", dict(cached.xacro_args)


def _render_models_table(entries: list[ZooModelEntry], *, title: str, total: int) -> None:
    console = Console()
    tbl = Table(
        title=f"{title} ({len(entries)} shown / {total} total)",
        box=box.ROUNDED,
        show_header=True,
        header_style="bold cyan",
    )
    tbl.add_column("ID", style="bold")
    tbl.add_column("Name")
    tbl.add_column("Manufacturer")
    tbl.add_column("Category")
    tbl.add_column("Formats")
    tbl.add_column("DOF", justify="right")
    tbl.add_column("Status")
    tbl.add_column("Ecosystems")
    for m in entries:
        fmts = ", ".join(dict.fromkeys(r.format for r in m.representations))
        ecos = ", ".join(dict.fromkeys(r.source_ecosystem for r in m.representations))
        dof_str = str(m.dof) if m.dof is not None else "-"
        tbl.add_row(
            m.id,
            m.name,
            m.manufacturer,
            m.category,
            fmts,
            dof_str,
            str(m.validation_status),
            ecos,
        )
    console.print(tbl)


@models_app.command("list")
def models_list(
    fmt: Annotated[
        str,
        typer.Option("--format", "-f", help="Output format: table or json."),
    ] = "table",
    category: Annotated[str | None, typer.Option("--category", help="Filter by category.")] = None,
    ecosystem: Annotated[
        str | None, typer.Option("--ecosystem", help="Filter by source ecosystem.")
    ] = None,
    status: Annotated[
        str | None, typer.Option("--status", help="Filter by validation status.")
    ] = None,
    limit: Annotated[int, typer.Option("--limit", min=0, help="Max rows (0 = all).")] = 50,
    registry: Annotated[
        Path | None, typer.Option("--registry", help="Custom Model Zoo registry.json path.")
    ] = None,
) -> None:
    """List curated physical robot models in the Model Zoo registry."""
    try:
        reg = load_registry(registry)
        matched = search_models(reg, category=category, ecosystem=ecosystem, status=status)
    except RobotDiffError as exc:
        Console(stderr=True).print(f"[bold red]Error:[/] {exc}")
        raise typer.Exit(code=2) from exc

    shown = matched[:limit] if limit > 0 else matched
    if fmt.lower() == "json":
        _write_json(
            {
                "summary": summarize_registry(reg),
                "count": len(shown),
                "total_matched": len(matched),
                "models": [m.to_dict() for m in shown],
            }
        )
        return
    _render_models_table(shown, title="RobotDiff Model Zoo", total=len(matched))


@models_app.command("search")
def models_search(
    query: Annotated[str, typer.Argument(help="Search keywords across id, name, manufacturer.")],
    category: Annotated[str | None, typer.Option("--category", help="Filter by category.")] = None,
    format_type: Annotated[
        str | None, typer.Option("--format-type", help="Filter by description format.")
    ] = None,
    ecosystem: Annotated[
        str | None, typer.Option("--ecosystem", help="Filter by source ecosystem.")
    ] = None,
    status: Annotated[
        str | None, typer.Option("--status", help="Filter by validation status.")
    ] = None,
    redistribution_only: Annotated[
        bool,
        typer.Option("--redistribution-only", help="Only return clear redistribution licenses."),
    ] = False,
    json_out: Annotated[bool, typer.Option("--json", help="Emit JSON output.")] = False,
    limit: Annotated[int, typer.Option("--limit", min=0, help="Max results (0 = all).")] = 50,
    registry: Annotated[
        Path | None, typer.Option("--registry", help="Custom Model Zoo registry.json path.")
    ] = None,
) -> None:
    """Search Model Zoo entries by name, manufacturer, category, format, or ecosystem."""
    try:
        reg = load_registry(registry)
        matched = search_models(
            reg,
            query,
            category=category,
            fmt=format_type,
            ecosystem=ecosystem,
            status=status,
            redistribution_only=redistribution_only,
        )
    except RobotDiffError as exc:
        Console(stderr=True).print(f"[bold red]Error:[/] {exc}")
        raise typer.Exit(code=2) from exc

    shown = matched[:limit] if limit > 0 else matched
    if json_out:
        _write_json({"query": query, "count": len(shown), "models": [m.to_dict() for m in shown]})
        return
    _render_models_table(shown, title=f"Search: {query}", total=len(matched))


@models_app.command("info")
def models_info(
    model_id: Annotated[str, typer.Argument(help="Model ID, e.g. franka_panda or zoo:ur5e@urdf.")],
    json_out: Annotated[bool, typer.Option("--json", help="Emit JSON metadata.")] = False,
    registry: Annotated[
        Path | None, typer.Option("--registry", help="Custom Model Zoo registry.json path.")
    ] = None,
) -> None:
    """Inspect full metadata, formats, licensing, integrity, and status for a Model Zoo entry."""
    try:
        reg = load_registry(registry)
        entry, selected_rep = get_model(reg, model_id)
    except RobotDiffError as exc:
        Console(stderr=True).print(f"[bold red]Error:[/] {exc}")
        raise typer.Exit(code=2) from exc

    if json_out:
        _write_json({"model": entry.to_dict(), "selected_representation": selected_rep.id})
        return

    console = Console()
    console.print(f"[bold cyan]{entry.name}[/] ([bold]{entry.id}[/])")
    console.print(
        f"Manufacturer: {entry.manufacturer} | Category: {entry.category} | "
        f"DOF: {entry.dof if entry.dof is not None else '-'} | "
        f"Status: {entry.validation_status}"
    )
    if entry.description:
        console.print(f"Description: {entry.description}")
    if entry.variants:
        console.print(f"Variants: {', '.join(entry.variants)}")
    console.print(f"Supported Operations: {', '.join(entry.supported_operations) or 'none tested'}")

    tbl = Table(box=box.ROUNDED, show_header=True, header_style="bold")
    tbl.add_column("Rep ID")
    tbl.add_column("Format")
    tbl.add_column("Ecosystem")
    tbl.add_column("License")
    tbl.add_column("Status")
    tbl.add_column("Entry Point")
    for rep in entry.representations:
        lic_label = rep.license
        if not rep.redistribution_allowed:
            lic_label = (
                f"{rep.license} (no-redist, no-auto-dl)"
                if not rep.auto_download_allowed
                else f"{rep.license} (no-redist)"
            )
        tbl.add_row(
            rep.id,
            rep.format,
            rep.source_ecosystem,
            lic_label,
            str(rep.validation.status),
            rep.entry_point,
        )
    console.print(tbl)
    for rep in entry.representations:
        if rep.download_restriction or rep.usage_restrictions or rep.attribution_notice:
            details = []
            if rep.download_restriction:
                details.append(f"download={rep.download_restriction}")
            if rep.usage_restrictions:
                details.append(f"usage={rep.usage_restrictions}")
            if rep.attribution_notice:
                details.append(f"attribution={rep.attribution_notice}")
            console.print(f"[dim]{rep.id}: {'; '.join(details)}[/]")


@models_app.command("fetch")
def models_fetch(
    model_id: Annotated[str, typer.Argument(help="Model ID to fetch into the local cache.")],
    format_type: Annotated[
        str | None, typer.Option("--format-type", help="Specific format representation to fetch.")
    ] = None,
    all_formats: Annotated[
        bool, typer.Option("--all-formats", help="Fetch all format representations of this robot.")
    ] = False,
    cache_dir: Annotated[
        Path | None, typer.Option("--cache-dir", help="Override Model Zoo cache directory.")
    ] = None,
    staging_dir: Annotated[
        Path | None,
        typer.Option("--staging-dir", help="Transient download staging directory."),
    ] = None,
    offline: Annotated[
        bool, typer.Option("--offline", help="Verify from local cache without network access.")
    ] = False,
    verify: Annotated[
        bool, typer.Option("--verify/--no-verify", help="Verify pinned SHA and SHA-256 digests.")
    ] = True,
    force: Annotated[
        bool, typer.Option("--force", help="Re-fetch fresh files into cache.")
    ] = False,
    max_cache_mb: Annotated[
        int | None, typer.Option("--max-cache-mb", min=0, help="LRU cache budget in MiB.")
    ] = None,
    strict_storage: Annotated[
        bool,
        typer.Option(
            "--strict-storage",
            help="Require bounded staging FS or streamed archive enforcement.",
        ),
    ] = False,
    accept_restricted_license: Annotated[
        bool,
        typer.Option(
            "--accept-restricted-license",
            help="Permit download of terms-restricted upstream assets (never redistributes).",
        ),
    ] = False,
    json_out: Annotated[bool, typer.Option("--json", help="Emit JSON result.")] = False,
    registry: Annotated[
        Path | None, typer.Option("--registry", help="Custom Model Zoo registry.json path.")
    ] = None,
) -> None:
    """Download and verify a robot model into the persistent local cache."""
    try:
        reg = load_registry(registry)
        entry, primary_rep = get_model(reg, model_id, fmt=format_type)
        reps = entry.representations if all_formats else [primary_rep]
        cache = ModelCache(
            cache_dir=cache_dir,
            staging_dir=staging_dir,
            max_cache_mb=max_cache_mb,
            strict_storage_limit=True if strict_storage else None,
            allow_restricted_downloads=accept_restricted_license,
        )
        fetched: list[CachedModel] = [
            cache.fetch(entry, rep, offline=offline, verify_integrity=verify, force=force)
            for rep in reps
        ]
    except RobotDiffError as exc:
        Console(stderr=True).print(f"[bold red]Error:[/] {exc}")
        raise typer.Exit(code=2) from exc

    payload = {
        "model_id": entry.id,
        "cache_dir": str(cache.root),
        "storage_stats": cache.last_fetch_stats,
        "fetched": [
            {
                "representation_id": item.representation_id,
                "format": item.format,
                "entry_path": str(item.entry_path),
                "entry_sha256": item.entry_sha256,
                "verified_bytes": item.verified_bytes,
                "redistribution_allowed": item.redistribution_allowed,
                "license_blocker": item.license_blocker,
            }
            for item in fetched
        ],
    }
    if json_out:
        _write_json(payload)
        return
    console = Console()
    for item in fetched:
        console.print(
            f"[green]Cached[/] {item.representation_id} -> {item.entry_path} "
            f"(sha256={item.entry_sha256[:12]}...)"
        )
        if item.license_blocker:
            console.print(f"[yellow]License notice:[/] {item.license_blocker}")


@models_app.command("cache")
def models_cache(
    action: Annotated[
        str, typer.Argument(help="Cache action: status, prune, or clear.")
    ] = "status",
    model_id: Annotated[
        str | None, typer.Argument(help="Optional model ID for `clear`.")
    ] = None,
    cache_dir: Annotated[
        Path | None, typer.Option("--cache-dir", help="Override Model Zoo cache directory.")
    ] = None,
    max_cache_mb: Annotated[
        int | None,
        typer.Option("--max-cache-mb", min=0, help="Target cache size in MiB for prune."),
    ] = None,
    json_out: Annotated[bool, typer.Option("--json", help="Emit JSON output.")] = False,
) -> None:
    """Inspect, prune, or clear the persistent Model Zoo local cache."""
    cache = ModelCache(cache_dir=cache_dir, max_cache_mb=max_cache_mb)
    act = action.strip().lower()
    if act == "status":
        data = cache.status()
    elif act == "prune":
        evicted = cache.prune()
        data = {"action": "prune", "evicted_slots": evicted, **cache.status()}
    elif act == "clear":
        removed = cache.clear(model_id=model_id)
        data = {"action": "clear", "removed_slots": removed, "model_id": model_id}
    else:
        Console(stderr=True).print(
            f"[bold red]Error:[/] Unknown cache action '{action}'; expected status, prune, or clear"
        )
        raise typer.Exit(code=2)

    if json_out:
        _write_json(data)
        return
    console = Console()
    if act == "status":
        mb = data["total_bytes"] / (1024 * 1024)
        console.print(
            f"Cache Dir: {data['cache_dir']} | Slots: {data['slot_count']} | "
            f"Size: {mb:.2f} MiB"
        )
    elif act == "prune":
        console.print(f"Pruned {data['evicted_slots']} cached slot(s) from {data['cache_dir']}")
    else:
        console.print(f"Cleared {data['removed_slots']} cached slot(s) from {cache.root}")


def _run_zoo_validation(
    *,
    reg: ModelRegistry,
    entries: list[ZooModelEntry],
    cache: ModelCache,
    format_type: str | None,
    all_formats: bool,
    offline: bool,
    render_enabled: bool,
    timeout: int,
    memory_mib: int | None,
    update_registry: bool,
) -> dict[str, Any]:
    rows: list[dict[str, Any]] = []
    downloaded = 0
    parsed = 0
    status_counts: dict[str, int] = {str(s): 0 for s in ValidationStatus}

    for entry in entries:
        reps = (
            [r for r in entry.representations if format_type is None or r.format == format_type]
            if all_formats or format_type is not None
            else [entry.get_representation()]
        )
        for rep in reps:
            val, cached = validate_representation(
                entry,
                rep,
                cache=cache,
                offline=offline,
                isolate=True,
                render_enabled=render_enabled,
                timeout_seconds=timeout,
                memory_mib=memory_mib,
            )
            if cached is not None:
                downloaded += 1
                assert rep.integrity is not None
                rep.integrity.entry_sha256 = cached.entry_sha256
                rep.integrity.verified_bytes = cached.verified_bytes
                if cached.archive_sha256:
                    rep.integrity.archive_sha256 = cached.archive_sha256
            if val.checks.parse == "passed":
                parsed += 1
                if rep.dof is None and val.metrics.actuated_dof is not None:
                    rep.dof = val.metrics.actuated_dof
                if entry.dof is None and val.metrics.actuated_dof is not None:
                    entry.dof = val.metrics.actuated_dof
            rep.validation = val
            status_counts[str(val.status)] = status_counts.get(str(val.status), 0) + 1
            rows.append(
                {
                    "model_id": entry.id,
                    "representation_id": rep.id,
                    "format": rep.format,
                    "source_ecosystem": rep.source_ecosystem,
                    "license": rep.license,
                    "redistribution_allowed": rep.redistribution_allowed,
                    "validation": val.to_dict(),
                }
            )
        entry.refresh_summary_fields()

    if update_registry and reg.source_path is not None:
        save_registry(reg, reg.source_path)

    physical_statuses: dict[str, int] = {str(s): 0 for s in ValidationStatus}
    licensing_blockers = 0
    for entry in entries:
        st = str(entry.validation_status)
        physical_statuses[st] = physical_statuses.get(st, 0) + 1
        if not all(r.redistribution_allowed for r in entry.representations):
            licensing_blockers += 1

    return {
        "schema_version": "1.0",
        "cache_dir": str(get_cache_dir(cache.root)),
        "counts": {
            "unique_physical_robots": len(entries),
            "total_representations": len(rows),
            "successfully_downloaded": downloaded,
            "successfully_parsed": parsed,
            "fully_validated": physical_statuses[str(ValidationStatus.PASSED)],
            "partially_supported": physical_statuses[str(ValidationStatus.PARTIALLY_SUPPORTED)],
            "unsupported": physical_statuses[str(ValidationStatus.UNSUPPORTED)],
            "upstream_invalid": physical_statuses[str(ValidationStatus.UPSTREAM_INVALID)],
            "unresolved": physical_statuses[str(ValidationStatus.UNRESOLVED)],
            "not_run": physical_statuses[str(ValidationStatus.NOT_RUN)],
            "licensing_blockers": licensing_blockers,
            "representation_status_counts": status_counts,
        },
        "results": rows,
    }


@models_app.command("validate")
def models_validate(
    model_ids: Annotated[
        list[str] | None, typer.Argument(help="Specific model IDs to validate.")
    ] = None,
    stage: Annotated[
        int | None,
        typer.Option("--stage", help="Incremental corpus limit: 50, 100, ..., 500."),
    ] = None,
    all_models: Annotated[
        bool, typer.Option("--all", help="Validate all models in the registry.")
    ] = False,
    category: Annotated[str | None, typer.Option("--category", help="Filter by category.")] = None,
    format_type: Annotated[
        str | None, typer.Option("--format-type", help="Filter by representation format.")
    ] = None,
    all_formats: Annotated[
        bool, typer.Option("--all-formats", help="Validate every format representation per model.")
    ] = False,
    cache_dir: Annotated[
        Path | None, typer.Option("--cache-dir", help="Override Model Zoo cache directory.")
    ] = None,
    staging_dir: Annotated[
        Path | None,
        typer.Option("--staging-dir", help="Transient download staging directory."),
    ] = None,
    offline: Annotated[
        bool, typer.Option("--offline", help="Validate only cached models without network calls.")
    ] = False,
    no_render: Annotated[
        bool, typer.Option("--no-render", help="Skip headless PNG rendering check.")
    ] = False,
    timeout: Annotated[
        int, typer.Option("--timeout", min=5, help="Per-model worker timeout in seconds.")
    ] = 120,
    memory_mib: Annotated[
        int | None, typer.Option("--memory-mib", min=128, help="Optional POSIX worker RLIMIT_AS.")
    ] = None,
    max_cache_mb: Annotated[
        int | None, typer.Option("--max-cache-mb", min=0, help="LRU cache cap in MiB.")
    ] = None,
    strict_storage: Annotated[
        bool,
        typer.Option("--strict-storage", help="Require bounded staging FS or stream limit."),
    ] = False,
    accept_restricted_license: Annotated[
        bool,
        typer.Option(
            "--accept-restricted-license",
            help="Permit download of terms-restricted upstream assets (never redistributes).",
        ),
    ] = False,
    output: Annotated[
        Path | None, typer.Option("--output", "-o", help="Write validation report JSON.")
    ] = None,
    update_registry: Annotated[
        bool, typer.Option("--update-registry", help="Persist measured results back to registry.")
    ] = False,
    json_out: Annotated[bool, typer.Option("--json", help="Emit JSON output.")] = False,
    registry: Annotated[
        Path | None, typer.Option("--registry", help="Custom Model Zoo registry.json path.")
    ] = None,
) -> None:
    """Run multi-stage physical, kinematic, mesh, collision, and render checks on Zoo models."""
    try:
        reg = load_registry(registry)
        if stage is not None and stage not in _BENCHMARK_STAGES:
            raise RobotDiffError(
                f"Unsupported --stage {stage}; expected a multiple of 50 from 50 to 500"
            )
        if model_ids:
            entries = [get_model(reg, mid)[0] for mid in model_ids]
        else:
            entries = search_models(reg, category=category, fmt=format_type)
            if not all_models and stage is None and model_ids is None:
                entries = entries[:25]
            elif stage is not None:
                entries = entries[:stage]
    except RobotDiffError as exc:
        Console(stderr=True).print(f"[bold red]Error:[/] {exc}")
        raise typer.Exit(code=2) from exc

    cache = ModelCache(
        cache_dir=cache_dir,
        staging_dir=staging_dir,
        max_cache_mb=max_cache_mb,
        timeout_seconds=timeout,
        strict_storage_limit=True if strict_storage else None,
        allow_restricted_downloads=accept_restricted_license,
    )
    summary = _run_zoo_validation(
        reg=reg,
        entries=entries,
        cache=cache,
        format_type=format_type,
        all_formats=all_formats,
        offline=offline,
        render_enabled=not no_render,
        timeout=timeout,
        memory_mib=memory_mib,
        update_registry=update_registry,
    )
    if json_out or output is not None:
        _write_json(summary, output=output)
        if not json_out and output is not None:
            Console().print(f"Wrote validation results to {output}")
        return
    _print_validation_summary(summary)


def benchmark_command(
    stage: Annotated[
        int | None,
        typer.Option("--stage", help="Run Zoo benchmark stage: 50, 100, ..., 500."),
    ] = None,
    all_models: Annotated[
        bool, typer.Option("--all", help="Benchmark every model in the registry.")
    ] = False,
    category: Annotated[str | None, typer.Option("--category", help="Filter by category.")] = None,
    format_type: Annotated[
        str | None, typer.Option("--format-type", help="Filter by representation format.")
    ] = None,
    all_formats: Annotated[
        bool, typer.Option("--all-formats", help="Benchmark all representations per robot.")
    ] = False,
    limit: Annotated[
        int | None, typer.Option("--limit", min=1, help="Custom limit on physical models tested.")
    ] = None,
    cache_dir: Annotated[
        Path | None, typer.Option("--cache-dir", help="Override Model Zoo cache directory.")
    ] = None,
    staging_dir: Annotated[
        Path | None,
        typer.Option("--staging-dir", help="Transient download staging directory."),
    ] = None,
    offline: Annotated[
        bool, typer.Option("--offline", help="Run offline against cached models only.")
    ] = False,
    no_render: Annotated[
        bool, typer.Option("--no-render", help="Skip headless PNG render check.")
    ] = False,
    timeout: Annotated[
        int, typer.Option("--timeout", min=5, help="Per-model worker timeout in seconds.")
    ] = 120,
    memory_mib: Annotated[
        int | None, typer.Option("--memory-mib", min=128, help="Optional POSIX worker RLIMIT_AS.")
    ] = None,
    max_cache_mb: Annotated[
        int | None, typer.Option("--max-cache-mb", min=0, help="LRU cache cap in MiB.")
    ] = None,
    strict_storage: Annotated[
        bool,
        typer.Option("--strict-storage", help="Require bounded staging FS or stream limit."),
    ] = False,
    accept_restricted_license: Annotated[
        bool,
        typer.Option(
            "--accept-restricted-license",
            help="Permit download of terms-restricted upstream assets (never redistributes).",
        ),
    ] = False,
    output: Annotated[
        Path | None, typer.Option("--output", "-o", help="Write machine-readable JSON results.")
    ] = None,
    update_registry: Annotated[
        bool, typer.Option("--update-registry", help="Update registry JSON with benchmark results.")
    ] = False,
    json_out: Annotated[bool, typer.Option("--json", help="Emit JSON output.")] = False,
    registry: Annotated[
        Path | None, typer.Option("--registry", help="Custom Model Zoo registry.json path.")
    ] = None,
) -> None:
    """Run reproducible Model Zoo benchmarks in 50-model increments."""
    try:
        reg = load_registry(registry)
        if stage is not None and stage not in _BENCHMARK_STAGES:
            raise RobotDiffError(
                f"Unsupported --stage {stage}; expected a multiple of 50 from 50 to 500"
            )
        entries = search_models(reg, category=category, fmt=format_type)
        if limit is not None:
            entries = entries[:limit]
        elif stage is not None:
            entries = entries[:stage]
        elif not all_models and len(entries) > 100:
            entries = entries[:100]
    except RobotDiffError as exc:
        Console(stderr=True).print(f"[bold red]Error:[/] {exc}")
        raise typer.Exit(code=2) from exc

    cache = ModelCache(
        cache_dir=cache_dir,
        staging_dir=staging_dir,
        max_cache_mb=max_cache_mb,
        timeout_seconds=timeout,
        strict_storage_limit=True if strict_storage else None,
        allow_restricted_downloads=accept_restricted_license,
    )
    summary = _run_zoo_validation(
        reg=reg,
        entries=entries,
        cache=cache,
        format_type=format_type,
        all_formats=all_formats,
        offline=offline,
        render_enabled=not no_render,
        timeout=timeout,
        memory_mib=memory_mib,
        update_registry=update_registry,
    )
    if json_out or output is not None:
        _write_json(summary, output=output)
        if not json_out and output is not None:
            Console().print(f"Wrote benchmark results to {output}")
        return
    _print_validation_summary(summary)


def _print_validation_summary(summary: dict[str, Any]) -> None:
    counts = summary["counts"]
    tbl = Table(title="Model Zoo Benchmark Summary", box=box.ROUNDED, show_header=True)
    tbl.add_column("Metric", style="bold")
    tbl.add_column("Count", justify="right")
    for key in (
        "unique_physical_robots",
        "total_representations",
        "successfully_downloaded",
        "successfully_parsed",
        "fully_validated",
        "partially_supported",
        "unsupported",
        "upstream_invalid",
        "unresolved",
        "licensing_blockers",
    ):
        tbl.add_row(key.replace("_", " ").title(), str(counts[key]))
    Console().print(tbl)
