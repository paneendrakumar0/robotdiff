"""Registry loader, search, lookup, and duplicate detection for RobotDiff Model Zoo."""

from __future__ import annotations

import json
from dataclasses import dataclass
from importlib.resources import files
from pathlib import Path
from typing import Any

from robotdiff.exceptions import RobotDiffError
from robotdiff.zoo.schema import (
    DESCRIPTION_FORMATS,
    ModelRegistry,
    ModelRepresentation,
    ZooModelEntry,
    validate_model_entries,
    validate_registry_schema,
)


@dataclass(slots=True)
class ResolvedModelRef:
    """Parsed `model:<id>[@fmt]` / `zoo:<id>[@fmt]` or bare Zoo reference."""

    model_id: str
    fmt: str | None = None
    explicit_prefix: bool = False


def get_default_registry_path() -> Path:
    """Locate the packaged Model Zoo metadata JSON file."""
    traversable = files("robotdiff.zoo").joinpath("data").joinpath("registry.json")
    return Path(str(traversable))


def load_registry(path: str | Path | None = None) -> ModelRegistry:
    """Load and validate a Model Zoo registry JSON document."""
    if path is None:
        raw_text = (
            files("robotdiff.zoo")
            .joinpath("data")
            .joinpath("registry.json")
            .read_text(encoding="utf-8")
        )
        source_path: Path | None = get_default_registry_path()
    else:
        source_path = Path(path)
        if not source_path.is_file():
            raise RobotDiffError(f"Model registry file does not exist: '{source_path}'")
        raw_text = source_path.read_text(encoding="utf-8")

    try:
        raw_data = json.loads(raw_text)
    except json.JSONDecodeError as exc:
        raise RobotDiffError(f"Invalid JSON in Model Zoo registry '{source_path}': {exc}") from exc

    errors = validate_registry_schema(raw_data)
    if errors:
        preview = "; ".join(errors[:5])
        raise RobotDiffError(f"Model Zoo registry schema validation failed: {preview}")

    registry = ModelRegistry.from_dict(raw_data, source_path=source_path)
    dup_issues = detect_registry_duplicates(registry)
    if dup_issues:
        preview = "; ".join(dup_issues[:5])
        raise RobotDiffError(f"Model Zoo registry duplicate check failed: {preview}")
    return registry


def save_registry(registry: ModelRegistry, path: str | Path | None = None) -> Path:
    """Validate and persist a Model Zoo registry JSON document."""
    dup_issues = detect_registry_duplicates(registry)
    if dup_issues:
        raise RobotDiffError(f"Refusing to save registry with duplicates: {dup_issues[0]}")
    for model in registry.models:
        model.refresh_summary_fields()
    payload = registry.to_dict()
    schema_errors = validate_registry_schema(payload)
    if schema_errors:
        raise RobotDiffError(f"Refusing to save invalid registry: {schema_errors[0]}")

    target = Path(path) if path is not None else get_default_registry_path()
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    return target


def detect_registry_duplicates(registry: ModelRegistry) -> list[str]:
    """Return duplicate identity or duplicate upstream entry-point diagnostics."""
    return validate_model_entries(registry.models)


def parse_model_ref(spec: str) -> ResolvedModelRef | None:
    """Parse `zoo:<id>[@fmt]`, `model:<id>[@fmt]`, or bare `<id>[@fmt]`."""
    raw = spec.strip()
    if not raw:
        return None
    explicit_prefix = False
    body = raw
    for prefix in ("zoo:", "model:"):
        if raw.lower().startswith(prefix):
            explicit_prefix = True
            body = raw[len(prefix) :].strip()
            break

    if not body:
        return None
    if not explicit_prefix and any(sep in body for sep in ("/", "\\")):
        return None
    if not explicit_prefix and ":" in body:
        return None

    fmt: str | None = None
    model_id = body
    if "@" in body:
        model_id, raw_fmt = body.rsplit("@", 1)
        fmt_lower = raw_fmt.strip().lower()
        if fmt_lower in DESCRIPTION_FORMATS or explicit_prefix:
            fmt = fmt_lower
        else:
            return None

    if not model_id:
        return None
    return ResolvedModelRef(model_id=model_id, fmt=fmt, explicit_prefix=explicit_prefix)


def get_model(
    registry: ModelRegistry,
    identifier: str,
    *,
    fmt: str | None = None,
) -> tuple[ZooModelEntry, ModelRepresentation]:
    """Resolve a model ID (or rep ID / `zoo:<id>@fmt`) to `(ZooModelEntry, ModelRepresentation)`."""
    parsed = parse_model_ref(identifier)
    lookup_id = parsed.model_id if parsed is not None else identifier.strip()
    chosen_fmt = fmt or (parsed.fmt if parsed is not None else None)

    for model in registry.models:
        if model.id == lookup_id:
            return model, model.get_representation(fmt=chosen_fmt)
        for rep in model.representations:
            if rep.id == lookup_id:
                return model, rep

    raise RobotDiffError(f"Model '{identifier}' was not found in the Model Zoo registry")


def search_models(
    registry: ModelRegistry,
    query: str = "",
    *,
    category: str | None = None,
    fmt: str | None = None,
    ecosystem: str | None = None,
    status: str | None = None,
    redistribution_only: bool = False,
) -> list[ZooModelEntry]:
    """Filter Model Zoo entries by free-text query, category, format, ecosystem, or status."""
    terms = [tok for tok in query.strip().lower().split() if tok]
    results: list[ZooModelEntry] = []

    for model in registry.models:
        if category and model.category != category:
            continue
        if status and str(model.validation_status) != status:
            continue
        if fmt and not any(r.format == fmt for r in model.representations):
            continue
        if ecosystem and not any(r.source_ecosystem == ecosystem for r in model.representations):
            continue
        if redistribution_only and not any(
            r.redistribution_allowed for r in model.representations
        ):
            continue

        if terms:
            haystack = " ".join(
                [
                    model.id,
                    model.name,
                    model.manufacturer,
                    model.category,
                    model.description,
                    " ".join(model.variants),
                    " ".join(r.source_ecosystem for r in model.representations),
                    " ".join(r.format for r in model.representations),
                    " ".join(r.repository for r in model.representations),
                ]
            ).lower()
            if not all(term in haystack for term in terms):
                continue

        results.append(model)

    return results


def summarize_registry(registry: ModelRegistry) -> dict[str, Any]:
    """Compute detailed counts separating physical models, representations, and blockers."""
    summary = registry.compute_summary()
    redistribution_clear = 0
    licensing_blockers = 0
    multi_format_models = 0

    for model in registry.models:
        if len({r.format for r in model.representations}) > 1:
            multi_format_models += 1
        if all(r.redistribution_allowed for r in model.representations):
            redistribution_clear += 1
        else:
            licensing_blockers += 1

    summary["multi_format_physical_robots"] = multi_format_models
    summary["redistribution_clear_models"] = redistribution_clear
    summary["licensing_blocker_models"] = licensing_blockers
    return summary
