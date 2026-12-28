"""Dataclasses, schema validation, and license metadata helpers for Model Zoo."""

from __future__ import annotations

import json
import re
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
from importlib.resources import files
from pathlib import Path, PurePosixPath
from typing import Any

from robotdiff.exceptions import RobotDiffError
from robotdiff.models import _StrEnum

ROBOT_CATEGORIES: tuple[str, ...] = (
    "industrial_manipulator",
    "manipulator",
    "humanoid",
    "quadruped",
    "mobile_robot",
    "mobile_manipulator",
    "robotic_hand",
    "drone",
    "autonomous_vehicle",
    "legged_wheeled",
    "simulation_benchmark",
    "educational",
)

SOURCE_ECOSYSTEMS: tuple[str, ...] = (
    "robot_descriptions",
    "mujoco_menagerie",
    "ros_industrial",
    "gazebo_fuel",
    "nvidia_isaac_sim",
    "drake_models",
    "example_robot_data",
    "manufacturer_repo",
    "university_lab",
)

DESCRIPTION_FORMATS: tuple[str, ...] = ("urdf", "xacro", "mjcf", "sdf", "usd")

SUPPORTED_OPERATIONS_ORDER: tuple[str, ...] = (
    "parse",
    "audit",
    "fk",
    "jacobian",
    "gravity",
    "collision",
    "render",
    "impact",
    "diff",
)


class ValidationStatus(_StrEnum):
    """Measured validation status for a Model Zoo representation or model."""

    PASSED = "passed"
    PARTIALLY_SUPPORTED = "partially_supported"
    UNSUPPORTED = "unsupported"
    UPSTREAM_INVALID = "upstream_invalid"
    UNRESOLVED = "unresolved"
    NOT_RUN = "not_run"


class CheckOutcome(_StrEnum):
    """Outcome for an individual Model Zoo validation check."""

    PASSED = "passed"
    PARTIAL = "partial"
    FAILED = "failed"
    SKIPPED = "skipped"
    NOT_APPLICABLE = "not_applicable"
    NOT_RUN = "not_run"


_ID_RE = re.compile(r"^[a-z0-9][a-z0-9_-]*$")
_GIT_SHA_RE = re.compile(r"^[0-9a-f]{40}$")
_SHA256_RE = re.compile(r"^[0-9a-f]{64}$")

_PERMISSIVE_OR_NOTICE_SPDX = frozenset(
    {
        "MIT",
        "BSD-2-Clause",
        "BSD-3-Clause",
        "BSD-3-Clause-Clear",
        "Apache-2.0",
        "ISC",
        "Zlib",
        "CC0-1.0",
        "CC-BY-3.0",
        "CC-BY-4.0",
        "CC-BY-SA-4.0",
        "GPL-2.0",
        "GPL-2.0-only",
        "GPL-2.0-or-later",
        "GPL-3.0",
        "GPL-3.0-only",
        "GPL-3.0-or-later",
        "LGPL-2.1",
        "LGPL-2.1-or-later",
        "LGPL-3.0",
        "LGPL-3.0-only",
        "LGPL-3.0-or-later",
        "MPL-2.0",
        "Unlicense",
    }
)

_LICENSE_ALIASES: dict[str, str] = {
    "mit": "MIT",
    "mit license": "MIT",
    "bsd": "BSD-3-Clause",
    "bsd-3": "BSD-3-Clause",
    "bsd-3-clause": "BSD-3-Clause",
    "bsd 3-clause": "BSD-3-Clause",
    "bsd 3-clause license": "BSD-3-Clause",
    "3-clause bsd": "BSD-3-Clause",
    "new bsd": "BSD-3-Clause",
    "modified bsd": "BSD-3-Clause",
    "bsd-2-clause": "BSD-2-Clause",
    "bsd 2-clause": "BSD-2-Clause",
    "2-clause bsd": "BSD-2-Clause",
    "bsd-3-clause-clear": "BSD-3-Clause-Clear",
    "bsd 3-clause clear": "BSD-3-Clause-Clear",
    "bsd 3-clause clear license": "BSD-3-Clause-Clear",
    "apache-2.0": "Apache-2.0",
    "apache 2.0": "Apache-2.0",
    "apache license 2.0": "Apache-2.0",
    "apache2.0": "Apache-2.0",
    "apache2": "Apache-2.0",
    "apachev2": "Apache-2.0",
    "asl 2.0": "Apache-2.0",
    "creative commons zero v1.0 universal": "CC0-1.0",
    "cc0": "CC0-1.0",
    "cc0-1.0": "CC0-1.0",
    "creative commons attribution 4.0 international": "CC-BY-4.0",
    "cc-by-4.0": "CC-BY-4.0",
    "cc-by-3.0": "CC-BY-3.0",
    "cc-by-sa-4.0": "CC-BY-SA-4.0",
    "creative commons attribution-sharealike 4.0 international": "CC-BY-SA-4.0",
    "gpl-3.0": "GPL-3.0",
    "gpl3": "GPL-3.0",
    "gplv3": "GPL-3.0",
    "gplv2": "GPL-2.0",
    "lgpl-3.0": "LGPL-3.0",
    "lgplv3": "LGPL-3.0",
    "lgpl-2.1": "LGPL-2.1",
}


def classify_license(raw_license: str | None) -> tuple[str, bool, str | None]:
    """Normalize an upstream license string and classify redistribution permission."""
    cleaned = (raw_license or "").strip()
    if not cleaned or cleaned.upper() in {"NOASSERTION", "UNKNOWN", "NONE", "TODO"}:
        label = cleaned if cleaned else "NOASSERTION"
        return (
            label,
            False,
            "Upstream license is unspecified (NOASSERTION/None); per-asset review required",
        )

    lower = cleaned.lower()
    if (
        "non commercial" in lower
        or "non-commercial" in lower
        or "noncommercial" in lower
        or "cc-by-nc" in lower
        or "by-nc" in lower
    ):
        return (
            cleaned,
            False,
            f"Upstream license '{cleaned}' contains non-commercial restriction",
        )
    if (
        "no derivatives" in lower
        or "noderivatives" in lower
        or "cc-by-nd" in lower
        or "by-nd" in lower
    ):
        return (
            cleaned,
            False,
            f"Upstream license '{cleaned}' contains no-derivatives restriction",
        )
    if "proprietary" in lower or "nvidia" in lower or "eula" in lower or "t&c" in lower:
        return (
            cleaned,
            False,
            f"Upstream license '{cleaned}' has proprietary/EULA terms",
        )

    normalized = _LICENSE_ALIASES.get(lower, cleaned)
    if normalized in _PERMISSIVE_OR_NOTICE_SPDX:
        return normalized, True, None

    return (
        normalized,
        False,
        f"Unclassified license identifier '{cleaned}'; manual verification required",
    )


def validate_safe_relative_path(raw: str, *, field_name: str = "path") -> str:
    """Validate that a relative POSIX path stays strictly inside its cache root."""
    cleaned = raw.strip()
    if not cleaned or cleaned.startswith("/") or "\\" in cleaned:
        raise RobotDiffError(f"Unsafe relative {field_name} '{raw}'")
    if len(cleaned) >= 2 and cleaned[0].isalpha() and cleaned[1] == ":":
        raise RobotDiffError(f"Drive prefix disallowed in {field_name} '{raw}'")
    posix = PurePosixPath(cleaned)
    if posix.is_absolute() or ".." in posix.parts or "." in posix.parts:
        raise RobotDiffError(f"Traversal segments disallowed in {field_name} '{raw}'")
    return posix.as_posix()


@dataclass(slots=True)
class DependencySpec:
    """External package, Xacro argument, and include dependencies for a representation."""

    ros_packages: list[str] = field(default_factory=list)
    package_map: dict[str, str] = field(default_factory=dict)
    xacro_args: dict[str, str] = field(default_factory=dict)
    external_includes: list[str] = field(default_factory=list)
    python_extras: list[str] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return {
            "ros_packages": list(self.ros_packages),
            "package_map": dict(self.package_map),
            "xacro_args": dict(self.xacro_args),
            "external_includes": list(self.external_includes),
            "python_extras": list(self.python_extras),
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> DependencySpec:
        return cls(
            ros_packages=[str(x) for x in data.get("ros_packages", [])],
            package_map={str(k): str(v) for k, v in dict(data.get("package_map", {})).items()},
            xacro_args={str(k): str(v) for k, v in dict(data.get("xacro_args", {})).items()},
            external_includes=[str(x) for x in data.get("external_includes", [])],
            python_extras=[str(x) for x in data.get("python_extras", [])],
        )


@dataclass(slots=True)
class IntegrityInfo:
    """Pinned revision and optional verified cryptographic file hashes."""

    revision: str
    entry_sha256: str | None = None
    archive_sha256: str | None = None
    verified_bytes: int | None = None

    def to_dict(self) -> dict[str, Any]:
        return {
            "revision": self.revision,
            "entry_sha256": self.entry_sha256,
            "archive_sha256": self.archive_sha256,
            "verified_bytes": self.verified_bytes,
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> IntegrityInfo:
        vbytes = data.get("verified_bytes")
        return cls(
            revision=str(data["revision"]),
            entry_sha256=data.get("entry_sha256"),
            archive_sha256=data.get("archive_sha256"),
            verified_bytes=int(vbytes) if vbytes is not None else None,
        )


@dataclass(slots=True)
class ValidationChecks:
    """Per-capability check outcomes for a validated model representation."""

    parse: CheckOutcome = CheckOutcome.NOT_RUN
    hierarchy: CheckOutcome = CheckOutcome.NOT_RUN
    joint_limits: CheckOutcome = CheckOutcome.NOT_RUN
    mass_inertia: CheckOutcome = CheckOutcome.NOT_RUN
    meshes: CheckOutcome = CheckOutcome.NOT_RUN
    fk: CheckOutcome = CheckOutcome.NOT_RUN
    jacobian: CheckOutcome = CheckOutcome.NOT_RUN
    gravity: CheckOutcome = CheckOutcome.NOT_RUN
    collision: CheckOutcome = CheckOutcome.NOT_RUN
    render: CheckOutcome = CheckOutcome.NOT_RUN
    impact: CheckOutcome = CheckOutcome.NOT_RUN

    def to_dict(self) -> dict[str, str]:
        return {
            "parse": str(self.parse),
            "hierarchy": str(self.hierarchy),
            "joint_limits": str(self.joint_limits),
            "mass_inertia": str(self.mass_inertia),
            "meshes": str(self.meshes),
            "fk": str(self.fk),
            "jacobian": str(self.jacobian),
            "gravity": str(self.gravity),
            "collision": str(self.collision),
            "render": str(self.render),
            "impact": str(self.impact),
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> ValidationChecks:
        return cls(
            parse=CheckOutcome(str(data.get("parse", CheckOutcome.NOT_RUN))),
            hierarchy=CheckOutcome(str(data.get("hierarchy", CheckOutcome.NOT_RUN))),
            joint_limits=CheckOutcome(str(data.get("joint_limits", CheckOutcome.NOT_RUN))),
            mass_inertia=CheckOutcome(str(data.get("mass_inertia", CheckOutcome.NOT_RUN))),
            meshes=CheckOutcome(str(data.get("meshes", CheckOutcome.NOT_RUN))),
            fk=CheckOutcome(str(data.get("fk", CheckOutcome.NOT_RUN))),
            jacobian=CheckOutcome(str(data.get("jacobian", CheckOutcome.NOT_RUN))),
            gravity=CheckOutcome(str(data.get("gravity", CheckOutcome.NOT_RUN))),
            collision=CheckOutcome(str(data.get("collision", CheckOutcome.NOT_RUN))),
            render=CheckOutcome(str(data.get("render", CheckOutcome.NOT_RUN))),
            impact=CheckOutcome(str(data.get("impact", CheckOutcome.NOT_RUN))),
        )


@dataclass(slots=True)
class ValidationMetrics:
    """Measured structural, kinematic, and execution metrics from model validation."""

    links: int | None = None
    joints: int | None = None
    actuated_dof: int | None = None
    total_mass_kg: float | None = None
    com_world_m: list[float] | None = None
    reach_mm: float | None = None
    missing_mesh_count: int = 0
    warning_count: int = 0
    error_count: int = 0
    execution_seconds: float | None = None

    def to_dict(self) -> dict[str, Any]:
        return {
            "links": self.links,
            "joints": self.joints,
            "actuated_dof": self.actuated_dof,
            "total_mass_kg": self.total_mass_kg,
            "com_world_m": list(self.com_world_m) if self.com_world_m is not None else None,
            "reach_mm": self.reach_mm,
            "missing_mesh_count": self.missing_mesh_count,
            "warning_count": self.warning_count,
            "error_count": self.error_count,
            "execution_seconds": self.execution_seconds,
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> ValidationMetrics:
        com = data.get("com_world_m")
        return cls(
            links=data.get("links"),
            joints=data.get("joints"),
            actuated_dof=data.get("actuated_dof"),
            total_mass_kg=data.get("total_mass_kg"),
            com_world_m=[float(x) for x in com] if com is not None else None,
            reach_mm=data.get("reach_mm"),
            missing_mesh_count=int(data.get("missing_mesh_count", 0)),
            warning_count=int(data.get("warning_count", 0)),
            error_count=int(data.get("error_count", 0)),
            execution_seconds=data.get("execution_seconds"),
        )


@dataclass(slots=True)
class RepresentationValidation:
    """Validation status, per-check results, metrics, and supported operations."""

    status: ValidationStatus = ValidationStatus.NOT_RUN
    reason: str | None = None
    checks: ValidationChecks = field(default_factory=ValidationChecks)
    metrics: ValidationMetrics = field(default_factory=ValidationMetrics)
    supported_operations: list[str] = field(default_factory=list)
    tested_at: str | None = None

    def to_dict(self) -> dict[str, Any]:
        return {
            "status": str(self.status),
            "reason": self.reason,
            "checks": self.checks.to_dict(),
            "metrics": self.metrics.to_dict(),
            "supported_operations": list(self.supported_operations),
            "tested_at": self.tested_at,
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> RepresentationValidation:
        return cls(
            status=ValidationStatus(str(data.get("status", ValidationStatus.NOT_RUN))),
            reason=data.get("reason"),
            checks=ValidationChecks.from_dict(data.get("checks", {})),
            metrics=ValidationMetrics.from_dict(data.get("metrics", {})),
            supported_operations=[str(x) for x in data.get("supported_operations", [])],
            tested_at=data.get("tested_at"),
        )


@dataclass(slots=True)
class ModelRepresentation:
    """Single description format entry (URDF/Xacro/MJCF/SDF/USD) for a physical robot."""

    id: str
    format: str
    source_ecosystem: str
    source_type: str
    repository: str
    revision: str
    entry_point: str
    asset_dirs: list[str] = field(default_factory=list)
    dependencies: DependencySpec = field(default_factory=DependencySpec)
    license: str = "NOASSERTION"
    asset_license: str = "NOASSERTION"
    redistribution_allowed: bool = False
    license_blocker: str | None = None
    description_license: str | None = None
    visual_mesh_license: str | None = None
    collision_mesh_license: str | None = None
    texture_license: str | None = None
    attribution_notice: str | None = None
    usage_restrictions: str | None = None
    auto_download_allowed: bool = True
    download_restriction: str | None = None
    dof: int | None = None
    variant: str | None = None
    integrity: IntegrityInfo | None = None
    validation: RepresentationValidation = field(default_factory=RepresentationValidation)

    def __post_init__(self) -> None:
        if self.integrity is None:
            self.integrity = IntegrityInfo(revision=self.revision)

    def to_dict(self) -> dict[str, Any]:
        assert self.integrity is not None
        out: dict[str, Any] = {
            "id": self.id,
            "format": self.format,
            "source_ecosystem": self.source_ecosystem,
            "source_type": self.source_type,
            "repository": self.repository,
            "revision": self.revision,
            "entry_point": self.entry_point,
            "asset_dirs": list(self.asset_dirs),
            "dependencies": self.dependencies.to_dict(),
            "license": self.license,
            "asset_license": self.asset_license,
            "redistribution_allowed": self.redistribution_allowed,
            "license_blocker": self.license_blocker,
            "auto_download_allowed": self.auto_download_allowed,
            "download_restriction": self.download_restriction,
            "dof": self.dof,
            "variant": self.variant,
            "integrity": self.integrity.to_dict(),
            "validation": self.validation.to_dict(),
        }
        for key, val in (
            ("description_license", self.description_license),
            ("visual_mesh_license", self.visual_mesh_license),
            ("collision_mesh_license", self.collision_mesh_license),
            ("texture_license", self.texture_license),
            ("attribution_notice", self.attribution_notice),
            ("usage_restrictions", self.usage_restrictions),
        ):
            if val is not None:
                out[key] = val
        return out

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> ModelRepresentation:
        return cls(
            id=str(data["id"]),
            format=str(data["format"]),
            source_ecosystem=str(data["source_ecosystem"]),
            source_type=str(data["source_type"]),
            repository=str(data["repository"]),
            revision=str(data["revision"]),
            entry_point=str(data["entry_point"]),
            asset_dirs=[str(x) for x in data.get("asset_dirs", [])],
            dependencies=DependencySpec.from_dict(data.get("dependencies", {})),
            license=str(data.get("license", "NOASSERTION")),
            asset_license=str(data.get("asset_license", "NOASSERTION")),
            redistribution_allowed=bool(data.get("redistribution_allowed", False)),
            license_blocker=data.get("license_blocker"),
            description_license=data.get("description_license"),
            visual_mesh_license=data.get("visual_mesh_license"),
            collision_mesh_license=data.get("collision_mesh_license"),
            texture_license=data.get("texture_license"),
            attribution_notice=data.get("attribution_notice"),
            usage_restrictions=data.get("usage_restrictions"),
            auto_download_allowed=bool(data.get("auto_download_allowed", True)),
            download_restriction=data.get("download_restriction"),
            dof=data.get("dof"),
            variant=data.get("variant"),
            integrity=IntegrityInfo.from_dict(data["integrity"]),
            validation=RepresentationValidation.from_dict(data.get("validation", {})),
        )


@dataclass(slots=True)
class ZooModelEntry:
    """Unique physical robot entry holding one or more format representations."""

    id: str
    name: str
    manufacturer: str
    category: str
    dof: int | None
    variants: list[str]
    primary_format: str
    representations: list[ModelRepresentation]
    validation_status: ValidationStatus = ValidationStatus.NOT_RUN
    supported_operations: list[str] = field(default_factory=list)
    description: str = ""

    def get_representation(self, fmt: str | None = None, rep_id: str | None = None) -> (
        ModelRepresentation
    ):
        """Return matching representation by rep_id, format, or primary_format."""
        if rep_id is not None:
            for rep in self.representations:
                if rep.id == rep_id:
                    return rep
            raise RobotDiffError(f"Model '{self.id}' has no representation '{rep_id}'")
        target_fmt = fmt or self.primary_format
        for rep in self.representations:
            if rep.format == target_fmt:
                return rep
        if fmt is None and self.representations:
            return self.representations[0]
        available = ", ".join(r.format for r in self.representations)
        raise RobotDiffError(
            f"Model '{self.id}' has no '{target_fmt}' representation (available: {available})"
        )

    def refresh_summary_fields(self) -> None:
        """Recompute top-level validation_status and supported_operations from representations."""
        priority = {
            ValidationStatus.PASSED: 5,
            ValidationStatus.PARTIALLY_SUPPORTED: 4,
            ValidationStatus.UPSTREAM_INVALID: 3,
            ValidationStatus.UNSUPPORTED: 2,
            ValidationStatus.UNRESOLVED: 1,
            ValidationStatus.NOT_RUN: 0,
        }
        best = max(self.representations, key=lambda r: priority[r.validation.status])
        self.validation_status = best.validation.status
        ops_set: set[str] = set()
        for rep in self.representations:
            ops_set.update(rep.validation.supported_operations)
        self.supported_operations = [op for op in SUPPORTED_OPERATIONS_ORDER if op in ops_set]

    def to_dict(self) -> dict[str, Any]:
        payload: dict[str, Any] = {
            "id": self.id,
            "name": self.name,
            "manufacturer": self.manufacturer,
            "category": self.category,
            "dof": self.dof,
            "variants": list(self.variants),
            "primary_format": self.primary_format,
            "validation_status": str(self.validation_status),
            "supported_operations": list(self.supported_operations),
            "representations": [rep.to_dict() for rep in self.representations],
        }
        if self.description:
            payload["description"] = self.description
        return payload

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> ZooModelEntry:
        return cls(
            id=str(data["id"]),
            name=str(data["name"]),
            manufacturer=str(data["manufacturer"]),
            category=str(data["category"]),
            dof=data.get("dof"),
            variants=[str(x) for x in data.get("variants", [])],
            primary_format=str(data["primary_format"]),
            validation_status=ValidationStatus(
                str(data.get("validation_status", ValidationStatus.NOT_RUN))
            ),
            supported_operations=[str(x) for x in data.get("supported_operations", [])],
            description=str(data.get("description", "")),
            representations=[ModelRepresentation.from_dict(r) for r in data["representations"]],
        )


@dataclass(slots=True)
class ModelRegistry:
    """Root registry document containing curated physical robot entries."""

    schema_version: str
    registry_version: str
    generated_at: str
    models: list[ZooModelEntry]
    source_path: Path | None = None

    def compute_summary(self) -> dict[str, Any]:
        ecosystems: dict[str, int] = {}
        formats: dict[str, int] = {}
        statuses: dict[str, int] = {}
        total_reps = 0
        for model in self.models:
            status_key = str(model.validation_status)
            statuses[status_key] = statuses.get(status_key, 0) + 1
            for rep in model.representations:
                total_reps += 1
                ecosystems[rep.source_ecosystem] = ecosystems.get(rep.source_ecosystem, 0) + 1
                formats[rep.format] = formats.get(rep.format, 0) + 1
        return {
            "unique_physical_robots": len(self.models),
            "total_representations": total_reps,
            "ecosystems": dict(sorted(ecosystems.items())),
            "formats": dict(sorted(formats.items())),
            "statuses": dict(sorted(statuses.items())),
        }

    def to_dict(self) -> dict[str, Any]:
        return {
            "schema_version": self.schema_version,
            "registry_version": self.registry_version,
            "generated_at": self.generated_at,
            "summary": self.compute_summary(),
            "models": [model.to_dict() for model in self.models],
        }

    @classmethod
    def from_dict(
        cls,
        data: Mapping[str, Any],
        *,
        source_path: Path | None = None,
    ) -> ModelRegistry:
        return cls(
            schema_version=str(data["schema_version"]),
            registry_version=str(data["registry_version"]),
            generated_at=str(data["generated_at"]),
            models=[ZooModelEntry.from_dict(m) for m in data["models"]],
            source_path=source_path,
        )


def load_registry_schema() -> dict[str, Any]:
    """Load the bundled JSON Schema Draft 2020-12 for registry validation."""
    raw = files("robotdiff.zoo").joinpath("registry.schema.json").read_text(encoding="utf-8")
    return json.loads(raw)


def validate_registry_schema(data: Mapping[str, Any]) -> list[str]:
    """Validate raw registry JSON structure against the Model Zoo schema."""
    errors: list[str] = []
    required_top = ("schema_version", "registry_version", "generated_at", "summary", "models")
    for key in required_top:
        if key not in data:
            errors.append(f"Missing top-level key '{key}'")
    if errors:
        return errors

    if data.get("schema_version") != "1.0":
        errors.append(f"Expected schema_version '1.0', got {data.get('schema_version')!r}")

    models = data.get("models")
    if not isinstance(models, list):
        errors.append("'models' must be a list")
        return errors

    valid_statuses = {str(s) for s in ValidationStatus}
    for idx, entry in enumerate(models):
        if not isinstance(entry, Mapping):
            errors.append(f"models[{idx}] must be an object")
            continue
        eid = str(entry.get("id", ""))
        if not _ID_RE.match(eid):
            errors.append(f"models[{idx}].id '{eid}' must match ^[a-z0-9][a-z0-9_-]*$")
        if entry.get("category") not in ROBOT_CATEGORIES:
            errors.append(f"models[{idx}] ({eid}): invalid category {entry.get('category')!r}")
        if entry.get("primary_format") not in DESCRIPTION_FORMATS:
            errors.append(
                f"models[{idx}] ({eid}): invalid primary_format {entry.get('primary_format')!r}"
            )
        if entry.get("validation_status") not in valid_statuses:
            errors.append(
                f"models[{idx}] ({eid}): invalid status {entry.get('validation_status')!r}"
            )
        reps = entry.get("representations")
        if not isinstance(reps, list) or not reps:
            errors.append(f"models[{idx}] ({eid}): 'representations' must be a non-empty list")
            continue
        for ridx, rep in enumerate(reps):
            _validate_rep_dict(rep, prefix=f"models[{idx}].representations[{ridx}]", errors=errors)

    summary = data.get("summary")
    if isinstance(summary, Mapping):
        if summary.get("unique_physical_robots") != len(models):
            errors.append(
                "summary.unique_physical_robots does not match len(models) "
                f"({summary.get('unique_physical_robots')} != {len(models)})"
            )
        rep_count = sum(
            len(m.get("representations", [])) for m in models if isinstance(m, Mapping)
        )
        if summary.get("total_representations") != rep_count:
            errors.append(
                "summary.total_representations does not match representation count "
                f"({summary.get('total_representations')} != {rep_count})"
            )

    return errors


def _validate_rep_dict(rep: Any, *, prefix: str, errors: list[str]) -> None:
    if not isinstance(rep, Mapping):
        errors.append(f"{prefix} must be an object")
        return
    req = (
        "id",
        "format",
        "source_ecosystem",
        "source_type",
        "repository",
        "revision",
        "entry_point",
        "asset_dirs",
        "dependencies",
        "license",
        "asset_license",
        "redistribution_allowed",
        "license_blocker",
        "dof",
        "variant",
        "integrity",
        "validation",
    )
    for key in req:
        if key not in rep:
            errors.append(f"{prefix} missing required field '{key}'")
    if rep.get("format") not in DESCRIPTION_FORMATS:
        errors.append(f"{prefix}.format invalid: {rep.get('format')!r}")
    if rep.get("source_ecosystem") not in SOURCE_ECOSYSTEMS:
        errors.append(f"{prefix}.source_ecosystem invalid: {rep.get('source_ecosystem')!r}")
    repo = str(rep.get("repository", ""))
    if not repo.startswith("https://"):
        errors.append(f"{prefix}.repository must use https:// URL, got {repo!r}")
    source_type = rep.get("source_type")
    revision = str(rep.get("revision", ""))
    if source_type == "git" and not _GIT_SHA_RE.match(revision):
        errors.append(f"{prefix}.revision must be a 40-char git SHA, got {revision!r}")
    try:
        validate_safe_relative_path(str(rep.get("entry_point", "")), field_name="entry_point")
        for asset_dir in rep.get("asset_dirs", []):
            validate_safe_relative_path(str(asset_dir), field_name="asset_dir")
    except RobotDiffError as exc:
        errors.append(f"{prefix}: {exc}")

    integ = rep.get("integrity")
    if isinstance(integ, Mapping):
        for hash_key in ("entry_sha256", "archive_sha256"):
            val = integ.get(hash_key)
            if val is not None and not _SHA256_RE.match(str(val)):
                errors.append(f"{prefix}.integrity.{hash_key} invalid sha256: {val!r}")


def validate_against_jsonschema(data: Mapping[str, Any]) -> list[str]:
    """Run jsonschema Draft 2020-12 validation when jsonschema is installed."""
    errors = validate_registry_schema(data)
    if errors:
        return errors
    try:
        import jsonschema  # type: ignore[import-untyped]
    except ImportError:
        return errors
    schema = load_registry_schema()
    validator = jsonschema.Draft202012Validator(schema)
    for err in sorted(validator.iter_errors(data), key=lambda e: list(e.path)):
        path_str = ".".join(str(p) for p in err.path) or "<root>"
        errors.append(f"{path_str}: {err.message}")
    return errors


def canonical_robot_tokens(text: str) -> str:
    """Normalize a manufacturer or model name into a deduplication key."""
    return re.sub(r"[^a-z0-9]+", "", text.lower())


def normalize_repo_url(url: str) -> str:
    """Canonicalize repository URLs for duplicate source detection."""
    return url.strip().rstrip("/").removesuffix(".git").lower()


def validate_model_entries(entries: Sequence[ZooModelEntry]) -> list[str]:
    """Validate duplicate invariants and structural integrity across Zoo entries."""
    issues: list[str] = []
    seen_ids: set[str] = set()
    seen_rep_ids: set[str] = set()
    seen_sources: dict[tuple[str, str, str, tuple[tuple[str, str], ...]], str] = {}
    seen_physical: dict[tuple[str, str], str] = {}

    for entry in entries:
        if entry.id in seen_ids:
            issues.append(f"Duplicate model id '{entry.id}'")
        seen_ids.add(entry.id)

        phys_key = (
            canonical_robot_tokens(entry.manufacturer),
            canonical_robot_tokens(entry.name),
        )
        if phys_key in seen_physical:
            issues.append(
                f"Duplicate physical robot '{entry.manufacturer} {entry.name}': "
                f"'{entry.id}' conflicts with '{seen_physical[phys_key]}'"
            )
        else:
            seen_physical[phys_key] = entry.id

        for rep in entry.representations:
            if rep.id in seen_rep_ids:
                issues.append(f"Duplicate representation id '{rep.id}'")
            seen_rep_ids.add(rep.id)

            src_key = (
                rep.source_type,
                normalize_repo_url(rep.repository),
                rep.entry_point.strip().lstrip("./"),
                tuple(sorted(rep.dependencies.xacro_args.items())),
            )
            if src_key in seen_sources:
                issues.append(
                    f"Duplicate upstream entry point '{src_key[1]}::{src_key[2]}' "
                    f"on '{rep.id}' and '{seen_sources[src_key]}'"
                )
            else:
                seen_sources[src_key] = rep.id

    return issues
