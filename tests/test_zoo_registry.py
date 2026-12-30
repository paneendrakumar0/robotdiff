"""Tests for Model Zoo registry schema, lookup, search, and duplicate detection."""

from __future__ import annotations

import copy
import json
from pathlib import Path

import pytest

from robotdiff.exceptions import RobotDiffError
from robotdiff.zoo import (
    DESCRIPTION_FORMATS,
    SOURCE_ECOSYSTEMS,
    ZooModelEntry,
    classify_license,
    detect_registry_duplicates,
    get_model,
    load_registry,
    parse_model_ref,
    save_registry,
    search_models,
    summarize_registry,
    validate_against_jsonschema,
    validate_registry_schema,
)


def test_bundled_registry_counts_schema_and_uniqueness() -> None:
    reg = load_registry()
    assert 400 <= len(reg.models) <= 500
    assert len(reg.models) == 500

    summary = summarize_registry(reg)
    assert summary["unique_physical_robots"] == len(reg.models)
    assert summary["total_representations"] >= summary["unique_physical_robots"]
    assert summary["multi_format_physical_robots"] > 0
    assert set(summary["ecosystems"].keys()) == set(SOURCE_ECOSYSTEMS)
    assert set(summary["formats"].keys()) <= set(DESCRIPTION_FORMATS)
    assert detect_registry_duplicates(reg) == []

    ids = {model.id for model in reg.models}
    assert "so_arm101" not in ids
    assert "realsense_d435i" not in ids
    so101 = next(model for model in reg.models if model.id == "the_robot_studio_so101")
    assert len(so101.representations) == 4

    excluded = json.loads(Path("validation/zoo_excluded_nonrobots.json").read_text())
    assert excluded["excluded_count"] == 10
    assert ids.isdisjoint({item["entry"]["id"] for item in excluded["excluded"]})

    payload = reg.to_dict()
    assert validate_registry_schema(payload) == []
    assert validate_against_jsonschema(payload) == []


def test_registry_duplicate_detection_rejects_physical_and_entry_duplicates() -> None:
    reg = load_registry()
    dup_phys = copy.deepcopy(reg.models[0].to_dict())
    dup_phys["id"] = "duplicate_physical_robot"
    dup_phys["representations"][0]["id"] = "duplicate_physical_robot__urdf"
    dup_phys["representations"][0]["entry_point"] = "other/entry.urdf"

    bad = reg.to_dict()
    bad["models"].append(dup_phys)
    bad["summary"]["unique_physical_robots"] += 1
    bad["summary"]["total_representations"] += len(dup_phys["representations"])

    with pytest.raises(RobotDiffError):
        reg_bad = reg.from_dict(bad)
        issues = detect_registry_duplicates(reg_bad)
        assert any("Duplicate physical robot" in msg for msg in issues)
        raise RobotDiffError(issues[0])

    # Same physical robot name changed, but identical upstream entry point must fail too
    dup_src = copy.deepcopy(reg.models[0].to_dict())
    dup_src["id"] = "renamed_duplicate_source"
    dup_src["name"] = "Unique Synthetic Alias"
    dup_src["representations"] = [copy.deepcopy(reg.models[0].representations[0].to_dict())]
    dup_src["representations"][0]["id"] = "renamed_duplicate_source__rep"
    issues_src = detect_registry_duplicates(
        reg.from_dict(
            {
                "schema_version": "1.0",
                "registry_version": "1.0",
                "generated_at": "2026-12-27T00:00:00Z",
                "summary": {"unique_physical_robots": 2, "total_representations": 2},
                "models": [
                    {
                        **reg.models[0].to_dict(),
                        "representations": [reg.models[0].representations[0].to_dict()],
                    },
                    dup_src,
                ],
            }
        )
    )
    assert any("Duplicate upstream entry point" in msg for msg in issues_src)

    # A parameterized Xacro can describe genuinely different hardware.
    parameterized = copy.deepcopy(dup_src)
    parameterized["representations"][0]["format"] = "xacro"
    parameterized["representations"][0]["dependencies"]["xacro_args"] = {
        "robot_type": "Rizon10"
    }
    first = copy.deepcopy(reg.models[0].to_dict())
    first["representations"] = [copy.deepcopy(reg.models[0].representations[0].to_dict())]
    first["representations"][0]["format"] = "xacro"
    first["representations"][0]["dependencies"]["xacro_args"] = {
        "robot_type": "Enlight-L"
    }
    variants = reg.from_dict({
        "schema_version": "1.0", "registry_version": "1.0",
        "generated_at": "2026-12-27T00:00:00Z",
        "models": [first, parameterized],
    })
    assert detect_registry_duplicates(variants) == []


def test_parse_model_ref_get_model_and_search_filters(tmp_path: Path) -> None:
    ref = parse_model_ref("zoo:franka_emika_panda@mjcf")
    assert ref is not None
    assert ref.model_id == "franka_emika_panda"
    assert ref.fmt == "mjcf"
    assert ref.explicit_prefix is True

    assert parse_model_ref("examples/six_dof_arm/v1.urdf") is None

    reg = load_registry()
    entry, rep = get_model(reg, "zoo:franka_emika_panda@mjcf")
    assert entry.id == "franka_emika_panda"
    assert rep.format == "mjcf"

    mjcf_models = search_models(reg, "panda", fmt="mjcf")
    assert any(m.id == "franka_emika_panda" for m in mjcf_models)

    clear_only = search_models(reg, redistribution_only=True)
    assert clear_only
    assert all(any(r.redistribution_allowed for r in m.representations) for m in clear_only)

    # Save & reload custom registry copy without touching packaged registry.json
    custom_reg_path = tmp_path / "custom_registry.json"
    mini = reg.from_dict(
        {
            "schema_version": "1.0",
            "registry_version": "1.0",
            "generated_at": "2026-12-27T00:00:00Z",
            "summary": {},
            "models": [entry.to_dict()],
        }
    )
    save_registry(mini, custom_reg_path)
    reloaded = load_registry(custom_reg_path)
    assert len(reloaded.models) == 1
    assert isinstance(reloaded.models[0], ZooModelEntry)


def test_invalid_schema_and_license_classification(tmp_path: Path) -> None:
    bad_file = tmp_path / "bad_registry.json"
    bad_file.write_text(json.dumps({"schema_version": "2.0", "models": []}), encoding="utf-8")
    with pytest.raises(RobotDiffError):
        load_registry(bad_file)

    spdx, allowed, blocker = classify_license("BSD 3-Clause")
    assert spdx == "BSD-3-Clause"
    assert allowed is True
    assert blocker is None

    na_spdx, na_allowed, na_blocker = classify_license("NOASSERTION")
    assert na_spdx == "NOASSERTION"
    assert na_allowed is False
    assert na_blocker is not None

    nc_spdx, nc_allowed, nc_blocker = classify_license("CC-BY-NC-4.0")
    assert nc_spdx == "CC-BY-NC-4.0"
    assert nc_allowed is False
    assert nc_blocker is not None

    clear_spdx, clear_allowed, clear_blocker = classify_license("BSD 3-Clause Clear")
    assert clear_spdx == "BSD-3-Clause-Clear"
    assert clear_allowed is True
    assert clear_blocker is None

    gpl_spdx, gpl_allowed, gpl_blocker = classify_license("GPLv3")
    assert gpl_spdx == "GPL-3.0"
    assert gpl_allowed is True
    assert gpl_blocker is None

    reg = load_registry()
    summary = summarize_registry(reg)
    assert summary["licensing_blocker_models"] == 41
    for m in reg.models:
        for r in m.representations:
            assert r.description_license is not None
            if not r.auto_download_allowed:
                assert r.redistribution_allowed is False
                assert r.download_restriction or r.license_blocker
