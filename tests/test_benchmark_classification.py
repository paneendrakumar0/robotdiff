"""Benchmark classifications must not inflate compatibility rates."""

import importlib.util
from pathlib import Path


def _classify():
    path = Path(__file__).resolve().parents[1] / "scripts" / "normalize_benchmark.py"
    spec = importlib.util.spec_from_file_location("normalize_benchmark", path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.classify


def test_macro_library_and_missing_argument_are_not_parser_failures() -> None:
    classify = _classify()
    macro = {"model": "urdf/inc/arm_macro.xacro"}
    assert classify(macro, {"error": "No robot links; this file is not a standalone model"})[0] == (
        "EXPECTED_NON_STANDALONE"
    )
    top_level = {"model": "urdf/arm.xacro"}
    assert classify(top_level, {"error": "Undefined xacro arg 'robot_model'"})[0] == (
        "MISSING_DEPENDENCY"
    )
    assert classify(top_level, None)[0] == "NOT_RUN"


def test_closed_loop_usd_is_unsupported_even_when_rendered() -> None:
    classify = _classify()
    item = {"model": "boxes_fourbar.usda"}
    measured = {
        "parse_success": True,
        "render_success": True,
        "warnings": ["ParseWarning(code='unsupported_closed_loop_articulation')"],
    }
    assert classify(item, measured)[0] == "UNSUPPORTED"
    measured["warnings"] = ["ParseWarning(code='unsupported_multi_parent_articulation')"]
    assert classify(item, measured)[0] == "UNSUPPORTED"
