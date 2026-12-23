"""Bounded property tests for malformed inputs across all supported formats."""

from contextlib import suppress
from pathlib import Path

import pytest
from hypothesis import HealthCheck, given, settings
from hypothesis import strategies as st

from robotdiff.exceptions import ParseError, RobotDiffError, XacroExpansionError
from robotdiff.parsers._xml_utils import parse_xml_bytes
from robotdiff.parsers.loader import load_robot


@pytest.mark.parametrize(
    ("suffix", "prefix", "end"),
    [
        (".urdf", '<robot name="fuzz">', "</robot>"),
        (".xacro", '<robot xmlns:xacro="http://wiki.ros.org/xacro" name="fuzz">', "</robot>"),
        (".sdf", '<sdf version="1.8"><model name="fuzz">', "</model></sdf>"),
        (".xml", '<mujoco model="fuzz"><worldbody>', "</worldbody></mujoco>"),
        (".usda", "#usda 1.0\n", ""),
    ],
)
@settings(
    max_examples=40, deadline=1000, suppress_health_check=[HealthCheck.function_scoped_fixture]
)
@given(st.text(alphabet="<>/\"'=:$(){} abcdef0123456789\n", max_size=80))
def test_random_malformed_constructs_terminate_as_parse_errors(
    tmp_path: Path, suffix: str, prefix: str, end: str, payload: str
) -> None:
    path = tmp_path / f"fuzz{suffix}"
    path.write_text(prefix + payload + end)
    with suppress(RobotDiffError):
        load_robot(path, use_xacro_cli=False)


def test_cyclic_xacro_includes_fail_predictably(tmp_path: Path) -> None:
    first = tmp_path / "first.xacro"
    second = tmp_path / "second.xacro"
    first.write_text(
        '<robot xmlns:xacro="http://wiki.ros.org/xacro">'
        '<xacro:include filename="second.xacro"/></robot>'
    )
    second.write_text(
        '<robot xmlns:xacro="http://wiki.ros.org/xacro">'
        '<xacro:include filename="first.xacro"/></robot>'
    )
    with pytest.raises(XacroExpansionError, match="Circular"):
        load_robot(first, use_xacro_cli=False)


@pytest.mark.parametrize("suffix", [".urdf", ".sdf", ".xml", ".xacro"])
@settings(
    max_examples=30, deadline=1000, suppress_health_check=[HealthCheck.function_scoped_fixture]
)
@given(st.sampled_from(["nan", "inf", "-inf", "1e999", "abc", "1 2 bad", "0/0"]))
def test_invalid_numeric_attribute_never_escapes_as_raw_exception(
    tmp_path: Path, suffix: str, value: str
) -> None:
    if suffix in (".urdf", ".xacro"):
        content = (
            f'<robot name="fuzz"><link name="base"><inertial><mass value="{value}"/>'
            "</inertial></link></robot>"
        )
    elif suffix == ".sdf":
        content = (
            '<sdf version="1.8"><model name="fuzz"><link name="base"><inertial>'
            f"<mass>{value}</mass></inertial></link></model></sdf>"
        )
    else:
        content = (
            '<mujoco model="fuzz"><worldbody><body name="base">'
            f'<inertial mass="{value}" diaginertia="1 1 1"/>'
            "</body></worldbody></mujoco>"
        )
    path = tmp_path / f"numeric{suffix}"
    path.write_text(content)
    with suppress(RobotDiffError):
        load_robot(path, use_xacro_cli=False)


def test_xml_size_limit_applies_to_files_and_bytes(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setenv("ROBOTDIFF_MAX_XML_BYTES", "40")
    payload = b'<robot name="fuzz"><link name="base"/></robot>'
    path = tmp_path / "large.urdf"
    path.write_bytes(payload)
    with pytest.raises(ParseError, match="exceeds 40 bytes"):
        load_robot(path)
    with pytest.raises(ParseError, match="exceeds 40 bytes"):
        parse_xml_bytes(payload)


def test_deep_xml_rejected_with_actionable_error() -> None:
    payload = "<robot>" + "<x>" * 300 + "</x>" * 300 + "</robot>"
    with pytest.raises(ParseError, match="XML syntax error"):
        parse_xml_bytes(payload)
