"""Xacro constructs observed in pinned Universal Robots descriptions."""

from pathlib import Path

import pytest

from robotdiff.parsers.loader import load_robot
from robotdiff.parsers.xacro_parser import _parse_macro_params


def test_substitution_with_space_stays_one_macro_default() -> None:
    params = _parse_macro_params("prefix path:='$(find ur_description)/config/limits.yaml'")
    assert params == [
        ("prefix", None, False),
        ("path", "$(find ur_description)/config/limits.yaml", False),
    ]


def test_yaml_degrees_lookup_and_parent_scope(tmp_path: Path) -> None:
    (tmp_path / "limits.yaml").write_text("joint: {upper: !degrees 90.0}\n")
    model_path = tmp_path / "model.xacro"
    model_path.write_text(
        """<robot xmlns:xacro="http://wiki.ros.org/xacro" name="test">
<xacro:macro name="read_limits" params="path">
  <xacro:property name="limits" value="${xacro.load_yaml(path)}"/>
  <xacro:property name="upper" value="${limits['joint']['upper']}" scope="parent"/>
</xacro:macro>
<xacro:macro name="make" params="path:='limits.yaml'">
  <xacro:read_limits path="${path}"/>
  <link name="base"/>
  <link name="arm"/>
  <joint name="joint" type="revolute">
    <parent link="base"/><child link="arm"/>
    <limit lower="0" upper="${upper}" effort="1" velocity="1"/>
  </joint>
</xacro:macro>
<xacro:make/>
</robot>"""
    )
    model = load_robot(model_path, use_xacro_cli=False)
    assert model.joints["joint"].upper == pytest.approx(1.5707963267948966)


def test_caller_supplied_xacro_arg_overrides_default(tmp_path: Path) -> None:
    model_path = tmp_path / "model.xacro"
    model_path.write_text(
        '<robot xmlns:xacro="http://wiki.ros.org/xacro" name="$(arg robot_model)">'
        '<xacro:arg name="robot_model" default="default"/>'
        '<link name="$(arg robot_model)_base"/>'
        '</robot>'
    )
    model = load_robot(model_path, use_xacro_cli=False, xacro_args={"robot_model": "ur10"})
    assert model.name == "ur10"
    assert list(model.links) == ["ur10_base"]
