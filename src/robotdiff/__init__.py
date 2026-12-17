"""robotdiff: zero-ROS semantic, kinematic, and physical diff tool for robot models."""

from robotdiff.diff_engine import (
    DiffReport,
    GravityTorqueDiff,
    JointDiff,
    LinkDiff,
    Regression,
    Severity,
    diff_models,
    validate_model,
)
from robotdiff.exceptions import (
    ParseError,
    RobotDiffError,
    UnsupportedFormatError,
    XacroExpansionError,
)
from robotdiff.formatters import (
    OutputFormat,
    format_json,
    format_markdown,
    format_report,
    format_terminal,
    render_terminal,
)
from robotdiff.kinematics import JointGravityLoad, KinematicsSummary, compute_kinematics
from robotdiff.models import (
    Geometry,
    GeometryKind,
    Joint,
    JointType,
    Link,
    ParseWarning,
    RobotModel,
    SourceFormat,
)
from robotdiff.parsers import (
    detect_format,
    load_robot,
    parse_mjcf,
    parse_sdf,
    parse_urdf,
    parse_xacro,
)
from robotdiff.renderer import render_ghost_diff

__all__ = [
    "DiffReport",
    "Geometry",
    "GeometryKind",
    "GravityTorqueDiff",
    "Joint",
    "JointDiff",
    "JointGravityLoad",
    "JointType",
    "KinematicsSummary",
    "Link",
    "LinkDiff",
    "OutputFormat",
    "ParseError",
    "ParseWarning",
    "Regression",
    "RobotDiffError",
    "RobotModel",
    "Severity",
    "SourceFormat",
    "UnsupportedFormatError",
    "XacroExpansionError",
    "compute_kinematics",
    "detect_format",
    "diff_models",
    "format_json",
    "format_markdown",
    "format_report",
    "format_terminal",
    "load_robot",
    "parse_mjcf",
    "parse_sdf",
    "parse_urdf",
    "parse_xacro",
    "render_ghost_diff",
    "render_terminal",
    "validate_model",
]
