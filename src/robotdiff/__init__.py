"""robotdiff: zero-ROS semantic, kinematic, and physical diff tool for robot models."""

from robotdiff.collision import CollisionPair, SelfCollisionResult, check_self_collisions
from robotdiff.config import (
    BudgetConfig,
    ChecksConfig,
    RobotDiffConfig,
    evaluate_policy,
    load_config,
)
from robotdiff.diff_engine import (
    DiffReport,
    GravityTorqueDiff,
    JointDiff,
    LinkDiff,
    Regression,
    SelfCollisionDiff,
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
from robotdiff.git_refs import resolve_robot_input
from robotdiff.html_renderer import render_html_diff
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
from robotdiff.renderer import RenderViews, render_ghost_diff

__version__ = "1.0.0"

__all__ = [
    "__version__",
    "BudgetConfig",
    "ChecksConfig",
    "CollisionPair",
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
    "RenderViews",
    "RobotDiffConfig",
    "RobotDiffError",
    "RobotModel",
    "SelfCollisionDiff",
    "SelfCollisionResult",
    "Severity",
    "SourceFormat",
    "UnsupportedFormatError",
    "XacroExpansionError",
    "check_self_collisions",
    "compute_kinematics",
    "detect_format",
    "diff_models",
    "evaluate_policy",
    "format_json",
    "format_markdown",
    "format_report",
    "format_terminal",
    "load_config",
    "load_robot",
    "parse_mjcf",
    "parse_sdf",
    "parse_urdf",
    "parse_xacro",
    "render_ghost_diff",
    "render_html_diff",
    "render_terminal",
    "resolve_robot_input",
    "validate_model",
]
