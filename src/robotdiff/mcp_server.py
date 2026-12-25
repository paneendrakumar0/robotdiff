"""Zero-dependency stdio MCP JSON-RPC 2.0 server exposing robotdiff tools to AI agents."""

from __future__ import annotations

import importlib.metadata
import json
import math
import os
import sys
from collections.abc import Callable, Mapping
from contextlib import ExitStack
from pathlib import Path
from typing import Any, BinaryIO

from robotdiff.cli import RenderViews, parse_pose_inputs
from robotdiff.config import audit_policy, discover_config, evaluate_policy, load_config
from robotdiff.exceptions import RobotDiffError
from robotdiff.formatters import format_json
from robotdiff.git_refs import git_repo_root, is_windows_drive_path, resolve_robot_input
from robotdiff.html_renderer import render_html_diff
from robotdiff.parsers.loader import load_robot
from robotdiff.renderer import render_ghost_diff
from robotdiff.srdf import parse_srdf, validate_srdf

_SUPPORTED_PROTOCOL_VERSIONS = ("2025-03-26", "2024-11-05")
_DEFAULT_MAX_MESSAGE_BYTES = 16 * 1024 * 1024


class _InputTooLarge(Exception):
    def __init__(self, message: str, *, framed: bool) -> None:
        super().__init__(message)
        self.framed = framed


def _max_message_bytes() -> int:
    raw = os.environ.get("ROBOTDIFF_MCP_MAX_MESSAGE_BYTES", str(_DEFAULT_MAX_MESSAGE_BYTES))
    try:
        maximum = int(raw)
    except ValueError as exc:
        raise ValueError("ROBOTDIFF_MCP_MAX_MESSAGE_BYTES must be a positive integer") from exc
    if maximum <= 0:
        raise ValueError("ROBOTDIFF_MCP_MAX_MESSAGE_BYTES must be a positive integer")
    return maximum


def _server_version() -> str:
    try:
        return importlib.metadata.version("robotdiff")
    except importlib.metadata.PackageNotFoundError:
        return "0+unknown"


def _coerce_pose_arg(raw_pose: Any) -> dict[str, float] | None:
    if raw_pose is None:
        return None
    if isinstance(raw_pose, str):
        parsed = parse_pose_inputs(raw_pose, None)
        return parsed or None
    if isinstance(raw_pose, Mapping):
        out: dict[str, float] = {}
        for k, v in raw_pose.items():
            if isinstance(v, bool) or not isinstance(v, (int, float)):
                raise RobotDiffError(f"Pose value for '{k}' must be a number, got {v!r}")
            val = float(v)
            if not math.isfinite(val):
                raise RobotDiffError(f"Pose value for '{k}' must be finite")
            out[str(k)] = val
        return out or None
    raise RobotDiffError(
        f"Invalid pose parameter: expected object or string, got {type(raw_pose).__name__}"
    )


def _resolve_config_for(path_spec: str, resolved_path: Path, config_arg: Any):
    if config_arg is not None and str(config_arg).strip():
        return load_config(Path(str(config_arg)))
    cwd = Path.cwd()
    repo_root = git_repo_root(cwd)
    search_dir = resolved_path.parent
    if not str(path_spec).startswith("file://") and not is_windows_drive_path(str(path_spec)):
        discovered = discover_config(search_dir, stop_at=repo_root)
        if discovered is not None:
            return load_config(discovered)
    return load_config(discover_config(cwd, stop_at=repo_root))


_MAX_STRING_ARG_CHARS = 4096
_MAX_MCP_SWEEP_SAMPLES = 10_000
_MAX_MCP_BATCH_SIZE = 64


def _require_str_arg(args: Mapping[str, Any], name: str) -> str:
    val = args.get(name)
    if not isinstance(val, str) or not val.strip():
        raise RobotDiffError(f"Missing or empty required string argument '{name}'")
    cleaned = val.strip()
    if len(cleaned) > _MAX_STRING_ARG_CHARS:
        raise RobotDiffError(f"Argument '{name}' exceeds maximum length ({_MAX_STRING_ARG_CHARS})")
    if any(ord(ch) < 32 or ord(ch) == 127 for ch in cleaned):
        raise RobotDiffError(f"Unsafe control characters in argument '{name}'")
    return cleaned


def _coerce_sweep_samples(raw: Any) -> int | None:
    if raw is None:
        return None
    if isinstance(raw, bool) or not isinstance(raw, int):
        raise RobotDiffError("sweep_samples must be a non-negative integer")
    if raw < 0 or raw > _MAX_MCP_SWEEP_SAMPLES:
        raise RobotDiffError(f"sweep_samples must be between 0 and {_MAX_MCP_SWEEP_SAMPLES}")
    return raw


def _tool_audit_robot(args: Mapping[str, Any]) -> dict[str, Any]:
    raw_path = _require_str_arg(args, "path")
    pose = _coerce_pose_arg(args.get("pose"))
    ee_link = str(args["ee_link"]).strip() if args.get("ee_link") else None
    sweep_samples = _coerce_sweep_samples(args.get("sweep_samples"))

    with ExitStack() as stack:
        resolved_path, _ = resolve_robot_input(raw_path, stack=stack)
        model = load_robot(resolved_path)
        cfg = _resolve_config_for(raw_path, resolved_path, args.get("config"))
        report = audit_policy(
            model,
            config=cfg,
            joint_positions=pose,
            ee_link=ee_link,
            sweep_samples=sweep_samples,
        )
    return json.loads(format_json(report))


def _tool_diff_robots(args: Mapping[str, Any]) -> dict[str, Any]:
    raw_old = _require_str_arg(args, "old_path")
    raw_new = _require_str_arg(args, "new_path")
    pose = _coerce_pose_arg(args.get("pose"))
    ee_link = str(args["ee_link"]).strip() if args.get("ee_link") else None
    sweep_samples = _coerce_sweep_samples(args.get("sweep_samples"))

    with ExitStack() as stack:
        old_path, _ = resolve_robot_input(raw_old, stack=stack)
        new_path, _ = resolve_robot_input(raw_new, stack=stack)
        old_model = load_robot(old_path)
        new_model = load_robot(new_path)
        cfg = _resolve_config_for(raw_new, new_path, args.get("config"))
        report = evaluate_policy(
            old_model,
            new_model,
            config=cfg,
            joint_positions=pose,
            ee_link=ee_link,
            sweep_samples=sweep_samples,
        )
    return json.loads(format_json(report))


def _tool_render_robot_diff(args: Mapping[str, Any]) -> dict[str, Any]:
    raw_old = _require_str_arg(args, "old_path")
    raw_new = _require_str_arg(args, "new_path")
    output_str = _require_str_arg(args, "output_path")
    out_path = Path(output_str)
    if ".." in out_path.parts:
        raise RobotDiffError("Path traversal ('..') is disallowed in 'output_path'")

    raw_fmt = str(args.get("format") or "").strip().lower()
    if not raw_fmt:
        suffix = out_path.suffix.lower()
        if suffix == ".svg":
            raw_fmt = "svg"
        elif suffix in (".html", ".htm"):
            raw_fmt = "html"
        else:
            raw_fmt = "png"
    if raw_fmt not in ("png", "svg", "html"):
        raise RobotDiffError(f"Unsupported render format '{raw_fmt}'; use png, svg, or html")

    views_str = str(args.get("views") or "iso").strip().lower()
    try:
        views = RenderViews(views_str)
    except ValueError as exc:
        raise RobotDiffError(f"Unsupported views '{views_str}'; use iso or quad") from exc

    pose = _coerce_pose_arg(args.get("pose"))
    with ExitStack() as stack:
        old_path, _ = resolve_robot_input(raw_old, stack=stack)
        new_path, _ = resolve_robot_input(raw_new, stack=stack)
        old_model = load_robot(old_path)
        new_model = load_robot(new_path)
        report = evaluate_policy(old_model, new_model, joint_positions=pose)
        if raw_fmt == "html":
            rendered = render_html_diff(old_model, new_model, out_path, report=report)
        else:
            rendered = render_ghost_diff(
                old_model,
                new_model,
                out_path,
                report=report,
                fmt=raw_fmt,
                views=views,
            )

    return {
        "output_path": str(rendered),
        "format": raw_fmt,
        "views": views.value if raw_fmt != "html" else None,
        "summary": {
            "old_name": report.old_name,
            "new_name": report.new_name,
            "mass_delta_kg": round(float(report.mass_delta_kg), 6),
            "com_shift_mm": round(float(report.com_shift_mm), 3),
            "reach_delta_mm": round(float(report.reach_delta_mm), 3),
            "error_count": report.error_count,
            "warning_count": report.warning_count,
        },
    }


def _tool_check_srdf_consistency(args: Mapping[str, Any]) -> dict[str, Any]:
    raw_urdf = _require_str_arg(args, "urdf_path")
    raw_srdf = _require_str_arg(args, "srdf_path")

    with ExitStack() as stack:
        urdf_path, _ = resolve_robot_input(raw_urdf, stack=stack)
        srdf_path, _ = resolve_robot_input(raw_srdf, stack=stack)
        model = load_robot(urdf_path)
        srdf_model = parse_srdf(srdf_path)
        stale_regs = validate_srdf(srdf_model, model)

    return {
        "robot_name": model.name,
        "srdf_robot_name": srdf_model.robot_name,
        "consistent": len(stale_regs) == 0,
        "groups_count": len(srdf_model.groups),
        "group_states_count": len(srdf_model.group_states),
        "disabled_collisions_count": len(srdf_model.disabled_collisions),
        "stale_references_count": len(stale_regs),
        "stale_references": [
            {
                "severity": str(r.severity),
                "code": r.code,
                "target": r.target,
                "message": r.message,
                "source_line": r.source_line,
            }
            for r in stale_regs
        ],
    }


MCP_TOOLS: list[dict[str, Any]] = [
    {
        "name": "audit_robot",
        "description": (
            "Audit a single URDF, Xacro, MJCF, SDF, or OpenUSD robot file for physical, "
            "inertial, gravity-torque, self-collision, and Jacobian regressions."
        ),
        "inputSchema": {
            "type": "object",
            "properties": {
                "path": {
                    "type": "string",
                    "description": "Path or git 'ref:path' to the robot description file.",
                },
                "pose": {
                    "description": "Optional joint positions object or 'joint=val,...' string.",
                    "oneOf": [
                        {"type": "string"},
                        {"type": "object", "additionalProperties": {"type": "number"}},
                    ],
                },
                "config": {
                    "type": "string",
                    "description": "Optional path to a .robotdiff.yml policy config file.",
                },
                "ee_link": {
                    "type": "string",
                    "description": "Optional end-effector link name for Jacobian analysis.",
                },
                "sweep_samples": {
                    "type": "integer",
                    "minimum": 0,
                    "description": "Optional Monte Carlo workspace/torque sweep sample count.",
                },
            },
            "required": ["path"],
            "additionalProperties": False,
        },
    },
    {
        "name": "diff_robots",
        "description": (
            "Compute physical, inertial, kinematic, gravity-torque, self-collision, Jacobian, "
            "and regression diffs between two robot models (including cross-format and git refs)."
        ),
        "inputSchema": {
            "type": "object",
            "properties": {
                "old_path": {
                    "type": "string",
                    "description": "Base robot path or git 'ref:path' specification.",
                },
                "new_path": {
                    "type": "string",
                    "description": "Modified robot path or git 'ref:path' specification.",
                },
                "pose": {
                    "description": "Optional joint positions object or 'joint=val,...' string.",
                    "oneOf": [
                        {"type": "string"},
                        {"type": "object", "additionalProperties": {"type": "number"}},
                    ],
                },
                "sweep_samples": {
                    "type": "integer",
                    "minimum": 0,
                    "description": "Optional Monte Carlo workspace/torque sweep sample count.",
                },
                "ee_link": {
                    "type": "string",
                    "description": "Optional end-effector link name for Jacobian & sweep analysis.",
                },
                "config": {
                    "type": "string",
                    "description": "Optional path to a .robotdiff.yml policy config file.",
                },
            },
            "required": ["old_path", "new_path"],
            "additionalProperties": False,
        },
    },
    {
        "name": "render_robot_diff",
        "description": (
            "Render a 3D ghost diff between old and new robot models as isometric/quad PNG, SVG, "
            "or standalone interactive HTML with joint sliders."
        ),
        "inputSchema": {
            "type": "object",
            "properties": {
                "old_path": {
                    "type": "string",
                    "description": "Base robot path or git 'ref:path' specification.",
                },
                "new_path": {
                    "type": "string",
                    "description": "Modified robot path or git 'ref:path' specification.",
                },
                "output_path": {
                    "type": "string",
                    "description": "Destination file path (.png, .svg, or .html).",
                },
                "views": {
                    "type": "string",
                    "enum": ["iso", "quad"],
                    "description": "Camera layout for PNG/SVG outputs (default: iso).",
                },
                "format": {
                    "type": "string",
                    "enum": ["png", "svg", "html"],
                    "description": "Output format (defaults from output_path extension).",
                },
                "pose": {
                    "description": "Optional joint positions object or 'joint=val,...' string.",
                    "oneOf": [
                        {"type": "string"},
                        {"type": "object", "additionalProperties": {"type": "number"}},
                    ],
                },
            },
            "required": ["old_path", "new_path", "output_path"],
            "additionalProperties": False,
        },
    },
    {
        "name": "check_srdf_consistency",
        "description": (
            "Validate a MoveIt SRDF file against a robot URDF/MJCF/SDF/USDA model to detect "
            "stale link or joint references."
        ),
        "inputSchema": {
            "type": "object",
            "properties": {
                "urdf_path": {
                    "type": "string",
                    "description": "Robot description path or git 'ref:path'.",
                },
                "srdf_path": {
                    "type": "string",
                    "description": "MoveIt SRDF file path or git 'ref:path'.",
                },
            },
            "required": ["urdf_path", "srdf_path"],
            "additionalProperties": False,
        },
    },
]

_TOOL_HANDLERS: dict[str, Callable[[Mapping[str, Any]], dict[str, Any]]] = {
    "audit_robot": _tool_audit_robot,
    "diff_robots": _tool_diff_robots,
    "render_robot_diff": _tool_render_robot_diff,
    "check_srdf_consistency": _tool_check_srdf_consistency,
}


def _jsonrpc_error(req_id: Any, code: int, message: str) -> dict[str, Any]:
    return {
        "jsonrpc": "2.0",
        "id": req_id,
        "error": {"code": code, "message": message},
    }


def _jsonrpc_result(req_id: Any, result: dict[str, Any]) -> dict[str, Any]:
    return {
        "jsonrpc": "2.0",
        "id": req_id,
        "result": result,
    }


def handle_jsonrpc_message(msg: Any) -> dict[str, Any] | None:
    """Process one decoded JSON-RPC 2.0 request/notification and return response dict or None."""
    if not isinstance(msg, dict) or msg.get("jsonrpc") != "2.0":
        return _jsonrpc_error(None, -32600, "Invalid JSON-RPC 2.0 Request")

    raw_id = msg.get("id")
    if isinstance(raw_id, bool) or (raw_id is not None and not isinstance(raw_id, (str, int))):
        return _jsonrpc_error(None, -32600, "Invalid JSON-RPC Request id")

    method = msg.get("method")
    if not isinstance(method, str) or not method:
        return _jsonrpc_error(raw_id, -32600, "Request missing 'method'")

    has_id = "id" in msg and msg["id"] is not None
    req_id = raw_id

    if not has_id or method.startswith("notifications/"):
        return None

    raw_params = msg.get("params")
    if raw_params is not None and not isinstance(raw_params, dict):
        return _jsonrpc_error(req_id, -32602, "'params' must be a JSON object")
    params: dict[str, Any] = raw_params if raw_params is not None else {}

    if method == "initialize":
        req_proto = params.get("protocolVersion")
        chosen_proto = (
            req_proto
            if isinstance(req_proto, str) and req_proto in _SUPPORTED_PROTOCOL_VERSIONS
            else "2024-11-05"
        )
        return _jsonrpc_result(
            req_id,
            {
                "protocolVersion": chosen_proto,
                "capabilities": {"tools": {"listChanged": False}},
                "serverInfo": {
                    "name": "robotdiff",
                    "version": _server_version(),
                },
            },
        )

    if method == "ping":
        return _jsonrpc_result(req_id, {})

    if method == "tools/list":
        return _jsonrpc_result(req_id, {"tools": MCP_TOOLS})

    if method == "tools/call":
        tool_name = params.get("name")
        raw_args = params.get("arguments")
        if not isinstance(tool_name, str) or (
            raw_args is not None and not isinstance(raw_args, dict)
        ):
            return _jsonrpc_error(
                req_id, -32602, "tools/call requires string name and object arguments"
            )
        arguments: dict[str, Any] = raw_args if raw_args is not None else {}
        handler = _TOOL_HANDLERS.get(tool_name)
        if handler is None:
            return _jsonrpc_error(req_id, -32602, f"Unknown tool '{tool_name}'")
        try:
            payload = handler(arguments)
        except (RobotDiffError, ValueError, OSError, TypeError) as exc:
            return _jsonrpc_result(
                req_id,
                {
                    "content": [{"type": "text", "text": f"Error: {exc}"}],
                    "isError": True,
                },
            )
        return _jsonrpc_result(
            req_id,
            {
                "content": [{"type": "text", "text": json.dumps(payload, indent=2)}],
                "structuredContent": payload,
                "isError": False,
            },
        )

    return _jsonrpc_error(req_id, -32601, f"Method not found: '{method}'")


def _read_next_message(stream: BinaryIO) -> tuple[bytes | None, bool]:
    """Read next JSON-RPC payload supporting newline-delimited JSON or Content-Length framing."""
    maximum = _max_message_bytes()
    while True:
        line = stream.readline(maximum + 1)
        if not line:
            return None, False
        if len(line) > maximum:
            raise _InputTooLarge(f"MCP message exceeds {maximum} bytes", framed=False)
        stripped = line.strip()
        if not stripped:
            continue
        if stripped.lower().startswith(b"content-length:"):
            if len(line) > 8192:
                raise _InputTooLarge("MCP headers exceed limits", framed=True)
            lengths: list[int] = []
            headers = [stripped]
            while True:
                hdr = stream.readline(8193)
                if len(hdr) > 8192 or len(headers) >= 32:
                    raise _InputTooLarge("MCP headers exceed limits", framed=True)
                if not hdr or hdr in (b"\r\n", b"\n"):
                    break
                headers.append(hdr.strip())
            for h in headers:
                if h.lower().startswith(b"content-length:"):
                    try:
                        lengths.append(int(h.split(b":", 1)[1].strip()))
                    except ValueError:
                        return b"", True
            if not lengths or len(set(lengths)) > 1:
                return b"", True
            length = lengths[0]
            if length <= 0:
                return b"", True
            if length > maximum:
                raise _InputTooLarge(f"MCP message exceeds {maximum} bytes", framed=True)
            body = stream.read(length)
            if len(body) < length:
                return b"", True
            return body, True
        return stripped, False


def _write_message(stream: BinaryIO, payload: dict[str, Any], *, framed: bool) -> None:
    raw = json.dumps(payload, separators=(",", ":")).encode("utf-8")
    if framed:
        header = f"Content-Length: {len(raw)}\r\n\r\n".encode("ascii")
        stream.write(header + raw)
    else:
        stream.write(raw + b"\n")
    stream.flush()


def serve(
    stdin: BinaryIO | None = None,
    stdout: BinaryIO | None = None,
) -> None:
    """Run the blocking MCP stdio JSON-RPC 2.0 server loop until EOF."""
    in_stream = stdin if stdin is not None else sys.stdin.buffer
    out_stream = stdout if stdout is not None else sys.stdout.buffer

    while True:
        try:
            raw_bytes, framed = _read_next_message(in_stream)
        except _InputTooLarge as exc:
            _write_message(
                out_stream,
                _jsonrpc_error(None, -32700, str(exc)),
                framed=exc.framed,
            )
            break
        if raw_bytes is None:
            break
        try:
            decoded = json.loads(raw_bytes.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError) as exc:
            _write_message(
                out_stream,
                _jsonrpc_error(None, -32700, f"Parse error: {exc}"),
                framed=framed,
            )
            continue

        if isinstance(decoded, list):
            if not decoded or len(decoded) > _MAX_MCP_BATCH_SIZE:
                _write_message(
                    out_stream,
                    _jsonrpc_error(
                        None,
                        -32600,
                        f"Batch size must be between 1 and {_MAX_MCP_BATCH_SIZE}",
                    ),
                    framed=framed,
                )
                continue
            responses = []
            for item in decoded:
                resp = handle_jsonrpc_message(item)
                if resp is not None:
                    responses.append(resp)
            if responses:
                raw_batch = json.dumps(responses, separators=(",", ":")).encode("utf-8")
                if framed:
                    hdr = f"Content-Length: {len(raw_batch)}\r\n\r\n".encode("ascii")
                    out_stream.write(hdr + raw_batch)
                else:
                    out_stream.write(raw_batch + b"\n")
                out_stream.flush()
            continue

        response = handle_jsonrpc_message(decoded)
        if response is not None:
            _write_message(out_stream, response, framed=framed)


def main() -> None:
    """CLI entrypoint for `robotdiff-mcp`."""
    serve()


if __name__ == "__main__":
    main()
