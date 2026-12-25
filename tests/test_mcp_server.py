"""End-to-end tests for the built-in stdio JSON-RPC 2.0 MCP server."""

from __future__ import annotations

import io
import json
import subprocess
import sys
from pathlib import Path
from typing import Any

from PIL import Image

from robotdiff import __version__
from robotdiff.mcp_server import serve

FIXTURES = Path(__file__).parent / "fixtures"


def _roundtrip_ndjson(requests: list[dict[str, Any] | str]) -> list[dict[str, Any]]:
    lines: list[bytes] = []
    for req in requests:
        if isinstance(req, str):
            lines.append(req.encode("utf-8") + b"\n")
        else:
            lines.append(json.dumps(req).encode("utf-8") + b"\n")
    stdin = io.BytesIO(b"".join(lines))
    stdout = io.BytesIO()
    serve(stdin=stdin, stdout=stdout)
    out_lines = [line for line in stdout.getvalue().decode("utf-8").splitlines() if line.strip()]
    return [json.loads(line) for line in out_lines]


def _encode_framed(payload: dict[str, Any]) -> bytes:
    raw = json.dumps(payload).encode("utf-8")
    return f"Content-Length: {len(raw)}\r\n\r\n".encode("ascii") + raw


def test_mcp_lifecycle_tools_list_and_all_four_tools(tmp_path: Path) -> None:
    png_out = tmp_path / "mcp_quad.png"
    html_out = tmp_path / "mcp_viewer.html"
    stale_srdf = tmp_path / "stale.srdf"
    stale_srdf.write_text(
        '<?xml version="1.0"?>\n'
        '<robot name="arm_3dof">\n'
        '  <group name="manipulator">\n'
        '    <link name="missing_gripper_link"/>\n'
        "  </group>\n"
        "</robot>\n",
        encoding="utf-8",
    )

    responses = _roundtrip_ndjson(
        [
            {
                "jsonrpc": "2.0",
                "id": 1,
                "method": "initialize",
                "params": {"protocolVersion": "2024-11-05", "clientInfo": {"name": "test"}},
            },
            # Notification has no id and must emit no response.
            {"jsonrpc": "2.0", "method": "notifications/initialized", "params": {}},
            {"jsonrpc": "2.0", "id": 2, "method": "ping", "params": {}},
            {"jsonrpc": "2.0", "id": 3, "method": "tools/list", "params": {}},
            {
                "jsonrpc": "2.0",
                "id": 4,
                "method": "tools/call",
                "params": {
                    "name": "audit_robot",
                    "arguments": {"path": str(FIXTURES / "arm_v2_bad_inertia.urdf")},
                },
            },
            {
                "jsonrpc": "2.0",
                "id": 5,
                "method": "tools/call",
                "params": {
                    "name": "diff_robots",
                    "arguments": {
                        "old_path": str(FIXTURES / "arm_v1.urdf"),
                        "new_path": str(FIXTURES / "arm_v2.urdf"),
                        "sweep_samples": 40,
                    },
                },
            },
            {
                "jsonrpc": "2.0",
                "id": 6,
                "method": "tools/call",
                "params": {
                    "name": "render_robot_diff",
                    "arguments": {
                        "old_path": str(FIXTURES / "arm_v1.urdf"),
                        "new_path": str(FIXTURES / "arm_v2.urdf"),
                        "output_path": str(png_out),
                        "views": "quad",
                        "format": "png",
                    },
                },
            },
            {
                "jsonrpc": "2.0",
                "id": 7,
                "method": "tools/call",
                "params": {
                    "name": "render_robot_diff",
                    "arguments": {
                        "old_path": str(FIXTURES / "arm_v1.urdf"),
                        "new_path": str(FIXTURES / "arm_v2.urdf"),
                        "output_path": str(html_out),
                    },
                },
            },
            {
                "jsonrpc": "2.0",
                "id": 8,
                "method": "tools/call",
                "params": {
                    "name": "check_srdf_consistency",
                    "arguments": {
                        "urdf_path": str(FIXTURES / "arm_v1.urdf"),
                        "srdf_path": str(FIXTURES / "arm_v1.srdf"),
                    },
                },
            },
            {
                "jsonrpc": "2.0",
                "id": 9,
                "method": "tools/call",
                "params": {
                    "name": "check_srdf_consistency",
                    "arguments": {
                        "urdf_path": str(FIXTURES / "arm_v1.urdf"),
                        "srdf_path": str(stale_srdf),
                    },
                },
            },
        ]
    )

    by_id = {resp["id"]: resp for resp in responses}
    assert len(responses) == 9

    init_res = by_id[1]["result"]
    assert init_res["protocolVersion"] == "2024-11-05"
    assert init_res["serverInfo"] == {"name": "robotdiff", "version": __version__}
    assert "tools" in init_res["capabilities"]

    assert by_id[2]["result"] == {}

    tool_names = [t["name"] for t in by_id[3]["result"]["tools"]]
    assert tool_names == [
        "audit_robot",
        "diff_robots",
        "render_robot_diff",
        "check_srdf_consistency",
    ]

    audit_call = by_id[4]["result"]
    assert audit_call["isError"] is False
    audit_payload = json.loads(audit_call["content"][0]["text"])
    assert audit_payload["mode"] == "audit"
    assert audit_payload["error_count"] >= 3
    assert any(r["source_line"] is not None for r in audit_payload["regressions"])

    diff_call = by_id[5]["result"]
    assert diff_call["isError"] is False
    diff_payload = diff_call["structuredContent"]
    assert diff_payload["summary"]["mass_delta_kg"] > 0.4
    assert diff_payload["workspace_sweep"]["samples"] == 40

    render_png_call = by_id[6]["result"]
    assert render_png_call["isError"] is False
    assert png_out.is_file()
    with Image.open(png_out) as img:
        assert img.size == (1800, 1100)

    render_html_call = by_id[7]["result"]
    assert render_html_call["isError"] is False
    assert render_html_call["structuredContent"]["format"] == "html"
    assert "joint-sliders" in html_out.read_text(encoding="utf-8")

    srdf_ok = by_id[8]["result"]["structuredContent"]
    assert srdf_ok["consistent"] is True
    assert srdf_ok["stale_references_count"] == 0

    srdf_stale = by_id[9]["result"]["structuredContent"]
    assert srdf_stale["consistent"] is False
    assert srdf_stale["stale_references_count"] == 1
    assert srdf_stale["stale_references"][0]["target"] == "missing_gripper_link"
    assert srdf_stale["stale_references"][0]["source_line"] == 3


def test_mcp_error_handling_framed_transport_and_subprocess() -> None:
    # Error handling over NDJSON (invalid JSON, unknown method, missing file tool error).
    responses = _roundtrip_ndjson(
        [
            "{not valid json",
            {"jsonrpc": "2.0", "id": 10, "method": "resources/list", "params": {}},
            {
                "jsonrpc": "2.0",
                "id": 11,
                "method": "tools/call",
                "params": {"name": "audit_robot", "arguments": {"path": "/nonexistent/bot.urdf"}},
            },
            {"jsonrpc": "2.0", "id": 12, "method": "ping", "params": {}},
        ]
    )
    assert len(responses) == 4
    assert responses[0]["error"]["code"] == -32700
    assert responses[1]["error"]["code"] == -32601
    assert responses[2]["result"]["isError"] is True
    assert "Error:" in responses[2]["result"]["content"][0]["text"]
    assert responses[3]["result"] == {}

    # Content-Length framing support.
    framed_in = io.BytesIO(
        _encode_framed({"jsonrpc": "2.0", "id": 1, "method": "ping", "params": {}})
    )
    framed_out = io.BytesIO()
    serve(stdin=framed_in, stdout=framed_out)
    raw_out = framed_out.getvalue().decode("utf-8")
    assert raw_out.startswith("Content-Length:")
    body = raw_out.split("\r\n\r\n", 1)[1]
    assert json.loads(body)["result"] == {}

    # Real subprocess stdio roundtrip via `python -m robotdiff.mcp_server`.
    proc_in = (
        json.dumps({"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {}})
        + "\n"
        + json.dumps(
            {
                "jsonrpc": "2.0",
                "id": 2,
                "method": "tools/call",
                "params": {
                    "name": "diff_robots",
                    "arguments": {
                        "old_path": str(FIXTURES / "arm_v1.urdf"),
                        "new_path": str(FIXTURES / "arm_v1.xml"),
                    },
                },
            }
        )
        + "\n"
    )
    proc = subprocess.run(
        [sys.executable, "-m", "robotdiff.mcp_server"],
        input=proc_in,
        capture_output=True,
        text=True,
        check=True,
        timeout=20,
    )
    lines = [json.loads(ln) for ln in proc.stdout.splitlines() if ln.strip()]
    assert len(lines) == 2
    assert lines[0]["result"]["serverInfo"]["name"] == "robotdiff"
    assert abs(lines[1]["result"]["structuredContent"]["summary"]["mass_delta_kg"]) < 1e-9


def test_mcp_rejects_oversized_messages_without_reading_declared_body(monkeypatch) -> None:
    monkeypatch.setenv("ROBOTDIFF_MCP_MAX_MESSAGE_BYTES", "128")

    ndjson_out = io.BytesIO()
    serve(stdin=io.BytesIO(b"{" + b"x" * 200 + b"}\n"), stdout=ndjson_out)
    ndjson_error = json.loads(ndjson_out.getvalue())
    assert ndjson_error["error"]["code"] == -32700
    assert "exceeds 128 bytes" in ndjson_error["error"]["message"]

    framed_out = io.BytesIO()
    serve(stdin=io.BytesIO(b"Content-Length: 1000000\r\n\r\n"), stdout=framed_out)
    header, body = framed_out.getvalue().split(b"\r\n\r\n", 1)
    assert header.startswith(b"Content-Length:")
    framed_error = json.loads(body)
    assert framed_error["error"]["code"] == -32700
    assert "exceeds 128 bytes" in framed_error["error"]["message"]
