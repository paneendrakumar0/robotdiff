# MCP Server Usage (`robotdiff-mcp`)

RobotDiff ships a zero-extra-dependency stdio JSON-RPC 2.0 Model Context Protocol (MCP) server via the `robotdiff-mcp` console entrypoint ([`src/robotdiff/mcp_server.py`](../src/robotdiff/mcp_server.py)).

It supports MCP protocol versions `2025-03-26` and `2024-11-05`.

## Client Configuration

### Using an installed environment (`pip install robotdiff` or `uv tool install robotdiff`)

```json
{
  "mcpServers": {
    "robotdiff": {
      "command": "robotdiff-mcp"
    }
  }
}
```

### Using `uvx` from PyPI or `uv run` from source

```json
{
  "mcpServers": {
    "robotdiff": {
      "command": "uvx",
      "args": ["--from", "robotdiff", "robotdiff-mcp"]
    }
  }
}
```

From a local source checkout:

```json
{
  "mcpServers": {
    "robotdiff": {
      "command": "uv",
      "args": ["run", "--directory", "/path/to/robotdiff", "robotdiff-mcp"]
    }
  }
}
```

## Exposed Tools

### 1. `audit_robot`

Audits a single URDF, Xacro, MJCF, SDF, or OpenUSD description for structural, inertial, gravity-torque, self-collision, and Jacobian issues, automatically discovering `.robotdiff.yml` when present.

- **Required:** `path` (`string`) — Local path or git `ref:path` spec.
- **Optional:**
  - `pose`: Joint positions object (`{"j2": 0.6}`) or `"j2=0.6,j3=-0.4"`.
  - `config`: Explicit path to `.robotdiff.yml`.
  - `ee_link`: End-effector link name for Jacobian analysis.
  - `sweep_samples`: Non-negative integer Monte Carlo workspace/torque sample count.

### 2. `diff_robots`

Compares two robot descriptions across physical, kinematic, dynamic, Jacobian, collision, and policy gates (supporting cross-format and git revision specs).

- **Required:** `old_path` (`string`), `new_path` (`string`).
- **Optional:** `pose`, `sweep_samples`, `ee_link`, `config`.

### 3. `render_robot_diff`

Generates a 3D ghost-diff visualization between `old_path` and `new_path` as static isometric/quad PNG, SVG, or a standalone Three.js interactive HTML viewer.

- **Required:** `old_path` (`string`), `new_path` (`string`), `output_path` (`string`, `.png`/`.svg`/`.html`).
- **Optional:** `views` (`"iso"` | `"quad"`), `format` (`"png"` | `"svg"` | `"html"`), `pose`.

### 4. `check_srdf_consistency`

Validates a MoveIt `.srdf` file against a robot description to surface stale link or joint references in planning groups, group states, and disabled collision pairs.

- **Required:** `urdf_path` (`string`), `srdf_path` (`string`).

## Quick Smoke Test over Stdio

You can verify the server locally in one line by sending `initialize` and `tools/list` JSON-RPC messages on stdin:

```bash
printf '%s\n' \
  '{"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"2025-03-26","capabilities":{},"clientInfo":{"name":"smoke","version":"1.0"}}}' \
  '{"jsonrpc":"2.0","method":"notifications/initialized"}' \
  '{"jsonrpc":"2.0","id":2,"method":"tools/list"}' \
| uv run robotdiff-mcp
```
