# Security and robustness validation

Updated: 2026-12-25. This report records tests performed; it is not a security certification.

## Implemented safeguards

- XML parsing (`_xml_utils.py`) disables entity resolution, DTD loading, external
  network access, and libxml's unrestricted-depth mode, plus caps input bytes
  (16 MiB default, `ROBOTDIFF_MAX_XML_BYTES`), maximum XML nesting depth (`256`,
  `ROBOTDIFF_MAX_XML_DEPTH`), and element count (`500,000`, `ROBOTDIFF_MAX_XML_ELEMENTS`).
- URI and path confinement (`_xml_utils.py`, `git_refs.py`, `xacro_parser.py`)
  blocks remote schemes (`http(s)://`, `ftp://`, `data:`) and remote/UNC `file://`
  hosts, resolves package/model/include paths inside detected workspace roots,
  blocks `..` and symlink escapes, and enforces containment before writing git
  snapshots in `materialize_snapshot`.
- Mesh loading (`_xml_utils.py`) checks file size (`64 MiB`), validates binary
  STL 84-byte triangle headers before full decode, enforces triangle/vertex caps
  (`2,000,000` faces, `1,000,000` vertices), and rejects non-finite vertices.
- Pure-Python Xacro evaluation (`xacro_parser.py`) caps macro depth (`64`),
  include depth (`32`), expanded elements (`100,000`), expression string length
  (`4,096`), AST depth (`64`), sequence replication (`100,000`), and exponentiation
  magnitude/base while confining `xacro.load_yaml` and `<xacro:include>` to the
  detected workspace root.
- OpenUSD parsing (`usd_parser.py`) bounds input size (`16 MiB`, `ROBOTDIFF_MAX_USD_BYTES`),
  tokenizer count (`2,000,000`), brace depth (`128`), mesh vertex/face counts,
  and rejects non-finite authored `physics:mass` or `matrix4d xformOp:transform`.
- MCP stdio transport (`mcp_server.py`) caps framed and NDJSON messages (`16 MiB`,
  `ROBOTDIFF_MCP_MAX_MESSAGE_BYTES`), rejects invalid/conflicting/truncated
  `Content-Length` framing, rejects boolean/non-integer JSON-RPC IDs and
  `sweep_samples`, caps string arguments (`4,096`), batch requests (`64`), and
  sweep samples (`10,000`), and blocks `..` in output paths.
- Rendering (`renderer.py`) enforces per-mesh (`6,000`, `ROBOTDIFF_MAX_RENDER_TRIANGLES_PER_MESH`)
  and scene-total (`48,000`, `ROBOTDIFF_MAX_RENDER_SCENE_TRIANGLES`) strided
  triangle downsampling plus `fig.clear()` / `plt.close(fig)` cleanup.
- The benchmark records `platform` and `memory_limit_mode`, has a 120 s worker
  timeout and 240 s Git timeout, and supports optional POSIX `RLIMIT_AS` via
  `ROBOTDIFF_BENCHMARK_MEMORY_MIB` (`resource` unavailable on Windows).
- `tests/test_security_and_action.py` adds regression tests for XML depth,
  path/URI traversal, oversized STL triangle headers, Xacro cycle/power/include
  bounds, USD finite checks, malformed MCP requests, and fork-PR Action safety,
  alongside Hypothesis malformed-input suites across five formats.

## Measured memory investigation

The baseline benchmark recorded a peak Linux worker RSS of 1,255,148 KiB for
`apptronik_apollo/apptronik_apollo.xml`, and a split audit/render measurement
isolated the growth to mesh rendering:

| Model | Baseline render peak (KiB) | Bounded audit (KiB) | Bounded render peak (KiB) | Delta vs baseline |
|---|---:|---:|---:|---:|
| Apptronik Apollo | 1,256,940 | 245,008 | 258,172 | -79.5% (-998,768 KiB) |
| Fourier N1 | 1,067,928 | 265,340 | 295,740 | -72.3% (-772,188 KiB) |

## Remaining documented limits

- `use_xacro_cli=True` invokes external `ros2 run xacro` / `xacro` commands and
  is disabled automatically by `ci.py` on fork pull requests; local CLI callers
  should only enable `use_xacro_cli` on trusted repositories.
- Optional process `RLIMIT_AS` (`ROBOTDIFF_BENCHMARK_MEMORY_MIB`) applies only on
  POSIX platforms where Python's `resource` module is available and was verified
  live on Linux; macOS and Windows treat `memory_limit_mode` as `unbounded` on
  Windows (or best-effort POSIX on macOS).

