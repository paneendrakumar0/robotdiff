# Security and robustness validation

Updated: 2026-12-25. This report records tests performed; it is not a security certification.

## Implemented safeguards

- XML parsing disables entity resolution, DTD loading, external network access,
  and libxml's unrestricted-depth mode. Input is capped at 16 MiB by default,
  before parsing. `ROBOTDIFF_MAX_XML_BYTES` can raise the cap for a trusted model.
- The benchmark has a 120-second worker timeout and 240-second Git fetch timeout.
  `ROBOTDIFF_BENCHMARK_TIMEOUT_SECONDS` changes the worker timeout.
  `ROBOTDIFF_BENCHMARK_MEMORY_MIB` sets a POSIX `RLIMIT_AS` virtual-address
  ceiling. This limit is optional and is not equivalent to an RSS ceiling;
  numerical libraries may fail during import under a low setting.
- Each benchmark model runs in a separate process. Source repositories and
  commits are pinned, and output preserves parser errors and warnings.
- Malformed numeric values and cyclic Xacro includes have regression tests.
  Hypothesis exercises bounded malformed inputs for five formats.
- MCP stdio messages now have a 16 MiB default payload ceiling, configurable
  with `ROBOTDIFF_MCP_MAX_MESSAGE_BYTES`; framed requests over the limit are
  rejected before reading the claimed body. Headers are bounded to 8 KiB per
  line and 32 lines. An oversized message produces a JSON-RPC parse error
  and closes the stream. Regression tests cover oversized NDJSON and framed
  requests with an absent advertised body.
- A pinned OpenUSD four-bar exposed a silent closed-loop calculation gap.
  RobotDiff now emits `unsupported_closed_loop_articulation`, and benchmark
  classification marks that asset unsupported despite successful parsing and
  rendering. Rigid bodies without explicit mass or inertia also receive
  warnings because zero placeholders do not verify physical properties.

## Measured memory investigation

The original 100-entry benchmark recorded a maximum Linux worker RSS of
1,255,148 KiB for MuJoCo Menagerie `apptronik_apollo/apptronik_apollo.xml`.
A repeat run with a peak measurement after audit and after rendering found:

| Model | Peak after audit (KiB) | Peak after render (KiB) | Rendered |
|---|---:|---:|---|
| Apptronik Apollo | 249,912 | 1,256,940 | Yes |
| Fourier N1 | 245,948 | 1,067,928 | Yes |

The observed increase occurs in the render phase. This identifies the stage,
not the underlying allocation or a memory leak. A 512 MiB virtual-address
limit caused OpenBLAS allocation failure during import in a separate probe;
the limit must be sized against process virtual memory, not measured RSS.

## Open findings

- No production rendering memory ceiling or mesh complexity budget is enforced.
- Xacro expressions and third-party package resolution need a dedicated
  untrusted-input threat review; the benchmark process boundary is not a
  sandbox for arbitrary hostile source repositories.
- Path traversal, unsafe OpenUSD references, broader malformed MCP requests,
  large descriptions, and memory exhaustion require adversarial testing.
- The optional benchmark memory limit has not been validated on macOS; Windows
  lacks the POSIX `resource` module and cannot apply that limit.
- No claim is made that the current parser is safe for untrusted remote models.
