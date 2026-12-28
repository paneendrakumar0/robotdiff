# RobotDiff CLI reference

`robotdiff` compares two robot descriptions (`OLD NEW`), audits a single robot
description (`OLD`), manages Model Zoo models (`robotdiff models ...`), and runs
reproducible corpus benchmarks (`robotdiff benchmark`).

## Core diff & audit command

```bash
robotdiff OLD [NEW] [OPTIONS]
```

Inputs `OLD` and `NEW` accept:
- Local file paths (`.urdf`, `.xacro`, `.sdf`, `.xml`/MJCF, `.usda`/`.usd`/`.usdc`)
- Git revision specs (e.g., `HEAD~1:robots/arm.urdf`)
- Model Zoo identifiers (e.g., `zoo:franka_emika_panda`, `zoo:franka_emika_panda@mjcf`, `model:anymal_b`)

Common options:
- `--format, -f [terminal|markdown|json|sarif]`: output format
- `--output, -o PATH`: write formatted report to file
- `--impact-output PATH`: write machine-readable engineering impact JSON
- `--config PATH`: explicit `.robotdiff.yml` policy config
- `--srdf PATH [--srdf NEW.srdf]`: explicit MoveIt SRDF file(s)
- `--pose SPEC` / `--pose-file PATH`: override joint positions (`j1=0.5,j2=-0.3`)
- `--xacro-arg NAME=VALUE`: supply Xacro arguments (repeatable)
- `--render FILE.png`, `--render-svg FILE.svg`, `--render-html FILE.html`, `--views [iso|quad]`
- `--ee-link NAME`: end-effector link for Jacobian/workspace checks
- `--sweep N`: Monte Carlo joint sample count (`0` disables)
- `--fail-on-regression`: exit `1` on `Severity.ERROR` regressions
- `--cache-dir PATH`, `--offline`, `--registry PATH`: control Model Zoo lookup when resolving `zoo:<id>`
- `--version, -V`: print version and exit

## Model Zoo subcommands (`robotdiff models`)

### `robotdiff models list`
List curated physical models from the bundled or custom registry:

```bash
robotdiff models list [--format table|json] [--category CAT] [--ecosystem ECO] [--status STATUS] [--limit N] [--registry PATH]
```

### `robotdiff models search QUERY`
Search by ID, name, or manufacturer:

```bash
robotdiff models search QUERY [--category CAT] [--format-type FMT] [--ecosystem ECO] [--status STATUS] [--redistribution-only] [--json] [--limit N] [--registry PATH]
```

### `robotdiff models info MODEL_ID`
Display full metadata, format representations, licensing status, integrity hashes, and validation results:

```bash
robotdiff models info franka_emika_panda [--json] [--registry PATH]
```

### `robotdiff models fetch MODEL_ID`
Download on demand into the persistent local cache (`ROBOTDIFF_CACHE_DIR`, default platform user cache):

```bash
robotdiff models fetch MODEL_ID [--format-type FMT] [--all-formats] [--cache-dir PATH] [--offline] [--verify/--no-verify] [--force] [--max-cache-mb MB] [--json] [--registry PATH]
```

### `robotdiff models validate [MODEL_IDS...]`
Run isolated worker checks (parse, hierarchy, joint limits, mass/inertia, meshes, FK, Jacobian, gravity, collision, render, impact):

```bash
robotdiff models validate [MODEL_IDS...] [--stage 50|100|...|500] [--all] [--category CAT] [--format-type FMT] [--all-formats] [--cache-dir PATH] [--offline] [--no-render] [--timeout SEC] [--memory-mib MIB] [--max-cache-mb MB] [--output PATH] [--update-registry] [--json] [--registry PATH]
```

### `robotdiff models cache [status|prune|clear]`
Inspect, LRU-prune (`--max-cache-mb`), or clear (`[MODEL_ID]`) the local Model Zoo cache:

```bash
robotdiff models cache status [--cache-dir PATH] [--json]
robotdiff models cache prune --max-cache-mb 2048 [--cache-dir PATH] [--json]
robotdiff models cache clear [MODEL_ID] [--cache-dir PATH] [--json]
```

## Corpus benchmark (`robotdiff benchmark`)

Run reproducible incremental Model Zoo benchmarks:

```bash
robotdiff benchmark [--stage 50|100|...|500] [--all] [--category CAT] [--format-type FMT] [--all-formats] [--limit N] [--cache-dir PATH] [--offline] [--no-render] [--timeout SEC] [--memory-mib MIB] [--max-cache-mb MB] [--output PATH] [--update-registry] [--json] [--registry PATH]
```

Note: In Linux subprocess benchmarks, `--memory-mib` enforces POSIX `RLIMIT_AS` virtual-address bounds (`resource` module, unavailable on Windows).
