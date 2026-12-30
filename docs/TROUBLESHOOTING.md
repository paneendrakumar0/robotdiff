# Troubleshooting Guide

Common errors, platform caveats, and solutions when using RobotDiff CLI, Model Zoo, CI Action, and MCP.

---

## 1. Visual `.dae` (COLLADA) Meshes Render as Box Placeholders

- **Symptom:** URDFs referencing `.dae` meshes show box fallback markers in PNG/SVG/HTML outputs, or `pycollada` is not installed.
- **Why:** Base `pip install robotdiff` keeps runtime dependencies lightweight (`pycollada` is an optional codec). In `v1.5.0rc1`, HTML/PNG/SVG rendering and GJK collision safely fall back to marker boxes or skip missing codecs without crashing.
- **Fix:** Install the optional COLLADA extra when full `.dae` geometry rendering is required:
  ```bash
  pip install "robotdiff[collada]"
  ```

---

## 2. `Automatic download blocked` on Universal Robots / OEM Models

- **Symptom:** `robotdiff models fetch universal_robots_ur5e --format-type xacro` fails with `Automatic download blocked ... Manufacturer UR Graphical T&Cs prohibit unrestricted auto-download`.
- **Why:** Out of **500 cataloged robots**, **41 physical robots** carry restrictive OEM graphical/CAD terms, non-commercial (`CC-BY-NC-*`), no-derivatives (`CC-BY-ND-*`), or uncertain (`NOASSERTION`) mesh provenance (`redistribution_allowed=false, auto_download_allowed=false`). Note that multi-format robots may have permissive alternate formats (e.g. `universal_robots_ur5e@mjcf` uses `BSD-3-Clause`).
- **Fix:**
  - Prefer permissive formats where available (`robotdiff models info <model_id>` or `robotdiff models search <query> --redistribution-only`), **OR**
  - Pass `--accept-restricted-license` only after verifying that upstream terms permit your specific local evaluation:
    ```bash
    robotdiff models fetch universal_robots_ur5e --format-type xacro --accept-restricted-license
    ```

---

## 3. `Git checkout exceeded cache budget` or `RLIMIT_AS` / Worker Memory Limits

- **Symptom:** Large Model Zoo models (`openarm_v1`, high-poly assets) or constrained environments fail with virtual memory errors or cache budget rejections.
- **Why:**
  - Isolated workers (`run_zoo_full_645.py`, `robotdiff models validate`) set POSIX `RLIMIT_AS`. Multi-threaded BLAS (`OPENBLAS_NUM_THREADS > 1`) can reserve gigabytes of virtual address space cleanly outside actual RSS!
  - Monolithic repos >`250 MiB` (`doosan_robots`, `elephantrobotics`, `rubicon`) intentionally trip `max_model_bytes = 250 MiB` (`ModelCache`) security bounds.
- **Fix:**
  - Export `OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1` before running `RLIMIT_AS`-bounded workers (`--memory-mib 4096`).
  - Raise `--max-cache-mb` (e.g. `4096`–`8192`) or prune stale slots (`robotdiff models cache prune --max-cache-mb 2048`).
  - Do **not** bypass `max_model_mb` unless auditing a trusted local mirror.

---

## 4. `Could not resolve '$(find ...)' without ROS installed`

- **Symptom:** Xacro expansion fails referencing an external package (`summit_xl_description`, `robotnik_sensors`, `pal_urdf_utils`).
- **Why:** RobotDiff operates **without ROS** by searching pinned workspace directories and `package.xml` / `model.config` roots (`package_map`). Descriptions spanning uninstalled external ROS repositories cannot expand offline without sourcing a ROS workspace.
- **Fix:** Either clone the sibling ROS package into a parent workspace directory (or set `ROBOTDIFF_PACKAGE_MAP='{"pkg_name": "/abs/path/to/pkg"}'`), or pass `--xacro-arg name=value` for missing caller arguments. In local trusted workspaces with ROS installed, Python callers can enable `load_robot(..., use_xacro_cli=True)`.

---

## 5. `Model ... is not cached for offline use`

- **Symptom:** Running `robotdiff zoo:<id>@<fmt> --offline` returns exit code `2`.
- **Fix:** Fetch the desired representation once while online using the same `--cache-dir` (or clear `ROBOTDIFF_OFFLINE=1`):
  ```bash
  robotdiff models fetch franka_emika_panda --format-type urdf --cache-dir ~/.cache/robotdiff/models
  robotdiff zoo:franka_emika_panda@urdf --cache-dir ~/.cache/robotdiff/models --offline
  ```

---

## 6. `Hard aggregate storage enforcement unavailable` (`--strict-storage` / `ROBOTDIFF_STRICT_STORAGE=1`)

- **Symptom:** Multi-file Git fetch refuses to run when strict storage enforcement is requested on an unbounded host filesystem (ext4/APFS/NTFS).
- **Fix:** On Linux, mount a size-bounded staging volume and point `ROBOTDIFF_STAGING_DIR` (or `--staging-dir`) to it, or use streamed archive retrieval (`prefer_streamed_archive=True` in `ModelCache`). On Windows/macOS, multi-file hard filesystem quotas are not enforced by unprivileged user processes.

---

## 7. Standalone CLI Audit Syntax (`robotdiff examples/.../v1.urdf`)

- **Symptom:** Running `robotdiff audit file.urdf` says `File does not exist`.
- **Why:** On the main `robotdiff` CLI, single-file audit is invoked directly via `robotdiff <FILE>` or `robotdiff diff <FILE>` (omitting the second file). Note that `audit` is a subcommand on **`robotdiff-hook audit`** and **`audit_robot`** in `robotdiff-mcp`.
