# Third-party license and dependency audit

Updated: 2026-12-30. Covers `robotdiff` source code, packaging metadata,
direct and transitive runtime dependencies, optional extras, bundled examples,
and external benchmark corpora (matching [`SBOM.json`](SBOM.json)).

## 1. Package license

- **Repository [`LICENSE`](../LICENSE):** MIT License (`Copyright (c) 2026 Paneendra Kumar`).
- **[`pyproject.toml`](../pyproject.toml):** PEP 639 metadata (`license = "MIT"`,
  `license-files = ["LICENSE"]`, `requires-python = ">=3.10"`).

## 2. Transitive runtime dependencies

Inspected from a clean Python `3.11.18` wheel installation via
`importlib.metadata` and recorded in [`SBOM.json`](SBOM.json):

| Package | Version | Reported license | Category |
|---|---:|---|---|
| `annotated-doc` | `0.0.7` | `MIT` | Permissive |
| `annotated-types` | `0.9.0` | `MIT` | Permissive |
| `contourpy` | `1.3.3` | BSD 3-Clause License | Permissive |
| `cycler` | `0.12.1` | BSD 3-Clause License | Permissive |
| `fonttools` | `4.69.1` | `MIT` | Permissive |
| `kiwisolver` | `1.5.1` | Modified BSD | Permissive |
| `lxml` | `6.2.1` | `BSD-3-Clause` | Permissive |
| `markdown-it-py` | `4.4.0` | MIT License | Permissive |
| `matplotlib` | `3.11.2` | Matplotlib License (PSF-based) | Permissive |
| `mdurl` | `0.1.2` | MIT License | Permissive |
| `numpy` | `2.4.6` | `BSD-3-Clause AND 0BSD AND MIT AND Zlib AND CC0-1.0` | Permissive |
| `packaging` | `26.4` | `Apache-2.0 OR BSD-2-Clause` | Permissive |
| `pillow` | `13.0.0` | `MIT-CMU` | Permissive |
| `pydantic` | `2.14.4` | `MIT` | Permissive |
| `pydantic-core` | `2.50.5` | `MIT` | Permissive |
| `Pygments` | `2.21.1` | `BSD-2-Clause` | Permissive |
| `pyparsing` | `3.3.4` | `MIT` | Permissive |
| `python-dateutil` | `4.0.0` | `BSD-3-Clause` | Permissive |
| `PyYAML` | `6.0.5` | `MIT` | Permissive |
| `rich` | `15.0.0` | `MIT` | Permissive |
| `scipy` | `1.17.1` | BSD 3-Clause License | Permissive |
| `shellingham` | `1.5.4` | `ISC` | Permissive |
| `trimesh` | `5.2.6` | MIT License | Permissive |
| `typer` | `0.32.0` | `MIT` | Permissive |
| `typing_extensions` | `4.16.0` | `PSF-2.0` | Permissive |
| `typing-inspection` | `0.4.5` | `MIT` | Permissive |
| `tzdata` | `2026.6` | `Apache-2.0` | Permissive |

All 27 direct and transitive runtime dependencies use permissive OSI-approved
licenses (MIT, BSD-2/3-Clause, Apache-2.0, ISC, PSF-2.0, MIT-CMU, Matplotlib/PSF).
No GPL, LGPL, AGPL, or proprietary runtime dependencies are present.

Optional extra `robotdiff[collada]` declares `pycollada>=0.8` (resolved in
`uv.lock` as `pycollada==0.9.3`, `BSD-3-Clause`) for `.dae` Collada mesh
rendering/collision; without it, RobotDiff falls back gracefully when
rendering models with `.dae` geometry. Optional development/validation tools
(`pytest`, `pytest-cov`, `ruff`, `hypothesis`, `pre-commit`) and external
reference libraries (`mujoco`, `pinocchio`, `coal`, `usd-core`) are not
required at runtime and are not declared in `project.dependencies`.

For the 500-robot Model Zoo corpus license audit (`459` clear for
redistribution, `41` restricted/uncertain models gated by default behind
`--accept-restricted-license`), see [`ZOO_LICENSE_REVIEW.md`](ZOO_LICENSE_REVIEW.md).

## 3. Repository assets vs. unbundled benchmark corpora

- **`examples/six_dof_arm/` (`v1.urdf`, `v2.urdf`, `v1.xml`, `v1.sdf`, `v1.usda`)**:
  Original repository-authored synthetic fixtures distributed under the project's
  MIT license.
- **Validation benchmark manifests:**
  - [`manifest.json`](manifest.json) (100 entries): `33` `Apache-2.0`, `67` `NOASSERTION`.
  - [`manifest_extra.json`](manifest_extra.json) (7 entries): `2` `Apache-2.0`,
    `2` `BSD-3-Clause`, `3` `NOASSERTION`.

Third-party benchmark repositories are cloned on demand into git-ignored local
cache (`validation/.model-cache/`) for validation only and are **never** bundled
inside `robotdiff` wheels or source distributions. Consequently, upstream
`NOASSERTION` benchmark entries create no redistribution exposure for the
published Python package; each upstream model requires independent license
clearance if redistributed separately.
