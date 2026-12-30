# Reproducible Benchmark Tables (`v1.5.0rc1`)

All values below are reproduced verbatim from the pinned benchmark artifacts in `validation/` without combining distinct commits or suppressing failures.

---

## Table 1 — Full-Corpus Compatibility (`645` Representations / `500` Physical Robots)

Source: [`validation/zoo_full_645_results.json`](../validation/zoo_full_645_results.json) (`git_commit: 2971c4258fcee5438c2e3d87a04e914442e978ed`, bounded `--max-cache-mb 12288 --memory-mib 4096 --timeout 120 --workers 10`, elapsed `10,252.836 s`):

| Scope / Format | `passed` | `partially_supported` | `unsupported` | `upstream_invalid` | `unresolved` | `failed` | Total |
|---|---:|---:|---:|---:|---:|---:|---:|
| **URDF** | 142 | 47 | 0 | 3 | 33 | 0 | **225** |
| **Xacro** | 80 | 139 | 14 | 0 | 26 | 0 | **259** |
| **MJCF** | 74 | 5 | 29 | 1 | 0 | 0 | **109** |
| **SDF** | 16 | 16 | 6 | 10 | 1 | 0 | **49** |
| **OpenUSD** | 0 | 2 | 0 | 1 | 0 | 0 | **3** |
| **All Representations** | **312** | **209** | **49** | **15** | **60** | **0** | **645** |
| **Distinct Physical Robots** | **226** | **179** | **31** | **10** | **54** | **0** | **500** |

Measured resource envelope across `645` runs:
- Worker wall time (`n = 645`): `min = 0.000 s`, `median = 1.076 s`, `p95 = 4.838 s`, `max = 11.060 s`
- Peak worker RSS (`n = 609` parsed/executed): `min = 139,140 KiB`, `median = 156,088 KiB`, `p95 = 791,192 KiB`, `max = 1,715,964 KiB` (`openarm_v1@mjcf`)
- Peak observed cache footprint: `12,881,694,944` bytes (`12,284.94 MiB <= 12,288 MiB`)

---

## Table 2 — Independent Multi-Engine Numerical Accuracy (`124` Robots, `100` Poses/Robot)

Source: [`validation/zoo_numerical_100_results.json`](../validation/zoo_numerical_100_results.json) (`seed = 20261228`, `130` targeted -> `124` evaluated physical robots / `165` runs; `111` passed all applicable checks, `57` passed moving floating-base $SE(3)$, `109` passed all Coal collision + clearance checks):

| Reference Engine | Quantity | Pass / Total | Median Max Error | Worst Max Error | Tolerance | Notes |
|---|---|---:|---:|---:|---:|---|
| **Pinocchio 4.1.0** | Total mass (kg) | 105 / 105 | `2.22e-16` | `1.71e-13` | `1e-8` | Free-flyer preserves root inertia |
| **Pinocchio 4.1.0** | Composite CoM (m) | 105 / 105 | `1.05e-16` | `1.00e-15` | `1e-8` | Matching world tree |
| **Pinocchio 4.1.0** | Composite Inertia ($3\times 3$) | 102 / 105 | `6.90e-16` | `3.35e-08` | `1e-8` | 3 `turtlebot3_*` `${namespace}` literals |
| **Pinocchio 4.1.0** | FK translation (m) | 102 / 102 | `3.65e-16` | `1.26e-15` | `1e-8` | 3 single-link NA |
| **Pinocchio 4.1.0** | FK orientation (rad) | 102 / 102 | `4.27e-16` | `1.32e-15` | `1e-8` | Geodesic `atan2` error |
| **Pinocchio 4.1.0** | Jacobian ($6\times n$) | 87 / 87 | `6.66e-16` | `2.78e-15` | `1e-8` | `LOCAL_WORLD_ALIGNED` |
| **Pinocchio 4.1.0** | Gravity loads | 100 / 100 | `2.33e-15` | `7.65e-14` | `1e-8` | $\mathbf{g} = [0, 0, -9.80665]$ |
| **MuJoCo 4.2.0** | Total mass (kg) | 59 / 60 | `6.66e-16` | `9.41e-05` | `1e-8` | `google_robot@mjcf` nonplanar OBJ quad |
| **MuJoCo 4.2.0** | Composite CoM (m) | 59 / 60 | `3.44e-16` | `8.30e-07` | `1e-8` | `google_robot@mjcf` nonplanar quad |
| **MuJoCo 4.2.0** | Composite Inertia ($3\times 3$) | 59 / 60 | `7.32e-16` | `5.42e-06` | `1e-8` | `google_robot@mjcf` nonplanar quad |
| **MuJoCo 4.2.0** | FK translation (m) | 60 / 60 | `3.94e-16` | `1.47e-15` | `1e-8` | Non-identity root preserved |
| **MuJoCo 4.2.0** | FK orientation (rad) | 60 / 60 | `8.17e-16` | `2.54e-15` | `1e-8` | Exact world transforms |
| **MuJoCo 4.2.0** | Jacobian ($6\times n$) | 58 / 58 | `9.99e-16` | `4.11e-15` | `1e-8` | Body-anchored freejoint |
| **MuJoCo 4.2.0** | Gravity loads | 57 / 58 | `4.66e-15` | `2.20e-04` | `1e-8` | `google_robot@mjcf` mass delta |
| **Coal 3.0.3** | Minimum clearance (m) | 152 / 152 | `4.01e-07` | `5.55e-05` | `2.0e-4` | All active pairs evaluated |
| **Coal 3.0.3** | Collision agreement | 143 / 152 | — | — | `2.0e-4` | 9 grazing convex-hull pairs |

---

## LaTeX Snippet (Ready for Paper Inclusion)

```latex
\begin{table}[t]
\centering
\caption{RobotDiff Model Zoo Corpus Outcomes (Commit \texttt{2971c42}, 0 Crashes)}
\label{tab:corpus-645}
\begin{tabular}{lrrrrrr}
\toprule
Format & Passed & Partial & Unsupported & Upstream Invalid & Unresolved & Total \\
\midrule
URDF & 142 & 47 & 0 & 3 & 33 & 225 \\
Xacro & 80 & 139 & 14 & 0 & 26 & 259 \\
MJCF & 74 & 5 & 29 & 1 & 0 & 109 \\
SDF & 16 & 16 & 6 & 10 & 1 & 49 \\
OpenUSD & 0 & 2 & 0 & 1 & 0 & 3 \\
\midrule
All Representations & 312 & 209 & 49 & 15 & 60 & 645 \\
Distinct Physical Robots & 226 & 179 & 31 & 10 & 54 & 500 \\
\bottomrule
\end{tabular}
\end{table}
```

Reproduce figures directly with:

```bash
uv run python scripts/generate_release_figures.py
```
