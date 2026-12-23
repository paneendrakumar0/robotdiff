# Three reproducible engineering reviews

Run the local commands after the [README quickstart](../README.md#quickstart).
These demonstrations show model-based calculations and structural differences;
they do not establish hardware safety or controller behavior.

## 1. Unexpected payload and inertia change

```bash
uv run robotdiff examples/six_dof_arm/v1.urdf examples/six_dof_arm/v2.urdf \
  --format json --output /tmp/robotdiff-payload.json \
  --impact-output /tmp/robotdiff-impact.json
```

Observed on 2026-12-23: total modeled mass changed from 20.6 kg to 22.8 kg
(+2.2 kg), and the modeled center of mass shifted 69.95 mm. The JSON records
the full composite inertia tensors and their delta. Review the model change
and the calculation separately from any claim about a physical robot.

## 2. Joint-limit regression

Generate a copy of the example model with a narrower elbow upper limit.
The original model remains untouched.

```bash
uv run python - <<'PY'
from lxml import etree
tree = etree.parse('examples/six_dof_arm/v1.urdf')
tree.xpath('//joint[@name="j3_elbow"]')[0].find('limit').set('upper', '1.0')
tree.write('/tmp/robotdiff-joint-limit.urdf', encoding='utf-8', xml_declaration=True)
PY
uv run robotdiff examples/six_dof_arm/v1.urdf /tmp/robotdiff-joint-limit.urdf \
  --format json --output /tmp/robotdiff-joint-limit.json
```

The `joints.modified` entry for `j3_elbow` records `upper_old: 2.6` and
`upper_new: 1.0`. This structural change currently does **not** create a
default regression error; teams must review it or add a suitable policy gate.

## 3. Robot review inside a GitHub PR

[Draft PR #2](https://github.com/paneendrakumar0/robotdiff/pull/2) applied a
controlled +3.2 kg mass change with a 0.5 kg budget. The
[Action run](https://github.com/paneendrakumar0/robotdiff/actions/runs/51362110182)
failed as expected, uploaded SARIF, updated the sticky comment, rendered an
inline image, and uploaded a report artifact. The PR was closed without merge.
See the exact [integration evidence](../validation/GITHUB_INTEGRATION.md).
