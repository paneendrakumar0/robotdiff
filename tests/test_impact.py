"""Engineering impact output must keep calculations separate from conclusions."""

import json
from pathlib import Path

from typer.testing import CliRunner

from robotdiff.cli import app


def test_impact_output_categories(tmp_path: Path) -> None:
    fixtures = Path(__file__).parent / "fixtures"
    path = tmp_path / "impact.json"
    result = CliRunner().invoke(
        app,
        [
            str(fixtures / "arm_v1.urdf"),
            str(fixtures / "arm_v2.urdf"),
            "--impact-output",
            str(path),
            "--sweep",
            "12",
            "--format",
            "json",
        ],
    )
    assert result.exit_code == 0, result.output
    impact = json.loads(path.read_text())
    assert impact["calculated_physical_changes"]["mass_delta_kg"] != 0
    assert impact["verified_structural_changes"]["modified_links"]
    assert "global extrema" in impact["numerical_approximations"][0]
    assert len(impact["unsupported_conclusions"]) == 3
