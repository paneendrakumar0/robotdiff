"""SDF world handling must disclose partial analysis."""

from pathlib import Path

from robotdiff.parsers.loader import load_robot


def test_multi_model_world_emits_explicit_warning(tmp_path: Path) -> None:
    path = tmp_path / "world.sdf"
    path.write_text(
        """<sdf version="1.8"><world name="demo">
  <model name="first"><link name="a"/></model>
  <model name="second"><link name="b"/></model>
</world></sdf>"""
    )
    model = load_robot(path)
    assert any(w.code == "unsupported_multi_model_world" for w in model.warnings)
