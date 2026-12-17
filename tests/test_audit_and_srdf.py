"""Unit and CLI tests for single-robot health audit mode, sensor shifts, and MoveIt SRDF diffs."""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest
from PIL import Image
from typer.testing import CliRunner

from robotdiff.ci import detect_changed_robot_files
from robotdiff.cli import app
from robotdiff.config import load_config
from robotdiff.diff_engine import Severity, audit_model, diff_models
from robotdiff.formatters import format_json, format_markdown, format_terminal
from robotdiff.git_refs import run_git
from robotdiff.parsers import load_robot, parse_mjcf_string, parse_sdf_string
from robotdiff.srdf import parse_srdf

FIXTURES = Path(__file__).parent / "fixtures"
runner = CliRunner()


def test_single_robot_audit_cli_terminal_markdown_json_and_render(tmp_path: Path) -> None:
    v1 = str(FIXTURES / "arm_v1.urdf")
    bad = str(FIXTURES / "arm_v2_bad_inertia.urdf")
    png_out = tmp_path / "audit.png"
    html_out = tmp_path / "audit.html"

    # Healthy single robot -> exit code 0 even with --fail-on-regression
    res_ok = runner.invoke(
        app,
        [
            v1,
            "--pose",
            "elbow_joint=0.4",
            "--render",
            str(png_out),
            "--render-html",
            str(html_out),
            "--fail-on-regression",
        ],
    )
    assert res_ok.exit_code == 0
    assert "robotdiff Audit" in res_ok.stdout
    assert "9.6000 kg" in res_ok.stdout
    assert png_out.is_file()
    with Image.open(png_out) as img:
        assert img.size == (1600, 900)
    assert html_out.is_file()
    assert "robotdiff audit | arm_3dof" in html_out.read_text(encoding="utf-8")

    # Markdown output
    res_md = runner.invoke(app, [v1, "--format", "markdown"])
    assert res_md.exit_code == 0
    assert "## robotdiff Audit Report: `arm_3dof`" in res_md.stdout
    assert "**Total Mass** | 9.6000 kg" in res_md.stdout

    # JSON output schema & values
    res_json = runner.invoke(app, [v1, "--format", "json"])
    assert res_json.exit_code == 0
    payload = json.loads(res_json.stdout)
    assert payload["schema_version"] == "1.0"
    assert payload["mode"] == "audit"
    assert payload["has_errors"] is False
    assert payload["summary"]["total_mass_kg"] == math.fsum([3.0, 3.0, 2.4, 1.2])
    assert payload["summary"]["dof_count"] == 3

    # Failing single robot (--fail-on-regression -> exit 1)
    res_bad = runner.invoke(app, [bad, "--fail-on-regression"])
    assert res_bad.exit_code == 1
    assert "triangle_inequality_violation" in res_bad.stdout


def test_single_robot_audit_catches_self_collision_and_policy_budget(tmp_path: Path) -> None:
    clashing_urdf = tmp_path / "clash.urdf"
    clashing_urdf.write_text(
        """<robot name="clash_arm">
  <link name="base_link">
    <inertial>
      <mass value="5.0"/>
      <inertia ixx="0.1" iyy="0.1" izz="0.1" ixy="0" ixz="0" iyz="0"/>
    </inertial>
    <collision><geometry><box size="0.3 0.3 0.2"/></geometry></collision>
  </link>
  <joint name="j1" type="revolute">
    <parent link="base_link"/><child link="arm_a"/>
    <origin xyz="0 0 0.2"/>
    <limit lower="-1.5" upper="1.5" effort="10" velocity="1"/>
  </joint>
  <link name="arm_a">
    <inertial>
      <mass value="2.0"/>
      <inertia ixx="0.02" iyy="0.02" izz="0.02" ixy="0" ixz="0" iyz="0"/>
    </inertial>
    <collision>
      <origin xyz="0.2 0 0"/><geometry><box size="0.4 0.05 0.05"/></geometry>
    </collision>
  </link>
  <joint name="j2" type="revolute">
    <parent link="arm_a"/><child link="arm_b"/>
    <origin xyz="0.4 0 0"/>
    <limit lower="-3.14" upper="3.14" effort="10" velocity="1"/>
  </joint>
  <link name="arm_b">
    <inertial>
      <mass value="2.0"/>
      <inertia ixx="0.02" iyy="0.02" izz="0.02" ixy="0" ixz="0" iyz="0"/>
    </inertial>
    <collision>
      <origin xyz="-0.4 0 -0.2"/><geometry><box size="0.18 0.18 0.18"/></geometry>
    </collision>
  </link>
</robot>
""",
        encoding="utf-8",
    )

    res_col = runner.invoke(app, [str(clashing_urdf), "--fail-on-regression", "--format", "json"])
    assert res_col.exit_code == 1
    payload = json.loads(res_col.stdout)
    assert any(r["code"] == "self_collision" for r in payload["regressions"])

    # Tight gravity utilization policy gate in audit mode
    cfg_path = tmp_path / ".robotdiff.yml"
    cfg_path.write_text("budgets:\n  max_gravity_torque_utilization_pct: 5.0\n", encoding="utf-8")
    res_pol = runner.invoke(
        app,
        [str(FIXTURES / "arm_v1.urdf"), "--config", str(cfg_path), "--fail-on-regression"],
    )
    assert res_pol.exit_code == 1
    assert "policy_budget_exceeded" in res_pol.stdout
    assert load_config(cfg_path).budgets.max_gravity_torque_utilization_pct == 5.0


def test_sensor_extraction_across_formats_and_shift_warning() -> None:
    s1 = load_robot(FIXTURES / "arm_sensors_v1.urdf")
    s2 = load_robot(FIXTURES / "arm_sensors_v2.urdf")
    rep = diff_models(s1, s2)

    by_name = {sd.name: sd for sd in rep.sensor_diffs}
    assert set(by_name) == {"wrist_camera", "base_imu"}

    # Upstream link1 extended by +80 mm without editing wrist_camera mount -> WARNING
    cam = by_name["wrist_camera"]
    assert cam.status == "modified"
    assert cam.mount_changed is False
    assert cam.world_shift_mm == pytest.approx(80.0, abs=1e-6)

    # base_imu mount was edited directly (+20 mm) -> mount_changed=True, NO unexpected shift warning
    imu = by_name["base_imu"]
    assert imu.status == "modified"
    assert imu.mount_changed is True
    assert imu.world_shift_mm == pytest.approx(20.0, abs=1e-6)

    shifted_warnings = [r for r in rep.regressions if r.code == "sensor_frame_shifted"]
    assert len(shifted_warnings) == 1
    assert shifted_warnings[0].target == "wrist_camera"
    assert shifted_warnings[0].severity == Severity.WARNING

    md = format_markdown(rep)
    assert "### Sensors" in md
    assert "wrist_camera" in md
    term = format_terminal(rep)
    assert "Sensor & Frame Changes" in term
    parsed = json.loads(format_json(rep))
    assert len(parsed["sensors"]) == 2

    # SDF and MJCF sensor/camera/site extraction
    sdf_model = parse_sdf_string(
        """<sdf version="1.8">
  <model name="sdf_bot">
    <link name="base_link">
      <sensor name="head_lidar" type="gpu_lidar"><pose>0.1 0 0.2 0 0 0</pose></sensor>
    </link>
  </model>
</sdf>"""
    )
    assert [(s.name, s.kind) for s in sdf_model.sensors] == [("head_lidar", "gpu_lidar")]

    mjcf_model = parse_mjcf_string(
        """<mujoco model="mj_bot">
  <worldbody>
    <body name="ee">
      <camera name="eye_cam" pos="0 0 0.05"/>
      <site name="tcp_site" pos="0 0 0.1"/>
    </body>
  </worldbody>
</mujoco>"""
    )
    assert {(s.name, s.kind) for s in mjcf_model.sensors} == {
        ("eye_cam", "camera"),
        ("tcp_site", "site"),
    }


def test_srdf_diff_and_stale_reference_detection(tmp_path: Path) -> None:
    v1_path = FIXTURES / "arm_v1.urdf"
    v2_path = FIXTURES / "arm_v2.urdf"
    s1_path = FIXTURES / "arm_v1.srdf"
    s2_path = FIXTURES / "arm_v2.srdf"

    # Explicit --srdf OLD_SRDF NEW_SRDF through CLI
    res_valid = runner.invoke(
        app,
        [
            str(v1_path),
            str(v2_path),
            "--srdf",
            str(s1_path),
            str(s2_path),
            "--format",
            "json",
            "--fail-on-regression",
        ],
    )
    assert res_valid.exit_code == 0
    payload = json.loads(res_valid.stdout)
    srdf_json = payload["srdf"]
    assert srdf_json["group_states"]["added"] == ["manipulator.ready"]
    assert srdf_json["group_states"]["modified"][0]["changed_joints"]["elbow_joint"] == [0.0, 0.25]
    assert srdf_json["disabled_collisions"]["added"] == [["base_link", "link2"]]
    assert srdf_json["stale_references_count"] == 0

    # Sibling auto-detection when --srdf is omitted
    res_auto = runner.invoke(app, [str(v1_path), str(v2_path), "--format", "markdown"])
    assert res_auto.exit_code == 0
    assert "### MoveIt SRDF" in res_auto.stdout
    assert "manipulator.ready" in res_auto.stdout

    # Rename link3 -> ee_gripper in new URDF while SRDF keeps referencing link3 -> ERROR
    renamed_urdf = tmp_path / "arm_renamed.urdf"
    renamed_urdf.write_text(
        v2_path.read_text(encoding="utf-8").replace('name="link3"', 'name="ee_gripper"').replace(
            'link="link3"', 'link="ee_gripper"'
        ),
        encoding="utf-8",
    )
    res_stale = runner.invoke(
        app,
        [
            str(v1_path),
            str(renamed_urdf),
            "--srdf",
            str(s1_path),
            str(s2_path),
            "--fail-on-regression",
            "--format",
            "json",
        ],
    )
    assert res_stale.exit_code == 1
    stale_payload = json.loads(res_stale.stdout)
    stale_codes = [r for r in stale_payload["regressions"] if r["code"] == "stale_srdf_reference"]
    assert any(r["target"] == "link3" and r["severity"] == "error" for r in stale_codes)

    # Single-robot audit with stale SRDF catches missing joint too
    bad_srdf = tmp_path / "bad.srdf"
    bad_srdf.write_text(
        '<robot name="arm_3dof"><group name="arm"><joint name="ghost_joint"/></group></robot>',
        encoding="utf-8",
    )
    audit_rep = audit_model(load_robot(v1_path), srdf=parse_srdf(bad_srdf))
    assert audit_rep.has_errors
    assert any(
        r.code == "stale_srdf_reference" and r.target == "ghost_joint"
        for r in audit_rep.regressions
    )


def test_ci_detects_usda_robot_changes(tmp_path: Path) -> None:
    repo = tmp_path / "repo"
    repo.mkdir()
    run_git(["init"], cwd=repo)
    run_git(["config", "user.name", "Tester"], cwd=repo)
    run_git(["config", "user.email", "tester@example.com"], cwd=repo)

    usd_file = repo / "arm.usda"
    usd_file.write_text((FIXTURES / "arm_v1.usda").read_text(encoding="utf-8"), encoding="utf-8")
    run_git(["add", "arm.usda"], cwd=repo)
    run_git(["commit", "-m", "init"], cwd=repo)

    usd_file.write_text(
        usd_file.read_text(encoding="utf-8").replace("physics:mass = 1.2", "physics:mass = 2.0"),
        encoding="utf-8",
    )
    run_git(["add", "arm.usda"], cwd=repo)
    run_git(["commit", "-m", "bump payload"], cwd=repo)

    changes = detect_changed_robot_files("HEAD~1", "HEAD", cwd=repo)
    assert [(c.new_path, c.status) for c in changes] == [("arm.usda", "modified")]
