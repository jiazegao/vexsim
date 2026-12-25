import pytest

from tests.conftest import EXAMPLE_FIELD, EXAMPLE_ROBOT, ROOT
from vexsim.cli import main


def test_validate_example(capsys):
    code = main(["validate-config", str(EXAMPLE_ROBOT), "--field", str(EXAMPLE_FIELD)])
    out = capsys.readouterr().out
    assert code == 0
    assert "Result: OK (0 error(s), 0 warning(s))" in out
    assert "450 rpm" in out and "76.6 in/s" in out
    assert "144.0 x 144.0 in" in out
    out.encode("ascii")  # output must survive any Windows console code page


def test_validate_reports_errors(tmp_path, capsys):
    bad = tmp_path / "bad.yaml"
    text = EXAMPLE_ROBOT.read_text(encoding="utf-8")
    bad.write_text(text.replace("port: 13", "port: 1"), encoding="utf-8")
    code = main(["validate-config", str(bad)])
    out = capsys.readouterr().out
    assert code == 1
    assert "sensors[3]: port 1 is already used by drivetrain.gearing.left.motors[0]" in out
    assert "Result: INVALID (1 error(s), 0 warning(s))" in out


def test_strict_fails_on_warnings(tmp_path, capsys):
    warn = tmp_path / "warn.yaml"
    text = EXAMPLE_ROBOT.read_text(encoding="utf-8")
    warn.write_text(text.replace("[15, 15]", "[19, 15]"), encoding="utf-8")
    assert main(["validate-config", str(warn), "-q"]) == 0
    assert main(["validate-config", str(warn), "-q", "--strict"]) == 1
    out = capsys.readouterr().out
    assert "body.footprint_in" in out
    assert "name        " not in out  # --quiet hides the summary


def test_missing_file(tmp_path, capsys):
    assert main(["validate-config", str(tmp_path / "nope.yaml")]) == 1
    assert "file not found" in capsys.readouterr().out


def test_version_and_usage(capsys):
    with pytest.raises(SystemExit) as info:
        main(["--version"])
    assert info.value.code == 0
    assert "vexsim 0.1.0" in capsys.readouterr().out
    with pytest.raises(SystemExit) as info:
        main([])
    assert info.value.code == 2


def test_tank_only_commands_reject_holonomic_robots(capsys):
    xdrive = str(ROOT / "examples" / "robots" / "xdrive_4m.yaml")
    assert main(["drift", xdrive]) == 1
    assert "drift runs need a differential drivetrain, not xdrive" in capsys.readouterr().out
    assert main(["odometry", xdrive]) == 1
    assert "odometry scripts drive the gearing groups 'left' and 'right'" in (
        capsys.readouterr().out
    )


def test_run_passes_environment_variables(capsys, monkeypatch):
    import os

    monkeypatch.setenv("VEXSIM_PORT_TEST", "")  # restored afterwards
    args = ["run", str(EXAMPLE_ROBOT), "--headless", "--seconds", "0.01"]
    assert main([*args, "--env", "NO_EQUALS_SIGN"]) == 1
    assert "--env needs KEY=VALUE" in capsys.readouterr().out
    assert main([*args, "--env", "VEXSIM_PORT_TEST=a=b"]) == 0
    assert os.environ["VEXSIM_PORT_TEST"] == "a=b"  # a Python program runs in this process


def test_calibrate_without_a_log_prints_the_drive_model_of_the_config(capsys):
    """An FBLib project's planned motions drive with numbers its own code has to give: those of
    a robot not logged yet come from its config, by the command that fits them to a log."""
    from vexsim.calibration.feedforward import characterize, drive_cpp
    from vexsim.config import load_robot

    model = characterize(load_robot(EXAMPLE_ROBOT))
    assert main(["calibrate", str(EXAMPLE_ROBOT)]) == 0
    out = capsys.readouterr().out
    assert model.describe() in out
    said = "For a project on FBLib, add to its ChassisConfig, after any stallTimeoutMs:"
    assert f"{said}\n  {drive_cpp(load_robot(EXAMPLE_ROBOT), model)}\n" in out
    # what only a log or a session takes, and a drive with no left and right sides
    assert main(["calibrate", str(EXAMPLE_ROBOT), "--fit", "none"]) == 1
    assert "error: --fit is for a calibration session or a robot log" in capsys.readouterr().out
    assert main(["calibrate", str(ROOT / "examples" / "robots" / "mecanum_4m.yaml")]) == 1
    assert "this robot's is mecanum" in capsys.readouterr().out
