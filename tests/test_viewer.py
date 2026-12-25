"""Phase 5: the pygame viewer, driven headlessly with injected key events."""

import os

import pytest

pygame = pytest.importorskip("pygame")

from tests.conftest import EXAMPLE_ROBOT  # noqa: E402
from vexsim.config import load_robot  # noqa: E402
from vexsim.runtime.program import load_program  # noqa: E402
from vexsim.runtime.recorder import Log  # noqa: E402
from vexsim.runtime.simulation import Simulation  # noqa: E402
from vexsim.viz.viewer import KeyboardInput, LiveSource, ReplaySource, Viewer  # noqa: E402

CONFIG = load_robot(EXAMPLE_ROBOT)


@pytest.fixture
def driver_viewer():
    def factory():
        sim = Simulation(CONFIG, noise="ideal", echo=None)
        sim.start("driver")
        return sim

    viewer = Viewer(LiveSource(factory), headless=True)
    yield viewer
    pygame.quit()


def key(viewer, name, down=True):
    event_type = pygame.KEYDOWN if down else pygame.KEYUP
    viewer.handle(pygame.event.Event(event_type, key=pygame.key.key_code(name)))


def test_keyboard_drives_the_robot(driver_viewer):
    v = driver_viewer
    for _ in range(140):  # ~2.3 s: IMU calibrates
        v.frame(1 / 60)
    key(v, "w")
    for _ in range(60):
        v.frame(1 / 60)
    assert v.source.sim.controller.get_analog("LEFT_Y") == 127
    x, _, _ = v.source.sim.robot.pose
    assert x > 0.3
    key(v, "w", down=False)
    key(v, "d")
    for _ in range(30):
        v.frame(1 / 60)
    assert v.source.sim.robot.body_velocity[2] < -0.5  # turning clockwise


def test_pause_step_speed_and_restart(driver_viewer):
    v = driver_viewer
    v.frame(1 / 60)
    key(v, "space")
    t = v.source.time
    v.frame(1 / 60)
    assert v.source.time == t
    key(v, ".")
    assert v.source.time == pytest.approx(t + 0.001)
    key(v, "space")
    key(v, "=")
    assert v.speed == 2.0
    key(v, "-")
    key(v, "-")
    assert v.speed == 0.5
    key(v, "r")
    assert v.source.time == 0.0
    assert v.source.sim.input_source is v.keyboard


def test_keyboard_mapping():
    kb = KeyboardInput()
    kb.held = {"w", "a", "left shift", "q", "l"}
    analog, digital = kb.poll(0.0)
    assert analog == {"LEFT_Y": 63.0, "RIGHT_X": -63.0}
    assert digital == {"L1", "A"}
    kb.held = {"left ctrl", "t"}
    assert kb.poll(0.0) == ({}, {"UP"})


def test_autonomous_overlay_and_screenshot(tmp_path):
    program = load_program(
        os.path.join(os.path.dirname(EXAMPLE_ROBOT), "..", "programs", "tour.py")
    )

    def factory():
        sim = Simulation(CONFIG, program=program, noise="ideal", echo=None)
        sim.start("autonomous")
        return sim

    v = Viewer(LiveSource(factory), headless=True, speed=4.0)
    overlays = set()
    for _ in range(180):  # 4x speed: ~12 s of simulation through several motions
        v.frame(1 / 60)
        snap = v.source.snapshot()
        overlays |= {"target"} if snap.overlay_target else set()
        overlays |= {"path"} if snap.overlay_path is not None else set()
    assert overlays == {"target", "path"}  # point/pose targets, then pursuit/RAMSETE paths
    assert len(snap.wheels) == 6 and len(snap.motors) == 6
    out = tmp_path / "frame.png"
    v.save(str(out))
    assert out.stat().st_size > 5_000
    pygame.quit()


def test_replay_source(tmp_path):
    sim = Simulation(CONFIG, noise="ideal", echo=None)
    sim.start("driver")
    sim.robot.group("left").set_velocity(30)
    sim.run_for(3.0)
    log = Log.read(sim.recorder.write_csv(tmp_path / "log.csv"))
    source = ReplaySource(CONFIG, log)
    source.advance(1.5)
    snap = source.snapshot()
    assert snap.time == pytest.approx(1.5, abs=0.011) and "replay" in snap.phase
    source.advance(100)
    assert source.finished
    v = Viewer(source, headless=True)
    v.frame(1 / 60)
    pygame.quit()


def test_a_robot_its_own_rules_refuse_is_replayed_under_the_benchmarks(tmp_path, capsys):
    """A benchmark's report prints the command that replays its worst case. Where only the
    scenario's rules allow the robot, the command was refused."""
    from tests.conftest import EXAMPLE_ROBOT
    from vexsim.cli import main

    sim = Simulation(CONFIG, noise="ideal", echo=None)
    sim.start("driver")
    sim.run_for(0.5)
    log = sim.recorder.write_csv(tmp_path / "worst.csv")
    robot = tmp_path / "robot.yaml"  # (its drive has 66 W, and Override allows 55)
    robot.write_text("rules: override\n" + EXAMPLE_ROBOT.read_text(encoding="utf-8"), "utf-8")
    command = ["replay", str(robot), str(log), "--headless"]
    assert main(command) != 0 and "exceeds 55 W" in capsys.readouterr().out
    assert main([*command, "--rules", "pinnacle"]) == 0


def test_mecanum_strafes_on_the_arrow_keys_and_hits_walls(tmp_path):
    from tests.conftest import ROOT
    from vexsim.algorithms.localization.base import Pose

    mecanum = load_robot(ROOT / "examples" / "robots" / "mecanum_4m.yaml")

    def factory():
        sim = Simulation(mecanum, noise="ideal", start=Pose(0, 50, 0), echo=None)
        sim.start("driver")
        return sim

    v = Viewer(LiveSource(factory), headless=True)
    for _ in range(140):  # IMU calibration
        v.frame(1 / 60)
    key(v, "left")  # LEFT_X to the left: strafe toward +y, into the wall at y = 72
    for _ in range(120):
        v.frame(1 / 60)
    snap = v.source.snapshot()
    assert snap.true_pose.y == pytest.approx(72 - 7.5, abs=0.1)
    assert snap.wall_contacts
    assert all(y == pytest.approx(72, abs=0.1) for _, y in snap.wall_contacts)
    assert {round(w.roller_angle, 3) for w in snap.wheels} == {-0.785, 0.785}
    out = tmp_path / "mecanum.png"
    v.save(str(out))
    assert out.stat().st_size > 5_000
    pygame.quit()


def test_the_field_s_tape_is_drawn_under_the_robot():
    """The lines a run is judged by, which the viewer left out: a divider from wall to wall, with
    dashes down it, and a short length of the game's other tape, in its color."""
    from vexsim.config import load_field
    from vexsim.viz.viewer import TAPE, TAPE_EDGE, TEXT

    field = load_field(
        {
            "size_in": [120, 120],
            "elements": [
                {"type": "autonomous_line", "pos_in": [0, 0], "width_in": 3},
                {"type": "autonomous_line", "pos_in": [-40, 30], "heading_deg": 0,
                 "role": "load_zone", "length_in": 20, "width_in": 3, "color": "#d50032"},
            ],
        }
    )  # fmt: skip
    viewer = Viewer(
        LiveSource(lambda: Simulation(CONFIG, field=field, noise="ideal", echo=None)), headless=True
    )
    try:
        viewer.draw(viewer.source.snapshot())
        color = lambda x, y: tuple(viewer.screen.get_at(viewer._to_px(x, y)))[:3]  # noqa: E731
        down = {color(0, y / 4) for y in range(60, 236)}  # its middle, from the robot to the wall
        assert {TAPE, TEXT} <= down  # the tape, and its dashes
        assert TAPE_EDGE in {color(1.5 + d / 10, 40) for d in range(-3, 4)}
        assert color(0, 66) not in down  # past the wall
        assert color(-40, 30) == (213, 0, 50) and color(-28, 30) != (213, 0, 50)
    finally:
        pygame.quit()
