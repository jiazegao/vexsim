"""Make the calibration guide's pictures (docs/calibration_guide.md) with vexsim's own tools,
on team 1239E's six-bar as it was drawn (``drawn_robot``: examples/robots/1239e_six_bar_cad.yaml
before it was calibrated and its sensors measured), its session on vexsim's empty field:

- the plan's maps (``vexsim calibration plan``): the push lane, a driving test's spot, a
  distance sweep's and the stop comparison's lane;
- the calibration program's screens, the brain's and the controller's, as a simulated
  student (vexsim/calibration/student.py) meets each step of a whole session, on a "real"
  six-bar that isn't quite what its config says (the tests' hidden changes: wheels 2.70 in,
  its IMU further off, its weight further forward and harder to turn, slipperier omni wheels,
  voltage commands capped at rated speed, the real distance sensors); the device check of a
  robot wired other than its config says; and the optional hardware tests' screens;
- that session's report (``vexsim calibrate --apply``): the free spin, the held-out run, the
  distance sweeps;
- the autonomous check of L_5P against the calibrated config (``vexsim calibration
  check-auton``), on the game's field: the team's program
  (examples/pros_projects/1239e_six_bar_fblib) with vexsim's logger added as the guide's
  section 8.1 adds it, and its distance sensors where the drawn robot has them, to a copy
  (the example stays as the team's branch has it), runs L_5P twice on the real robot, picked
  on its selector; the check (as the guide's section 8.3 runs it, with the team's marks of
  2 in and 4 degrees and 12 simulated runs, as tests/test_calibration_sessions.py checks it)
  prints what the guide quotes; the paths, and how far apart they come.

    python examples/scripts/calibration_guide_pictures.py            # into docs/img/guide/
    python examples/scripts/calibration_guide_pictures.py --out pics --keep work

It takes a few minutes, and needs g++ and matplotlib. With --keep, the work folder has the
program, the cards, the session, the robot as drawn, the calibrated config and the logged copy
of the team's program, to try the guide's commands on.
"""

from __future__ import annotations

import argparse
import contextlib
import math
import re
import shutil
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
ROBOT = ROOT / "examples" / "robots" / "1239e_six_bar_cad.yaml"
FIELD = ROOT / "examples" / "fields" / "v5rc_empty.yaml"  # the session's
GAME_FIELD = ROOT / "examples" / "fields" / "v5rc_override.yaml"  # the autonomous check's
PROGRAM = ROOT / "examples" / "pros_projects" / "1239e_six_bar_fblib"  # copied, never changed
ROUTINE = "L_5P"  # left5pin(), as the selector lists it
# L_5P backs into its last goal and comes to rest against it at 90 to 93.5 degrees, by how squarely
# it came in (48 seeds), and about one run in eight takes a shorter way to its second pin, up to
# 8 in from the others'. So the check simulates 12 runs, not the default 3, and the team's heading
# mark is 4 degrees (docs/calibration.md); the real robot's two runs are seeds the check doesn't
# simulate. As tests/test_calibration_sessions.py has them.
CHECK_SEEDS = 12
REAL_SEEDS = (12, 13)
SESSION_SEED = 0  # the real robot's session
MARKS = (  # the team's .vexsim/calibration.yaml
    "# L_5P ends against a goal, at 90 to 93.5 degrees by how squarely it came in:\n"
    "# our heading mark is 4\n"
    "max_distance_in: 2\nmax_heading_deg: 4\n"
)
DRAWN = {  # the robot's file before anything was measured on it (as_drawn in tests/conftest.py)
    "body.mass_kg": 6.2,
    **{f"drivetrain.wheels[{k}].diameter_in": 2.75 for k in range(6)},
    "sensors[0].scale_error": -0.015714,  # its IMU
    "sensors[2].pos_in": [2.754921, 6.500079],  # its distance sensors: the front one,
    "sensors[2].height_in": 3.327301,
    "sensors[3].pos_in": [-5.374094, -4.756890],  # the back,
    "sensors[3].height_in": 3.025004,
    "sensors[4].pos_in": [0.289449, 6.759719],  # the left
    "sensors[4].height_in": 2.077872,
    "sensors[5].pos_in": [0.289449, -6.759720],  # and the right
    "sensors[5].height_in": 2.077872,
    "overrides": {"sensor.distance.beam": "cone"},
}
DAY = "2026-11-07"  # the session's, so the pictures come out the same any day
WHEELS = 2.70  # the real wheels' size: sold as 2.75 in
IMU = -0.0182  # the real IMU's scale error: the config says -0.015714
BALANCE_IN = (0.4, 0.15)  # how far ahead and to the left of where the config has it, it balances
INERTIA = 1.15  # and how many times as hard it is to turn as a uniform plate
HIDDEN = {  # what the "real" robot is like, and its config doesn't say
    "wheel.omni.longitudinal_mu": 0.75,
    "wheel.omni.lateral_mu": 0.25,
    "wheel.omni.rolling_resistance": 0.13,
    "wheel.omni.lateral_velocity_m_s": 0.03,
    "motor.voltage_cap": 1.0,
    "sensor.distance.long_noise_fraction": 0.003,
    "sensor.distance.short_noise_mm": 1.5,
    "sensor.distance.max_range_mm": 2300.0,
    "sensor.distance.glancing_miss": 0.9,
    "sensor.distance.glancing_deg": 45.0,
    "sensor.distance.glancing_mm": 1500.0,
    "sensor.distance.confidence_per_m": 8.0,
    "sensor.distance.confidence_per_deg": 0.25,
}
# vexsim's logger in the team's src/main.cpp, as the guide's section 8.1 adds it (and
# tests/test_calibration_sessions.py): each addition after the line it follows
LOGGER_LINES = (
    ('#include "main.h"\n', '#include "vexsim_log.hpp"\n'),
    (
        '\tFBLIB::simulator::group("");\n',
        "\n"
        "\t// vexsim's logger: FBLib's pose, logged with everything else\n"
        '\tvexsim_log::pose("fblib", [] {\n'
        "\t\tFBLIB::Pose p = chassis.getPose();\n"
        "\t\treturn vexsim_log::Pose{p.x, p.y, FBLIB::stdRadToVexDeg(p.theta)};\n"
        "\t});\n",
    ),
    (
        "\tif (FBLIB::simulator::runBenchmark(chassis)) return;\n",
        "\n"
        "\t// vexsim's logger: a log of the routine picked, named as the selector lists it\n"
        '\tvexsim_log::start(selector.isSkills() ? "skills" : '
        "selector.getSelected().name.c_str());\n",
    ),
    ("\trunAuton();\n", "\tvexsim_log::stop();  // saves the routine's log\n"),
)
# The screens the guide shows: (picture, the student's event, the first after this one)
SCREENS = [
    ("screen_menu", "menu device_check", None),
    ("screen_device_side", "ask side", None),
    ("screen_device_forward", "ask forward", None),
    ("screen_device_turn", "ask turn left 90", None),
    ("screen_device_cover", "ask cover", None),
    ("screen_device_passed", "ask done passed", None),
    ("screen_free_spin", "ask side", "menu free_spin"),
    ("screen_imu_still", "ask still", None),
    ("screen_imu_turns", "ask line", None),
    ("screen_imu_turning", "ask turn left 3600", None),
    ("screen_imu_saved", "ask next", "log imu_turns_left"),
    ("screen_push_lane", "ask place push", None),
    ("screen_push", "ask lane forward", None),
    ("screen_push_saved", "ask next", "log push_forward"),
    ("screen_place", "ask place straight", None),
    ("screen_countdown", "countdown", "ask place straight"),
    ("screen_saved", "ask next", "log straight"),
    ("screen_sweep", "ask place sweep_1", None),
]
HARDWARE_SCREENS = [  # and the optional tests', from a run of their own
    ("screen_stops", "ask place stops", None),
    ("screen_stops_push", "push", None),
    ("screen_heat", "ask flat", "menu heat"),
]


# --- the robots -------------------------------------------------------------------------------


def drawn_robot(folder: Path) -> Path:
    """The six-bar as a robot nobody has calibrated, written to ``folder``: its file with DRAWN's
    numbers."""
    from vexsim.app.yamledit import Change, apply

    changes = [Change("set", at, value) for at, value in DRAWN.items()]
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / ROBOT.name
    text = apply(ROBOT.read_text(encoding="utf-8"), changes)
    path.write_text(text, encoding="utf-8", newline="\n")
    return path


def real_robot(config):
    """The six-bar as it is: its wheels WHEELS, its IMU IMU off (its config says -1.57%), its
    weight BALANCE_IN from where its config has it and INERTIA times as hard to turn, and HIDDEN."""
    x, y, height = config.body.cg_in
    body = config.body.model_copy(
        update={
            "cg_in": (x + BALANCE_IN[0], y + BALANCE_IN[1], height),
            "inertia_kgm2": INERTIA * config.body.yaw_inertia_kgm2(),
        }
    )
    wheels = tuple(w.model_copy(update={"diameter_in": WHEELS}) for w in config.drivetrain.wheels)
    sensors = tuple(
        s.model_copy(update={"scale_error": IMU}) if s.type == "imu" else s for s in config.sensors
    )
    return config.model_copy(
        update={
            "body": body,
            "drivetrain": config.drivetrain.model_copy(update={"wheels": wheels}),
            "sensors": sensors,
            "overrides": {**config.overrides, **HIDDEN},
        }
    )


def miswired(config):
    """The six-bar with motor 7 the other way round and its left and right distance sensors,
    on ports 3 and 5, in each other's ports."""
    gearing = dict(config.drivetrain.gearing)
    gearing["right"] = gearing["right"].model_copy(update={"motors": (8, -7, 10)})
    sensors = tuple(
        s.model_copy(update={"port": {3: 5, 5: 3}[s.port]})
        if s.type == "distance" and s.port in (3, 5)
        else s
        for s in config.sensors
    )
    drivetrain = config.drivetrain.model_copy(update={"gearing": gearing})
    return config.model_copy(update={"drivetrain": drivetrain, "sensors": sensors})


def without_pieces(field):
    return field.model_copy(
        update={"elements": tuple(e for e in field.elements if e.type != "piece")}
    )


# --- the screens ------------------------------------------------------------------------------


def photographer(plan, config, tests):
    """A simulated student that also keeps each screen it met: the brain's when the program
    asked, and the controller's a moment later (the program sends it a line at a time)."""
    from vexsim.calibration.student import Student

    class Photographer(Student):
        def __init__(self):
            super().__init__(plan, config, tests)
            self.shots: list[dict] = []

        def _on(self, words):
            # both screens a moment later (the student takes longer to answer), so that the
            # controller has had time to show its lines and the two status lines agree
            shot = {"event": " ".join(words), "brain": [], "pad": []}
            self.shots.append(shot)
            self._at(
                self.now + 0.25, lambda t, s=shot: s.update(brain=self._brain(), pad=self._pad())
            )
            super()._on(words)

        def _brain(self):
            return [self.sim.lcd.get(k, "").rstrip() for k in range(8)]

        def _pad(self):
            return [self.sim.controller_screen.get(k, "").rstrip() for k in range(3)]

    return Photographer()


def run_session(plan, executable, config, real, field, card: Path, tests):
    """The program on the real robot, the student running ``tests`` (or all of the session's):
    the student, with its screens."""
    from vexsim.bridge.program import CppProgram
    from vexsim.runtime.simulation import Simulation

    student = photographer(plan, config, tests or [k for k, _, _ in plan.session()])
    sim = Simulation(
        real,
        program=CppProgram(executable, env={"VEXSIM_SD_DIR": str(card)}),
        field=field,
        seed=SESSION_SEED,
        input_source=student,
        start=student.start,
        echo=None,
    )
    student.attach(sim)
    sim.start("driver")
    try:
        if not sim.run_until_finished(900.0):
            raise SystemExit("the session didn't finish")
    finally:
        sim.close()
    if student.error:
        raise SystemExit(f"the student got stuck: {student.error}")
    return student


def draw_screens(brain: list[str], pad: list[str], path: Path) -> Path:
    """The V5 brain's screen and the controller's, side by side, as the program left them."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import FancyBboxPatch

    fig = plt.figure(figsize=(8.6, 2.95), dpi=100)
    fig.patch.set_facecolor("white")
    ax = fig.add_axes((0.0, 0.0, 1.0, 1.0))
    ax.set_xlim(0, 860)
    ax.set_ylim(-20, 275)
    ax.set_axis_off()
    # the brain: a 480 x 272 screen, 8 lines of 48 characters
    ax.add_patch(FancyBboxPatch((6, 6), 548, 263, boxstyle="round,pad=0,rounding_size=14",
                                fc="#2b2b2b", ec="#111111", lw=1.5))  # fmt: skip
    ax.add_patch(
        FancyBboxPatch((22, 18), 516, 240, boxstyle="square,pad=0", fc="#000000", ec="none")
    )
    for k, line in enumerate(brain[:8]):
        color = "#9fd3ff" if k < 2 else "#ffffff"  # the status lines, then the page
        ax.text(30, 246 - 29.5 * k, line[:48], color=color, family="monospace", fontsize=10.2,
                va="top", ha="left")  # fmt: skip
    ax.text(280, -16, "the brain", ha="center", va="bottom", fontsize=8, color="#555555")
    # the controller: 3 lines of 19 characters
    ax.add_patch(FancyBboxPatch((585, 70), 265, 150, boxstyle="round,pad=0,rounding_size=30",
                                fc="#3a3a3a", ec="#111111", lw=1.5))  # fmt: skip
    ax.add_patch(
        FancyBboxPatch((612, 108), 211, 82, boxstyle="square,pad=0", fc="#b7c4a5", ec="#222222")
    )
    for k, line in enumerate((pad + ["", "", ""])[:3]):
        ax.text(619, 182 - 25 * k, line[:19], color="#111111", family="monospace", fontsize=10.5,
                va="top", ha="left")  # fmt: skip
    ax.text(717, 52, "the controller", ha="center", va="bottom", fontsize=8, color="#555555")
    fig.savefig(path)
    plt.close(fig)
    return path


def screen_pictures(student, out: Path, failed=None, screens=SCREENS) -> list[Path]:
    made = []
    for name, event, after in screens:
        shots = student.shots
        if after is not None:
            at = next((k for k, s in enumerate(shots) if s["event"].startswith(after)), len(shots))
            shots = shots[at + 1 :]
        shot = next((s for s in shots if s["event"].startswith(event)), None)
        if shot is None:
            print(f"  (no {event!r} after {after!r}: {name} left out)")
            continue
        made.append(draw_screens(shot["brain"], shot["pad"], out / f"{name}.png"))
    if failed is not None:
        found = [s for s in failed.shots if s["event"].startswith("ask done failed")]
        if found:
            made.append(
                draw_screens(found[0]["brain"], found[0]["pad"], out / "screen_device_failed.png")
            )
    return made


# --- the autonomous check ---------------------------------------------------------------------


def selector_program(folder: Path, source: Path = PROGRAM) -> Path:
    """Copy the six-bar with its selector active, even if a team picked one routine locally.

    Only switch a single registered call in the autonomous block. An unfamiliar
    dispatch needs review, since running two routines would invalidate the check.
    """
    project = folder / source.name
    shutil.copytree(source, project)
    main = project / "src/main.cpp"
    text = main.read_text(encoding="utf-8")
    table = (project / "include/custom/auton_selector.hpp").read_text(encoding="utf-8")
    names = re.findall(r'\{"[^"]+",\s*(\w+)\}', table)
    start = text.index("void autonomous() {")
    end = text.index("void opcontrol()", start)
    body = text[start:end]
    choices = "|".join(["runAuton", *names])
    call = re.compile(rf"^[ \t]*(?:{choices})\s*\(\s*\);[ \t]*(?://[^\n]*)?$", re.M)
    if len(call.findall(body)) != 1:
        raise ValueError("Expected one selector or registered routine in six-bar autonomous()")
    body = call.sub("\trunAuton();", body)
    main.write_text(text[:start] + body + text[end:], encoding="utf-8", newline="\n")
    return project


def logged_program(folder: Path) -> Path:
    """The team's program with vexsim's logger in it, as the guide's section 8.1 adds it
    (``vexsim logger add``, then its src/main.cpp): a copy, in ``folder``."""
    from vexsim.bridge.logger import add_logger

    project = folder / PROGRAM.name
    if project.resolve() == PROGRAM.resolve():
        raise ValueError("Choose a work folder outside the team's project")
    if project.exists():
        shutil.rmtree(project)
    project = selector_program(folder)
    add_logger(project)
    main_cpp = project / "src" / "main.cpp"
    text = main_cpp.read_text(encoding="utf-8")
    for line, added in LOGGER_LINES:
        if text.count(line) != 1:
            raise SystemExit(f"{PROGRAM.name}/src/main.cpp has changed: no one {line.strip()!r}")
        text = text.replace(line, line + added)
    main_cpp.write_text(text, encoding="utf-8", newline="\n")
    return project


def place_sensors(project: Path, config) -> None:
    """Put the distance sensors of a copy of the team's program where ``config`` has them, in the
    same order: the program itself has them where they were measured, and a program that has its
    sensors elsewhere than the robot does would lose its place."""
    mounts = ", ".join(
        f"{{{s.pos_in[0]}f, {s.pos_in[1]}f, {math.radians(s.heading_deg % 360)}}}"
        for s in config.sensors
        if s.type == "distance"
    )
    configs = project / "include" / "custom" / "configs.hpp"
    text, found = re.subn(
        r"\.sensorMounts = \{\{.*?\}\},\n",
        ".sensorMounts = {{" + mounts + "}},\n",
        configs.read_text(encoding="utf-8"),
        flags=re.S,
    )
    if found != 1:
        raise SystemExit(f"{configs} has changed: no one .sensorMounts")
    configs.write_text(text, encoding="utf-8", newline="\n")


def run_routine(
    robot: Path, real, project: Path, seed: int, card: Path
) -> tuple[Path, tuple[float, float, float]]:
    """L_5P on the real robot, picked on its selector as at a match, logging to ``card`` (the
    next numbered log, as on the brain's card): its log, and where it came to rest."""
    from vexsim.app.runspec import RunSpec, build, check, program_factory, routine_start
    from vexsim.calibration.auton import _pose, settle
    from vexsim.runtime.simulation import Pose, Simulation

    spec = RunSpec(
        robot=str(robot),
        program=str(project),
        field=str(GAME_FIELD),
        mode="autonomous",
        start=routine_start(str(project), ROUTINE),
        env={"FBLIB_AUTON": ROUTINE},
        seed=seed,
        sd=str(card),
    )
    prepared = check(spec)
    make, mode = program_factory(prepared, build(prepared, log=None))
    before = set(card.glob("vexsim_*.csv"))
    # (the robot that ran the session: its sensors' own errors are its seed's, not this run's)
    sim = Simulation(
        real,
        program=make(),
        field=prepared.field,
        seed=seed,
        robot_seed=SESSION_SEED,
        start=Pose(*spec.start),
        echo=None,
    )
    sim.start(mode)
    try:
        sim.run_until_finished(60.0)
        settle(sim)
        end = _pose(sim)
    finally:
        sim.close()
    (log,) = set(card.glob("vexsim_*.csv")) - before
    return log, end


def main() -> None:
    from vexsim.bridge.build import build_project
    from vexsim.calibration.auton import tape_marks
    from vexsim.calibration.plan import make_plan, write_plan
    from vexsim.calibration.program import write_program
    from vexsim.calibration.report import apply_changes
    from vexsim.calibration.report import write_report as session_report
    from vexsim.calibration.session import Session, card_logs, collect
    from vexsim.calibration.session_fit import calibrate
    from vexsim.cli import main as cli
    from vexsim.config import load_field, load_robot

    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--out", default=str(ROOT / "docs" / "img" / "guide"))
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--keep", help="work in this folder, and keep it (the program, the "
                        "card, the session, the check), to try the commands on")  # fmt: skip
    args = parser.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    session_field = without_pieces(load_field(FIELD))  # the plan says to clear them off
    game_field = load_field(GAME_FIELD)
    with contextlib.ExitStack() as stack:
        if args.keep:
            work = Path(args.keep).resolve()
            work.mkdir(parents=True, exist_ok=True)
        else:
            work = Path(stack.enter_context(tempfile.TemporaryDirectory(prefix="vexsim-guide-")))
        robot = drawn_robot(work / "drawn")
        config = load_robot(robot)
        real = real_robot(config)
        print("the plan")
        plan = make_plan(config, session_field, workers=args.workers)
        maps = [p for p in write_plan(plan, work / "plan") if p.suffix == ".png"]
        for key, name in (
            ("push", "map_push"),
            ("straight", "map_straight"),
            ("sweep_1", "map_sweep"),
            ("stops", "map_stops"),
        ):
            found = next(p for p in maps if p.stem.endswith(f"_{key}"))
            shutil.copy(found, out / f"{name}.png")
        print("the program, and a session on the real robot")
        write_program(config, plan, work / "program")
        executable = build_project(work / "program").executable
        student = run_session(plan, executable, config, real, session_field, work / "card", None)
        wired = run_session(plan, executable, config, miswired(real), session_field,
                            work / "card_miswired", ["device_check"])  # fmt: skip
        hardware = run_session(plan, executable, config, real, session_field,
                               work / "card_hardware", ["stops", "heat"])  # fmt: skip
        made = screen_pictures(student, out, wired)
        for path in made + screen_pictures(hardware, out, screens=HARDWARE_SCREENS):
            print(f"  {path.name}")
        print("collecting and fitting it")
        session = Session.open(work / "sessions" / DAY)
        collect(session, card_logs(work / "card"))
        result = calibrate(config, session, session_field, workers=args.workers, say=print)
        report, writes = session_report(config, result, session.folder / "report", when=DAY)
        text = report.read_text(encoding="utf-8")
        for name in ("free_spin", "held_out", "distance"):
            shutil.copy(report.parent / f"{name}.png", out / f"report_{name}.png")
            text = text.replace(f"]({name}.png)", f"](report_{name}.png)")
        (out / "report_example.md").write_text(text, encoding="utf-8", newline="\n")
        calibrated = work / "1239e_six_bar_cad.yaml"
        text = apply_changes(robot.read_text(encoding="utf-8"), writes, DAY, DAY)
        calibrated.write_text(text, encoding="utf-8", newline="\n")
        print(f"the autonomous check: {ROUTINE}, twice on the real robot")
        project = logged_program(work)
        place_sensors(project, config)
        (work / ".vexsim").mkdir(exist_ok=True)
        (work / ".vexsim" / "calibration.yaml").write_text(MARKS, encoding="utf-8", newline="\n")
        logs, ends = [], []
        for seed in REAL_SEEDS:
            log, end = run_routine(robot, real, project, seed, work / "auton_card")
            logs.append(log)
            ends.append(tape_marks(config, game_field, end))
            print(f"  {log.name} ended at {end[0]:.2f}, {end[1]:.2f}, {end[2]:.1f} deg: {ends[-1]}")
        print("  checked as the guide's section 8.3 checks it:")
        folder = work / "check"
        argv = ["calibration", "check-auton", str(calibrated), *(str(log) for log in logs)]
        argv += ["--program", str(project), "--field", str(GAME_FIELD)]
        argv += [word for end in ends for word in ("--end", end)]
        argv += ["--seeds", str(CHECK_SEEDS), "--workers", str(args.workers), "--out", str(folder)]
        with contextlib.chdir(work):  # the team's marks, and the app's checks, the work folder's
            code = cli(argv)
        for name in ("paths", "apart"):
            shutil.copy(folder / f"{name}.png", out / f"check_{name}.png")
        print(f"  {'passes' if code == 0 else 'fails'}")
    for path in sorted(out.iterdir()):
        print(f"wrote {path}")
    print(f"{math.fsum(p.stat().st_size for p in out.iterdir()) / 1e6:.1f} MB")


if __name__ == "__main__":  # its worker processes import this file: only the first runs main()
    main()
