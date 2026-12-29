"""The C++ bridge: building PROS projects, the lockstep scheduler, and PROS device semantics.

They need g++ (see conftest.py for how they skip without one).
"""

from __future__ import annotations

import math
import os
import re
import shutil
import subprocess
import sys
import threading
import time
from pathlib import Path

import pytest

from vexsim.algorithms.localization.base import Pose
from vexsim.bridge.build import BuildError, _out, build_project, building
from vexsim.bridge.host import HostError, RobotHost
from vexsim.bridge.program import CppProgram
from vexsim.config import RobotConfig, load_robot
from vexsim.physics.motor import BrakeMode
from vexsim.runtime.simulation import ScriptedInput, Simulation
from vexsim.units import rad_s_to_rpm

ROOT = Path(__file__).resolve().parents[1]
ROBOT = ROOT / "examples" / "robots" / "full_omni_6m.yaml"
EXAMPLE = ROOT / "examples" / "pros_projects" / "minimal_pros4"
TEST_PROJECT = Path(__file__).parent / "cpp" / "bridge_test"


@pytest.fixture(scope="session")
def test_exe(build):
    return build(TEST_PROJECT).executable


@pytest.fixture(scope="session")
def example_exe(build):
    return build(EXAMPLE).executable


def run_host(exe, scenario, *, until_ms=500, modes=((0, "initialize", 0),), busy_timeout_s=5.0):
    """Run a scenario in a host with no devices: [(time_ms, line)], finished serials."""
    host = RobotHost(exe, [], env={"VEXSIM_TEST": scenario}, busy_timeout_s=busy_timeout_s)
    out = [(None, line) for line in host.startup.console]
    pending = sorted(modes)
    serial, finished, wake = 0, [], 0
    try:
        while True:
            due = ([wake] if wake is not None else []) + ([pending[0][0]] if pending else [])
            if not due or min(due) > until_ms:
                break
            t = min(due)
            lines = []
            while pending and pending[0][0] <= t:
                serial += 1
                _, name, status = pending.pop(0)
                lines.append(f"MODE {serial} {name} {status}")
            reply = host.run(t * 1000, lines)
            out += [(t, line) for line in reply.console]
            finished += reply.finished
            wake = None if reply.next_wake_us is None else reply.next_wake_us // 1000
    finally:
        host.close()
    return out, finished


def lines(out):
    return [line for _, line in out]


# --- building -----------------------------------------------------------------------------------


def test_example_builds_unchanged_ignoring_its_sdk_headers(example_exe):
    # The example ships stand-ins for include/api.h and include/pros/ that #error if used.
    assert example_exe.is_file()


def test_build_is_incremental(build, tmp_path):
    project = tmp_path / "proj"
    shutil.copytree(EXAMPLE, project)
    first = build(project)
    assert (first.compiled, first.total, first.kernel) == (2, 2, "4.2.1")
    assert build(project).compiled == 0
    later = time.time() + 10
    os.utime(project / "src" / "main.cpp", (later, later))
    assert build(project).compiled == 1
    os.utime(project / "include" / "drive.hpp", (later + 10, later + 10))
    assert build(project).compiled == 2  # both sources include it


HOLD_THE_LOCK = """\
import sys
from pathlib import Path

from vexsim.bridge.build import building

with building(Path(sys.argv[1])):
    print("held", flush=True)
    sys.stdin.read()  # until the test lets go
"""


def test_a_second_build_of_a_project_waits_for_the_first(build, in_cache, tmp_path):
    """Two builds of one project at once would write the same files, and they are separate
    processes (a run's build and a route's; the app asking a program for its settings as a
    run of it starts): the second waits for the first, says so, and then finds the work
    done."""
    project = tmp_path / "proj"
    shutil.copytree(EXAMPLE, project)
    assert build(project).compiled > 0
    with in_cache():
        folder = _out(project.resolve())
    holder = subprocess.Popen(
        [sys.executable, "-c", HOLD_THE_LOCK, str(folder)],
        stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, cwd=ROOT,
    )  # fmt: skip
    said: list[str] = []
    done: list = []
    second = threading.Thread(target=lambda: done.append(build(project, log=said.append)))
    try:
        assert holder.stdout.readline().strip() == "held"
        second.start()
        deadline = time.monotonic() + 30
        while not said and time.monotonic() < deadline:
            time.sleep(0.02)
        assert said == ["waiting for another build of proj to end"]
        second.join(0.5)
        assert second.is_alive() and not done  # (it builds nothing while the other does)
    finally:
        holder.stdin.close()  # the first build ends
        holder.wait(30)
        second.join(60)
    assert not second.is_alive() and done[0].compiled == 0 and done[0].executable.exists()
    with building(folder):  # and the lock is nobody's again
        pass


def test_compile_errors_point_at_the_project(build, tmp_path):
    project = tmp_path / "broken"
    (project / "src").mkdir(parents=True)
    (project / "src" / "main.cpp").write_text('#include "api.h"\nvoid f() { undefined_thing(); }\n')
    with pytest.raises(BuildError) as err:
        build(project)
    assert str(project / "src" / "main.cpp") in str(err.value)
    assert "undefined_thing" in str(err.value)
    assert "stage" not in str(err.value)


def test_cpp_linkage_competition_function_is_reported(build, tmp_path):
    project = tmp_path / "linkage"
    (project / "src").mkdir(parents=True)
    (project / "src" / "main.cpp").write_text('#include "api.h"\nvoid autonomous() {}\n')
    result = build(project)
    assert any("autonomous() with C++ linkage" in note for note in result.notes)


def test_toolchain_programs_run_with_their_folder_on_path(tmp_path):
    # MSYS2's g++ helpers need DLLs from g++'s own folder, which may not be on PATH.
    import sys

    from vexsim.bridge.build import _run

    script = tmp_path / "bin" / "show_path.py"
    script.parent.mkdir()
    script.write_text("import os; print(os.environ['PATH'])")
    out = _run([sys.executable, str(script)]).stdout
    assert out.split(os.pathsep)[0] == str(Path(sys.executable).parent)


def test_not_a_project(tmp_path):
    with pytest.raises(BuildError, match="not a PROS project"):
        build_project(tmp_path / "nothing")


# --- lockstep scheduler -------------------------------------------------------------------------


def test_delay_wakes_exactly_on_time(test_exe):
    out, finished = run_host(test_exe, "delay")
    assert lines(out) == ["tick 0", "tick 7", "tick 14", "tick 21"]
    assert finished == [1]
    assert [t for t, _ in out] == [0, 7, 14, 21]


def test_delay_until_keeps_the_period(test_exe):
    out, _ = run_host(test_exe, "delay_until")
    assert lines(out) == ["loop 0", "loop 10", "loop 20", "loop 30"]


def test_higher_priority_runs_first(test_exe):
    out, _ = run_host(test_exe, "priority")
    assert lines(out) == ["high 10", "low 10"]


def test_preemption_and_same_priority_order(test_exe):
    out, _ = run_host(test_exe, "preempt")
    assert lines(out) == [
        "child runs",
        "parent continues",
        "parent before delay",
        "same priority runs",
    ]


def test_mutex_blocks_times_out_and_hands_over(test_exe):
    out, _ = run_host(test_exe, "mutex")
    assert lines(out) == [
        "holder took 0",
        "try for 20 ms: 0 at 30",
        "wait: 1 at 50",
        "take while held: 0",
        "recursive: 1 1 1 1 0",
    ]


def test_notifications(test_exe):
    out, _ = run_host(test_exe, "notify")
    assert lines(out) == ["woken 30 value 1", "timed out 45 value 0"]


def test_join_waits_for_the_task_to_end(test_exe):
    out, _ = run_host(test_exe, "join")
    assert lines(out) == ["joined 40 state 4"]  # E_TASK_STATE_DELETED


def test_priorities_go_up_to_15(test_exe):
    """PROS's kernel has 16 of them, from 0. A task made with TASK_PRIORITY_MAX (16) gets the
    highest, and asking for that later trips an assert that never returns."""
    out, _ = run_host(test_exe, "priority_max")
    assert "made 15" in lines(out) and "set 15" in lines(out)
    assert any("stops the whole program on a Brain" in line for line in lines(out))


def test_a_priority_raised_for_a_task_that_sleeps_changes_no_ones_turn(test_exe):
    out, _ = run_host(test_exe, "priority_asleep")
    assert lines(out) == ["raised", "equal"]


def test_suspend_resume_and_remove(test_exe):
    out, _ = run_host(test_exe, "suspend")
    assert lines(out) == ["count 0", "count 10", "count 20", "count 55", "removed 60 state 4"]


def test_busy_wait_on_the_clock_advances_time(test_exe):
    out, _ = run_host(test_exe, "spin")
    assert lines(out) == ["spun until 25"]


def test_a_loop_that_lets_others_go_first_advances_time(test_exe):
    """delay(0) waits for nothing, so time stood still for a loop of it, and the run never ended."""
    out, _ = run_host(test_exe, "give_turns", until_ms=12)
    assert [line for line in lines(out) if not line.startswith("equal")] == [
        "delay(0) 5", "delay_until 10",
    ]  # fmt: skip
    assert [t for t, line in out if line.startswith("equal")] == list(range(1, 13))


def test_infinite_loop_is_reported(test_exe):
    with pytest.raises(HostError, match=r"hung: task 'User Initialization \(PROS\)'"):
        run_host(test_exe, "busy", busy_timeout_s=0.5)


def test_crash_is_reported_with_task_and_console(test_exe):
    with pytest.raises(HostError, match="crashed in task 'crasher': segmentation fault") as err:
        run_host(test_exe, "crash")
    assert "about to crash" in err.value.console


def test_uncaught_exception_is_reported(test_exe):
    with pytest.raises(HostError, match="uncaught C\\+\\+ exception") as err:
        run_host(test_exe, "throw")
    assert any("boom" in line for line in err.value.console)


def test_console_output_is_captured(test_exe):
    out, _ = run_host(test_exe, "console")
    assert (None, "from a global constructor") in out
    assert lines(out)[1:] == ["no newline yet... done", "cout line", "stderr line"]


def test_mode_changes_kill_the_competition_task_but_not_user_tasks(test_exe):
    out, finished = run_host(
        test_exe,
        "competition",
        until_ms=520,
        modes=[
            (0, "initialize", 5),
            (10, "autonomous", 6),
            (350, "opcontrol", 4),
            (400, "disabled", 5),
        ],
    )
    assert lines(out) == [
        "background 0",
        "autonomous 10 status 6",
        "background 100",
        "autonomous 110 status 6",
        "background 200",
        "autonomous 210 status 6",
        "background 300",
        "autonomous 310 status 6",
        "opcontrol 350 status 4",
        "background 400",
        "disabled 400 status 5",
        "background 500",
    ]
    assert finished == [1, 3, 4]  # autonomous (2) never returned: it was deleted


def test_a_period_under_field_control_goes_on_after_its_function_returns(test_exe):
    """A match's autonomous lasts its time (here 1 s) though autonomous() returns after 0.2:
    the code's own task keeps driving, with the field still saying autonomous, until the
    robot is disabled and driver control starts."""
    program = CppProgram(test_exe, env={"VEXSIM_TEST": "hold"})
    sim = Simulation(load_robot(ROBOT), program=program, seed=0, echo=None)
    sim.start("match", autonomous_limit_s=1.0)
    try:
        sim.run_for(1.6)
    finally:
        sim.close()
    out = "\n".join(console(sim))
    began = int(re.search(r"autonomous returns (\d+)", out).group(1)) - 200
    disabled, opcontrol = (
        int(re.search(rf"{name} (\d+) status", out).group(1)) for name in ("disabled", "opcontrol")
    )
    assert disabled - began == pytest.approx(1000, abs=2)
    assert opcontrol - began == pytest.approx(1000, abs=3)
    found = re.findall(r"driving (\d+) status (\d+)", out)
    driving = [(int(ms), int(status)) for ms, status in found]
    field, connected, autonomous = 8, 4, 2  # pros::competition::get_status()'s bits
    in_period = [status for ms, status in driving if ms - began < 1000]
    assert in_period == [field | connected | autonomous] * 10  # autonomous for the whole second
    after = [status for ms, status in driving if ms - began > 1005]
    assert after == [field | connected] * 5  # then driver control's
    row = sim.motions.autonomous.row()
    assert row["seconds"] == pytest.approx(0.2, abs=0.003) and row["held"] and not row["cut"]
    assert row["at_s"] == pytest.approx(1.0, abs=0.002)
    turning = [abs(r[9]) for r in sim.recorder.rows if r[1] == "autonomous"]
    assert len(turning) == pytest.approx(100, abs=1) and min(turning[40:]) > 30  # deg/s, to the end


# --- devices, through the simulation ------------------------------------------------------------


def sim_run(exe, scenario, seconds, *, mode="driver", **kwargs) -> Simulation:
    program = CppProgram(exe, env={"VEXSIM_TEST": scenario})
    sim = Simulation(load_robot(ROBOT), program=program, seed=0, echo=None, **kwargs)
    sim.start(mode)
    try:
        sim.run_for(seconds)
    finally:
        sim.close()
    return sim


def console(sim: Simulation) -> list[str]:
    return [re.sub(r"^\[\s*[\d.]+\] ", "", line) for line in sim.console]


def test_reversed_ports_drive_straight(test_exe):
    sim = sim_run(test_exe, "drive", 1.2)
    out = console(sim)
    left, right = (float(v) for v in re.match(r"left (\S+) right (\S+)", out[0]).groups())
    assert left > 1000 and right == pytest.approx(left, rel=0.05)
    rotation = int(out[1].split()[1])
    assert rotation > 0 and out[2] == f"reversed rotation {-rotation}"
    pose = Pose.from_si(sim.robot.pose)
    assert pose.x > 20 and abs(pose.y) < 1 and abs(pose.heading) < 2


def test_zero_position_follows_pros4(test_exe):
    # One motor drags the whole robot here, so it settles a few degrees off target.
    out = console(sim_run(test_exe, "zero", 3.2))
    assert float(out[0].split()[1]) == pytest.approx(100, abs=8)
    assert out[1] == "after set_zero_position(80): 80"  # the current position now reads 80
    moved, target = re.fullmatch(r"moved to (\S+) target (\S+)", out[2]).groups()
    assert float(moved) == pytest.approx(100, abs=8) and target == "100"
    assert re.fullmatch(r"after tare: -?0 reversed object: -?0", out[3])
    assert float(out[4].split()[1]) == pytest.approx(1.0, abs=0.03)


def test_declared_gearing_scales_like_the_real_motor(test_exe):
    # Declaring green on blue cartridges: the firmware holds "100 rpm" by its own count,
    # so the motors really turn 3x faster, and report a third of their true speed.
    sim = sim_run(test_exe, "gearing", 1.001)
    out = console(sim)
    assert any("port 1: the code declares the green (200 rpm) cartridge" in line for line in out)
    reported = float(re.search(r"reported (\S+) rpm", " ".join(out)).group(1))
    assert reported == pytest.approx(100, abs=5)
    assert rad_s_to_rpm(sim.robot.motors[1].velocity) == pytest.approx(3 * reported, rel=0.05)


def test_a_motor_whose_cartridge_is_never_said_warns_once_its_speed_is_read(test_exe):
    """A real brain takes such a motor for a green one, which the simulator doesn't show: it counts
    by the robot config's cartridge. Driven by voltage alone, it makes no difference."""
    data = load_robot(ROBOT).model_dump(exclude_none=True)
    data["mechanisms"] = {
        color: {"motors": [port], "cartridge": color, "inertia_kgm2": 2e-4}
        for port, color in ((9, "blue"), (17, "red"), (18, "green"))
    }
    program = CppProgram(test_exe, env={"VEXSIM_TEST": "untold"})
    sim = Simulation(RobotConfig.model_validate(data), program=program, seed=0, echo=None)
    sim.start("driver")
    try:
        sim.run_for(0.3)
    finally:
        sim.close()
    out = console(sim)
    said = [k for k, line in enumerate(out) if "hasn't said which cartridge it has" in line]
    assert len(said) == 2 and min(said) > out.index("driven")
    blue, red = (out[k] for k in said)
    assert "port 9: " in blue and "counts a third of what it turns" in blue
    assert "pros::Motor(9, pros::MotorGears::blue)" in blue
    assert "port 17: " in red and "counts twice what it turns" in red


def test_a_5_5w_motor_says_so_keeps_green_gearing_and_its_8_volts(test_exe):
    """Phase 17.2: motor_get_type() gives EXP for a 5.5 W motor and V5 for an 11 W one; its
    gearing is green whatever the code declares (and vexsim says so once); and its drive is
    held to 8 V, so 12 V turns it as fast as 8 V does."""
    data = load_robot(ROBOT).model_dump(exclude_none=True)
    data["mechanisms"] = {"intake": {"motors": [9], "cartridge": "5.5w", "inertia_kgm2": 2e-4}}
    program = CppProgram(test_exe, env={"VEXSIM_TEST": "small_motor"})
    sim = Simulation(RobotConfig.model_validate(data), program=program, seed=0, echo=None)
    sim.start("driver")
    try:
        sim.run_for(4.6)
    finally:
        sim.close()
    out = console(sim)
    assert "types 0 1" in out  # E_MOTOR_TYPE_V5, E_MOTOR_TYPE_EXP
    assert "gearing 1 2" in out  # green for the 5.5 W motor; port 1's blue
    assert any("port 9: a 5.5W motor, which is green (200 rpm) only: the code's blue (600 rpm)"
               " gearing changes nothing" in line for line in out)  # fmt: skip
    speeds = {
        int(mv): (float(rpm), int(on))
        for mv, rpm, on in re.findall(r"at (\d+) mV: (\S+) rpm, (\d+) mV on it", " ".join(out))
    }
    assert speeds[12000][0] == pytest.approx(speeds[8000][0], abs=2)
    assert speeds[8000][0] == pytest.approx(300, rel=0.03)  # free: 150% of its 200 rpm
    assert speeds[6000][0] == pytest.approx(224, rel=0.03)
    assert speeds[12000][1] == pytest.approx(8000, abs=60)  # what's on its windings


def test_motor_group_setters_affect_only_the_first_motor(test_exe):
    sim = sim_run(test_exe, "group_brake", 0.05)
    assert console(sim) == ["left modes 2 0 0"]
    modes = {p: sim.robot.motors[p].brake_mode for p in range(1, 7)}
    assert [modes[1], modes[2], modes[3]] == [BrakeMode.HOLD, BrakeMode.COAST, BrakeMode.COAST]
    assert all(modes[p] is BrakeMode.BRAKE for p in (4, 5, 6))


def test_imu_offsets_and_calibration(test_exe):
    out = console(sim_run(test_exe, "imu", 2.5))
    assert out == [
        "calibrating 0 rotation 0.0",
        "heading 90.0 rotation 0.0",
        "reset took 2005 ms, heading 90.0",  # PROS keeps the heading offset across a reset
        "during calibration: PROS_ERR_F errno EAGAIN",
    ]


def test_distance_sensor_outputs_are_what_pros_gives(test_exe):
    """Facing a wall in range, the distance with the device's confidence, size and velocity;
    with nothing in range, what the real sensor gives: 9999, confidence 0, size -1 (not 0)."""
    out = console(sim_run(test_exe, "distance", 0.3))
    mm = int(re.match(r"distance (\d+) ", out[0]).group(1))
    assert 1500 < mm < 1700 and out[0].endswith(" confidence 63 size 400 velocity 0.0")
    far = console(sim_run(test_exe, "distance", 0.3, start=Pose(-60, 0, 0)))  # 3 m: too far
    assert far == ["distance 9999 confidence 0 size -1 velocity 0.0"]


def test_robot_code_takes_away_and_puts_back_field_elements(test_exe):
    """vexsim::set_element (phase 25.6) takes a field element away or puts it back, if the
    field lets it change; otherwise nothing happens."""
    from vexsim.config.field import FieldConfig

    field = FieldConfig(elements=[
        {"type": "obstacle", "name": "box", "shape": "rect", "pos_in": [40, 40],
         "size_in": [4, 4], "changes": True},
        {"type": "obstacle", "name": "wall", "shape": "rect", "pos_in": [-40, 40],
         "size_in": [4, 4]},
    ])  # fmt: skip
    program = CppProgram(test_exe, env={"VEXSIM_TEST": "element"})
    sim = Simulation(load_robot(ROBOT), program=program, field=field, seed=0, echo=None)
    sim.start("driver")
    try:
        sim.run_for(0.005)
        assert {o.name for o in sim.arena.obstacles} == {"wall"}
        sim.run_for(0.02)
        assert {o.name for o in sim.arena.obstacles} == {"wall", "box"}
    finally:
        sim.close()


def test_robot_code_says_which_distance_sensors_its_localizer_used(test_exe):
    """vexsim::sensor_use: after each update a localizer says which distance sensors' readings
    it used, and in a word why it left the others out; the simulation keeps the latest, which
    the app's frames carry. The code may say it every update: only a change crosses the pipe.
    A space in a word becomes an underscore, no word is "unused", a port that isn't one is left
    out, and a newline can't break the line; an empty list says none (the localizer stopped)."""
    from vexsim.app.frames import frame_of

    host = RobotHost(test_exe, [], env={"VEXSIM_TEST": "sensor_use"})
    said = []  # (ms, the report) for each run whose reply had one
    try:
        reply = host.run(0, ["MODE 1 initialize 0"])
        t = 0
        while True:
            if reply.sensor_use is not None:
                said.append((t, reply.sensor_use))
            assert not any(line.startswith("U") for line in reply.console)
            if reply.next_wake_us is None:
                break
            t = reply.next_wake_us // 1000
            reply = host.run(reply.next_wake_us)
    finally:
        host.close()
    assert said == [
        (0, {13: "used", 7: "obstacle"}),  # (not again at 10 and 20 ms: the same)
        (30, {13: "out_of_range", 7: "obstacle", 5: "unused"}),
        (40, {13: "used", 7: "obstacle"}),
        (50, {}),  # (not again at 60 ms)
    ]

    program = CppProgram(test_exe, env={"VEXSIM_TEST": "sensor_use"})
    sim = Simulation(load_robot(ROBOT), program=program, seed=0, echo=None)
    sim.start("driver")
    frame = lambda: frame_of(sim, state="running", speed=None, rate=1.0)  # noqa: E731
    try:
        assert sim.sensor_use is None and "sensor_use" not in frame()  # nothing said yet
        sim.run_for(0.005)
        assert sim.sensor_use == {13: "used", 7: "obstacle"}
        assert frame()["sensor_use"] == {"7": "obstacle", "13": "used"}
        sim.run_for(0.03)
        assert frame()["sensor_use"] == {"5": "unused", "7": "obstacle", "13": "out_of_range"}
        sim.run_for(0.03)
        assert sim.sensor_use == {} and frame()["sensor_use"] == {}  # (drawn as usual again)
    finally:
        sim.close()


def test_wrong_and_unsimulated_devices(test_exe):
    out = console(sim_run(test_exe, "missing", 0.05))
    assert "move on empty port: PROS_ERR errno ENODEV" in out
    assert "imu on motor port: PROS_ERR_F errno ENODEV" in out
    assert "piston extended 1" in out
    warnings = " ".join(line for line in out if line.startswith("vexsim:"))
    assert "port 7: the code uses a motor here, but the robot config has nothing" in warnings
    assert "port 1: the code uses an IMU here, but the robot config has a motor" in warnings
    assert "three-wire (ADI) devices are not simulated" in warnings


def test_controller_screens_and_new_press(test_exe):
    inputs = ScriptedInput(
        [(0.0, {"LEFT_Y": 50}, set()), (0.03, {"LEFT_Y": 100}, {"A"}), (0.07, {}, set())]
    )
    sim = sim_run(test_exe, "controller", 0.2, input_source=inputs)
    assert console(sim) == [
        "t 0 LY 50 A 0 new 0",
        "t 20 LY 50 A 0 new 0",
        "t 40 LY 100 A 1 new 1",
        "t 60 LY 100 A 1 new 0",
        "t 80 LY 0 A 0 new 0",
        "t 100 LY 0 A 0 new 0",
    ]
    assert sim.controller_screen[0].rstrip() == "hello 7"
    assert sim.lcd[3] == "lcd 3"


def test_disabled_robot_ignores_motor_commands(test_exe):
    # "autonomous" mode: initialize runs while field control has the robot disabled.
    sim = sim_run(test_exe, "disabled", 0.6, mode="autonomous")
    assert console(sim) == ["moved 0"]


def test_api_surface_and_c_sources(test_exe):
    out = console(sim_run(test_exe, "kitchen_sink", 0.1))
    assert "group ports 1 2 3" in out  # {1, -2} + 3 + -2, minus 3, then none reversed
    assert "counts per rev 300" in out
    assert "partner connected 0" in out
    assert "adi 0 0 0 0" in out
    assert "unsupported 2147483647 1 2147483647 2147483647" in out  # PROS_ERR
    assert "battery 100% comp 0 usd 0" in out
    assert "imu q.w 1.00" in out
    assert "devices 10 motors 6 imus 1" in out
    assert "c api 5" in out
    # Warnings come out in order with the code's own output.
    unsupported = out.index("unsupported 2147483647 1 2147483647 2147483647")
    for device in ("pros::Optical", "pros::Vision", "pros::Serial"):
        warning = f"vexsim: {device} is not simulated yet: its calls fail with errno ENODEV"
        assert out.index("battery 100% comp 0 usd 0") > out.index(warning) < unsupported
    gps = [line for line in out if line.startswith("vexsim: port 6: the code uses a GPS sensor")]
    assert len(gps) == 1 and out.index(gps[0]) < unsupported  # simulated, but not on port 6


def test_lvgl_stand_in_runs_screen_code(test_exe):
    assert console(sim_run(test_exe, "lvgl", 0.01)) == [
        'label "auton 3" on screen 2 size 110 x 200 clicks 0',  # nobody touches the screen
        "logo 2x1 format 0x12",
        "after delete 1",
        "sqrtf 4.0 sinf 0.0",
        # a path preview's canvas: its drawing calls are taken and counted, not drawn
        "canvas 240 x 240 drew 6, box at 0 of 3 on screen, bytes 230404, tick 0, default font 1",
        "after a fill 0",
    ]


def test_the_simulation_seed_reaches_the_program(test_exe):
    program = CppProgram(test_exe, env={"VEXSIM_TEST": "seed"})
    sim = Simulation(load_robot(ROBOT), program=program, seed=42, echo=None)
    sim.start("driver")
    sim.run_for(0.01)
    sim.close()
    assert console(sim) == ["seed 42"]


def test_reported_pose_becomes_the_estimate(test_exe):
    sim = sim_run(test_exe, "report_pose", 0.05)
    # LemLib convention (theta clockwise from +y) -> vexsim's (counter-clockwise from +x)
    assert sim.estimated_pose == Pose(12, 24, 0)
    assert sim.recorder.rows[-1][5:8] == [12, 24, 0]  # in the telemetry log too
    error = sim.recorder.pose_error()
    assert error.final_in == pytest.approx(math.hypot(12, 24)) and error.max_deg == 0


def test_robot_code_says_which_settings_it_reads(test_exe, tmp_path, monkeypatch):
    """vexsim::setting (sim.hpp): the variables the code reads from its run's environment,
    each with the value its code has for it, a form's words for it, and its choices. What a
    global's constructor says before main() arrives with the rest, in the order said; one
    said again is as it says now. Saying one reads nothing: the run's own value is the
    variable's."""
    from vexsim.runtime import settings

    program = CppProgram(test_exe, env={"VEXSIM_TEST": "settings", "TEST_KP": "14"})
    sim = Simulation(load_robot(ROBOT), program=program, echo=None)
    sim.start("driver")
    try:
        sim.run_for(0.02)
    finally:
        sim.close()
    assert "TEST_KP is 14" in "\n".join(sim.console)
    said = {row["name"]: row for row in sim.settings.rows()}
    assert list(said) == [
        "TEST_KP", "TEST_PARTICLES", "TEST_MCL", "TEST_AUTON", "TEST_NOTE", "TEST_KD",
    ]  # fmt: skip
    assert said["TEST_KD"]["value"] == "171.9"  # (a float's own digits, not a double's of it)
    assert said["TEST_KP"] == {
        "name": "TEST_KP", "kind": "number", "value": "12", "label": "", "group": "Drive PID",
        "about": "", "choices": [],
    }  # fmt: skip
    particles = said["TEST_PARTICLES"]
    assert (particles["value"], particles["label"]) == ("2048", "Particles")
    assert (said["TEST_MCL"]["kind"], said["TEST_MCL"]["value"]) == ("flag", "on")
    routine = said["TEST_AUTON"]
    assert (routine["kind"], routine["value"], routine["label"]) == ("choice", "", "Routine")
    assert routine["choices"] == ["Left 5 pin", "Right 5 pin"]  # (a tab in one is a space)
    assert (said["TEST_NOTE"]["kind"], said["TEST_NOTE"]["value"]) == ("text", "as it is")
    # a program without any says none
    quiet = Simulation(
        load_robot(ROBOT), program=CppProgram(test_exe, env={"VEXSIM_TEST": "x"}), echo=None
    )
    quiet.start("driver")
    quiet.run_for(0.02)
    quiet.close()
    assert quiet.settings.rows() == [] and quiet.settings.version == 0
    # kept for the next time something asks, by the program's path
    monkeypatch.setenv("VEXSIM_CACHE_DIR", str(tmp_path / "cache"))
    assert settings.recall(TEST_PROJECT) is None
    settings.remember(TEST_PROJECT, sim.settings.rows())
    assert settings.recall(TEST_PROJECT) == sim.settings.rows()
    assert settings.recall(EXAMPLE) is None


def test_robot_code_draws_on_the_field(test_exe):
    program = CppProgram(test_exe, env={"VEXSIM_TEST": "draw"})
    sim = Simulation(load_robot(ROBOT), program=program, echo=None)
    sim.start("driver")
    try:
        sim.run_for(0.005)
        assert sim.drawings.snapshot() == {
            "mcl": [["point", 1, 2, "violet", 3], ["point", 3, 4, "aqua", 5]],
            "rays": [["line", 0, 0, 10, 0, "yellow"]],
        }
        version = sim.drawings.version
        sim.run_for(0.02)
    finally:
        sim.close()
    assert sim.drawings.version > version
    # angles as LemLib's in C++ (clockwise from +y), counter-clockwise from +x here
    assert sim.drawings.snapshot() == {
        "mcl": [
            ["circle", 5, 6, 2.5, "violet"],
            ["ellipse", 5, 6, 4, 2, -30, "blue"],
            ["text", -1.5, 2, "spread 2.5 in max", "muted"],
        ],
        "rays": [["line", 0, 0, 10, 0, "yellow"]],
        "my_layer": [["pose", 12, 24, 0, "orange"]],
    }


def test_robot_code_draws_nothing_where_nobody_watches(test_exe):
    """Phase 15.1: with Simulation(drawings=False) the robot code is told so, and its
    drawing calls return at once; everything else it does is as it was."""

    def run(drawings: bool):
        program = CppProgram(test_exe, env={"VEXSIM_TEST": "draw"})
        sim = Simulation(load_robot(ROBOT), program=program, echo=None, drawings=drawings)
        sim.start("driver")
        try:
            sim.run_for(0.05)
        finally:
            sim.close()
        return sim

    watched, unwatched = run(True), run(False)
    assert watched.drawings.snapshot() and unwatched.drawings.snapshot() == {}
    assert unwatched.drawings.version == 0
    assert unwatched.console == watched.console and unwatched.robot.pose == watched.robot.pose
    assert not any(line.startswith("D ") for line in unwatched.console)


def test_example_autonomous_is_deterministic(example_exe, capsys):
    def run():
        start = Pose(0, 0, 90)
        sim = Simulation(load_robot(ROBOT), program=CppProgram(example_exe), seed=3, start=start)
        sim.start("autonomous")
        assert sim.run_until_finished(30)
        sim.close()
        return console(sim), sim.robot.pose, sim.recorder.rows

    first, second = run(), run()
    assert first[0] == second[0]
    assert first[1] == second[1]
    assert first[2] == second[2]
    assert first[0][0].startswith("initialized at 2005 ms")
    end = Pose.from_si(first[1])
    assert abs(end.x) < 3 and abs(end.y) < 3  # drove a 24 in square back to the start
