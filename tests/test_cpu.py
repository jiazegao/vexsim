"""Exercise live accounting and deterministic replay in the real robot host."""

import argparse
import itertools
import json
import math
import random
import statistics
import subprocess
import time
from pathlib import Path

import pytest

from tests.kernel_model import FOREVER, GIVE, TAKE, Kernel
from vexsim.bridge import cpu
from vexsim.bridge.host import HostError, RobotHost
from vexsim.cli import main
from vexsim.ui.protocol import CpuFront, CpuProfile

ROOT = Path(__file__).parents[1]
PROJECT = Path(__file__).parent / "cpp/bridge_test"
OMNI = ROOT / "examples" / "robots" / "full_omni_6m.yaml"
MOTOR = [(1, "motor", "green")]
INIT = "User Initialization (PROS)"


@pytest.fixture(scope="module")
def host_exe(build):
    return build(PROJECT).executable


def recording(*tasks, loop=1, factor=25, band=(15, 35)):
    """A request to replay costs: (name, slices) by task. A slice is its microseconds, or a list
    of them, then for some of its PROS calls which one it was and the microseconds gone by then."""
    costs = [
        {"name": name, "loop": loop, "slices": [[c] if isinstance(c, int) else c for c in slices]}
        for name, slices in tasks
    ]
    table = {"costs": costs, "factor": factor, "band": list(band), "source": "test"}
    return cpu.charge({**table, "made_from": {}})


def run(exe, scenario, request=None, until=100, *, devices=(), modes=None, readings=None, env=None):
    """A scenario in a bare host, asked to run each millisecond it wants to: what it printed,
    [(ms, words)], its commands, [(ms, command)], and its profile."""
    modes = {0: "initialize 0"} if modes is None else modes
    env = {"VEXSIM_TEST": scenario, **(env or {})}
    host = RobotHost(exe, list(devices), cpu=request, env=env)
    said, commands, wake = [], [], 0
    try:
        for ms in range(until + 1):
            if ms not in modes and (wake is None or ms * 1000 < wake):
                continue
            lines = [f"MODE {ms + 1} {modes[ms]}"] if ms in modes else []
            reply = host.run(ms * 1000, lines + (readings(ms) if readings else []))
            said += [(ms, line.split()) for line in reply.console]
            commands += [(ms, command) for command in reply.commands]
            wake = reply.next_wake_us
        profile = cpu.summarize(host.profile(), until / 1000, request) if request else None
    finally:
        host.close()
    return said, commands, profile


def task_of(profile, name):
    return next(t for t in profile["tasks"] if t["name"] == name)


# --- measuring ---------------------------------------------------------------------------------


def test_load_and_observer_do_not_move_the_clock(host_exe):
    def times(request):
        host = RobotHost(host_exe, [], cpu=request, env={"VEXSIM_TEST": "cpu_load"})
        try:
            t = 0
            wake = []
            while t is not None:
                wake.append(t)
                t = host.run(t, ["MODE 1 initialize 0"] if t == 0 else []).next_wake_us
            if request:
                profile = cpu.summarize(host.profile(), 1, request)
                assert set(profile["host_kernels_us"]) == set(cpu.KEYS)
                (task,) = profile["tasks"]
                assert task["name"] == "control"
                assert task["period_ms"] == 10
                print(f"Synthetic 2 ms every 10 ms: {task['utilization_pct']:.3f}%")
                # (it works for 2 ms by the wall's clock: on a busy PC, less by its own)
                slices = [cost[0] / 25e3 for cost in profile["costs"][0]["slices"][:100]]
                assert 1 < statistics.median(slices) < 2.2
            return wake
        finally:
            host.close()

    assert times(None) == times({"mode": "measure"}) == list(range(0, 1000001, 10000))


def test_a_busy_pc_does_not_stretch_the_clock(host_exe):
    """The thread clock's scale came from one 4 ms stretch of the wall's. With another program
    taking the processor half of that time, 2 ms of work read as 4."""
    _, _, profile = run(host_exe, "cpu_rival", {"mode": "measure"}, until=250)
    slices = [cost[0] / 25e3 for cost in profile["costs"][0]["slices"][:20]]
    # (the PC may well be busy now too, and give the work less than its 2 ms; never more)
    assert 0.2 < statistics.median(slices) < 2.4


def test_measuring_leaves_itself_out(host_exe):
    """It looks at a clock at each PROS call, which takes longer than most calls. So 900 calls
    would read as more than 900 looks at a clock; they take a third of it."""
    _, _, profile = run(host_exe, "cpu_calls", {"mode": "measure"}, until=600)
    costs = profile["costs"][0]["slices"][:50]
    assert all(cpu._is_slice(cost) for cost in costs)  # (no mark is past its slice's end)
    slices = [cost[0] / 25 for cost in costs]
    calls, looks = statistics.median(slices[::2]), statistics.median(slices[1::2])
    print(f"900 calls: {calls:.1f} us; 900 looks at a clock: {looks:.1f} us")
    assert calls < looks


def test_a_slice_is_marked_where_its_time_went(host_exe):
    _, _, profile = run(host_exe, "cpu_marks", {"mode": "measure"}, until=250, devices=MOTOR)
    (task,) = profile["costs"]
    slices = [cost for cost in task["slices"][:20] if len(cost) >= 5]
    assert len(slices) >= 15 and all(cpu._is_slice(cost) for cost in slices)
    assert all(cost[1] == 1 and cost[3] == 2 for cost in slices)  # the reading, the command
    assert 0.2 < statistics.median(cost[2] / cost[0] for cost in slices) < 0.8
    assert statistics.median(cost[4] / cost[0] for cost in slices) > 0.9


def test_slices_with_no_wait_between_them_are_one(host_exe):
    """Three of 1 ms in a period counted as one ms."""
    _, _, profile = run(host_exe, "cpu_yields", {"mode": "measure"}, until=250)
    (task,) = profile["tasks"]
    assert task["period_ms"] == 10 and task["slices"] <= 21
    # (as it goes on after each yield, the task may find the PC busy: more than two, of three)
    work = statistics.median(cost[0] / 25e3 for cost in profile["costs"][0]["slices"][:20])
    assert 1 < work < 3.3
    assert task["response_ms"] == task["work_ms"] > work * 24


def test_task_names_come_through_whole(host_exe):
    _, _, profile = run(host_exe, "cpu_names", {"mode": "measure"}, until=20)
    unnamed = "cpu_scenarios"  # the function that creates them
    assert [t["name"] for t in profile["tasks"]] == [
        INIT, "contrôle 控制", unnamed, unnamed, "r?glage", "0123456789012345678901234567890",
    ]  # fmt: skip
    assert CpuProfile.model_validate(profile).costs[1].name == "contrôle 控制"


# --- replaying ---------------------------------------------------------------------------------


def test_charge_clocks_motor_and_relative_delay(host_exe):
    request = recording(("control", [[2000, 2, 2000], 0]))
    for _ in range(2):
        host = RobotHost(host_exe, MOTOR, cpu=request, env={"VEXSIM_TEST": "cpu_clock"})
        try:
            assert not host.run(0, ["MODE 1 initialize 0"]).commands
            assert not host.run(1000).commands
            r = host.run(2000)
            assert "clock 0 2000" in r.console
            assert any(c[0] == "M" and c[1] == "1" for c in r.commands)
            assert r.next_wake_us == 12000
            assert "wake 12" in host.run(12000).console
            result = cpu.summarize(host.profile(), 0.012, request)
            assert not result["host_kernels_us"]
            assert result["tasks"][0]["max_ms"] == 2
        finally:
            host.close()


def test_replay_cannot_spend_time_before_a_phase_starts(host_exe):
    request = recording(("control", [[500, 2, 500], 0]))
    host = RobotHost(host_exe, MOTOR, cpu=request, env={"VEXSIM_TEST": "cpu_clock"})
    try:
        reply = host.run(7000, ["MODE 1 initialize 0"])
        assert not reply.commands and reply.next_wake_us == 7500
        assert "clock 7000 7500" in host.run(7500).console
    finally:
        host.close()


def test_a_slice_reads_its_sensors_as_it_starts(host_exe):
    """And acts once it has had its time: that's the lag a slow control loop has."""
    request = recording(("control", [[4500, 2, 4400]]))
    _, commands, _ = run(
        host_exe, "cpu_lag", request, 40, devices=MOTOR, readings=lambda ms: [f"b {ms} 0 100"]
    )
    # (its voltage command is the millisecond at which the battery read what it goes by)
    assert [(ms, int(c[3])) for ms, c in commands] == [(5, 0), (19, 14), (33, 28)]
    # with nothing to do in between, it acts on what it reads at once, as it does uncharged
    _, commands, _ = run(
        host_exe, "cpu_lag", None, 40, devices=MOTOR, readings=lambda ms: [f"b {ms} 0 100"]
    )
    assert [(ms, int(c[3])) for ms, c in commands] == [(t, t) for t in range(0, 41, 10)]


def test_no_task_sees_a_time_that_is_yet_to_come(host_exe):
    """A slice's first look at the clock showed when it began, whatever had run since: the time
    another task had left behind could be later than its own."""
    request = recording(("slow", [[2700, 2, 2700]]), ("quick", [[300, 2, 300]]))
    said, _, _ = run(host_exe, "cpu_order", request, until=60)
    assert {words[0] for _, words in said} == {"slow", "quick"} and len(said) > 50
    assert all(int(at) >= int(other) for _, (_, at, other) in said)


def test_waits_end_on_a_tick(host_exe):
    """FreeRTOS counts whole ticks from the last one, so a wait is up to one shorter than asked."""
    request = recording(("control", [300, 300, 300, 300, 300, 0]))
    said, _, _ = run(host_exe, "cpu_ticks", request, until=100)
    assert [(words[0], int(words[1])) for _, words in said] == [
        ("delay", 10_000), ("notify", 20_000), ("mutex", 30_000), ("until", 40_000),
    ]  # fmt: skip


def test_charged_slices_share_ticks_and_wait_for_high_priority(host_exe):
    request = recording(
        (INIT, [0]), ("a", [[3000, 1, 3000]]), ("b", [[900, 1, 900]]), ("low", [0]),
        ("high", [0, [1000, 1, 1000]]),
    )  # fmt: skip
    said, _, result = run(host_exe, "cpu_priority", request, until=6)
    # `a` has the first tick, `high` the next, `b` most of the third: each prints when it's done
    assert [(ms, words[0]) for ms, words in said] == [(2, "high"), (3, "b"), (5, "a"), (5, "low")]
    assert task_of(result, "a")["approximate"] and task_of(result, "a")["max_ms"] == 3
    assert "response_ms" not in task_of(result, "a")  # (it runs once: it has no period)


def test_a_busy_loop_keeps_the_processor(host_exe):
    """Its equals get their ticks; what's below it waits until it's over, as on a Brain."""
    request = recording((INIT, [0]), ("spins", [0]), ("equal", [0]), ("below", [0]))
    said, _, _ = run(host_exe, "cpu_busy", request, until=14)
    at = {name: [int(words[1]) for _, words in said if words[0] == name] for name in
          ("spun", "equal", "below")}  # fmt: skip
    assert at["spun"] == [10_000]
    assert at["equal"][:9] == list(range(2000, 11_000, 1000))  # (it begins its waits at 1 ms)
    assert at["below"][0] == 11_000
    # uncharged, the loop is let off each tick, and what's below it runs too
    said, _, _ = run(host_exe, "cpu_busy", None, until=14)
    assert [int(words[1]) for _, words in said if words[0] == "below"][0] == 1000


def test_a_loop_that_lets_others_go_first_takes_time_too(host_exe):
    """What its turns cost is spent, and then it's as busy as one that never waits."""
    for cost in (0, 300):
        request = recording((INIT, [[cost, 1, cost]]), ("equal", [0]))
        said, _, _ = run(host_exe, "give_turns", request, until=16)
        loops = [(words[0], int(words[1])) for _, words in said if words[0] != "equal"]
        assert [name for name, _ in loops] == ["delay(0)", "delay_until"]
        assert loops[0][1] == 5 and loops[1][1] == 10
        assert sum(words[0] == "equal" for _, words in said) >= 8


def random_program(seed):
    """Tasks that each go through a list of PROS calls, as kernel_model.py has them, the mutexes
    they use (True: a recursive one), and a request to replay costs for them."""
    r = random.Random(seed)
    count = r.randint(2, 7)
    mutexes = [r.random() < 0.4 for _ in range(r.randint(1, 3))]
    priorities = r.choice([[8], [7, 8], [6, 8, 10], [7, 8, 8, 9], [3, 8, 12]])

    def calls():
        for _ in range(r.randint(2, 10)):
            letter = r.choice("dddduummkkknnwwcxsrrpjjq")
            other, mutex = r.randrange(count), r.randrange(len(mutexes))
            wait = r.choice([0, 1, 2, 3, 5, 10, FOREVER])
            if letter in "du":
                yield letter, r.choice([0, 1, 2, 3, 5, 10] if letter == "d" else [1, 2, 5, 10])
            elif letter == "k":
                yield "k", mutex, wait
                if r.random() < 0.3:
                    yield "d", 2
                if r.random() < 0.9:
                    yield "g", mutex
            elif letter == "w":
                yield "w", r.randrange(2), wait
            elif letter == "p":
                yield "p", other, r.choice([*priorities, r.randint(2, 13)])
            else:
                yield ("m",) if letter == "m" else (letter, other)

    def cost():
        marks, spent = [], 0
        for call in range(1, r.randint(1, 8)):
            if r.random() < 0.7:
                spent += r.choice([0, 500, 1000, r.randint(1, 900), r.randint(1000, 4000)])
                marks += [call + r.choice([0, 0, TAKE, GIVE]), spent]
        return [spent + r.choice([0, 500, r.randint(1, 3000)]), *marks]

    scripts = [
        {"name": f"t{k}", "priority": r.choice(priorities), "repeat": r.choice([1, 2, 5]),
         "start": "i" if k < 2 or r.random() < 0.7 else "c", "calls": list(calls())}
        for k in range(count)
    ]  # fmt: skip
    costs = [(s["name"], [cost() for _ in range(r.randint(1, 12))]) for s in scripts]
    return scripts, mutexes, recording(*costs)


def run_scripts(exe, scripts, mutexes, request, until=100):
    parts = [["M", *(int(recursive) for recursive in mutexes)]]
    for s in scripts:
        calls = [letter + ",".join(map(str, arguments)) for letter, *arguments in s["calls"]]
        parts.append(["T", s["name"], s["priority"], s["repeat"], s["start"], *calls])
    env = {"VEXSIM_TEST_SCRIPTS": ";".join(" ".join(map(str, part)) for part in parts)}
    said, commands, profile = run(exe, "cpu_scripts", request, until, env=env)
    calls = [(int(w[0]), int(w[1]), w[2], *map(int, w[3:])) for _, w in said]
    return calls, commands, profile


def run_kernel(scripts, mutexes, request, until=100):
    costs = {task["name"]: task["slices"] for task in request["costs"]}
    return Kernel(scripts, mutexes, costs).run(until)


def test_a_replay_runs_tasks_as_the_kernel_would(host_exe):
    """Random programs, call by call: which task runs when, what its call gives, and its priority.
    So equals take turns in the kernel's order, a mutex goes to whoever is there first once it's
    given, and tasks that wait for it lend their priority as long as they do."""
    compared = 0
    for seed in range(60):
        program = random_program(seed)
        calls, _, _ = run_scripts(host_exe, *program)
        assert calls == run_kernel(*program), f"program {seed}"
        compared += len(calls)
    assert compared > 1500


@pytest.fixture(params=[False, True], ids=["plain", "charged"])
def said_as_the_kernel(host_exe, request):
    """What each task's calls gave, [(letter, result, ms)], in a plain run or in a charged one:
    what the kernel's would. A task is its priority and calls, and its work takes no time."""

    def go(*tasks, mutexes=()):
        scripts = [
            {"name": f"t{k}", "priority": priority, "repeat": 1, "start": "i", "calls": calls}
            for k, (priority, *calls) in enumerate(tasks)
        ]
        free = recording(*((script["name"], [0]) for script in scripts))
        calls, _, _ = run_scripts(host_exe, scripts, mutexes, free if request.param else None)
        host, kernel = (
            [[(s[2], s[3], s[5] // 1000) for s in said if s[0] == k] for k in range(len(tasks))]
            for said in (calls, run_kernel(scripts, mutexes, free))
        )
        assert host == kernel
        return host

    return go


WAIT = ("w", 1, FOREVER)
READY, BLOCKED, SUSPENDED, DELETED = 1, 2, 3, 4  # pros::task_state_e_t


def test_a_join_ends_as_the_kernels_does(said_as_the_kernel):
    """It asks for a notification of the other task's end, and waits for one, any, 20 ms at a time,
    looking at the task before each wait. One that has ended notifies no more: that's 20 ms."""
    ends, calls = (8, ("d", 40)), (("j", 0), ("q", 0))
    _, joins = said_as_the_kernel(ends, (8, *calls, ("j", 0)))
    assert joins == [("j", 0, 40), ("q", DELETED, 40), ("j", 0, 60)]
    # Another notification ends it too, while the task still runs. Its end notifies all the same:
    # a wait for something else is over then
    _, joins, _ = said_as_the_kernel(ends, (8, *calls, WAIT), (8, ("d", 5), ("n", 1)))
    assert joins == [("j", 0, 5), ("q", BLOCKED, 5), ("w", 1, 40)]
    # So does one from before
    _, joins = said_as_the_kernel(ends, (8, ("n", 1), *calls))
    assert joins == [("n", 1, 0), ("j", 0, 0), ("q", BLOCKED, 0)]
    # Of a higher priority, it's over before the task that ends is gone
    _, joins = said_as_the_kernel(ends, (9, *calls, ("d", 1), ("q", 0)))
    assert joins == [("j", 0, 40), ("q", READY, 40), ("d", 0, 41), ("q", DELETED, 41)]
    # Of two, the last to join is first, and has to wait for the other to begin its next join
    first, last = (9, ("j", 0)), (9, ("d", 1), ("j", 0), ("j", 3))
    _, *joins, _ = said_as_the_kernel(ends, first, last, (8, ("d", 60)))
    assert joins == [[("j", 0, 40)], [("d", 0, 1), ("j", 0, 40), ("j", 0, 60)]]
    # Removed by another task, it's the same
    _, joins, _ = said_as_the_kernel((8, WAIT), (8, *calls), (8, ("d", 7), ("x", 0)))
    assert joins == [("j", 0, 7), ("q", DELETED, 7)]
    # A task that joins itself has only others to wait for
    joins, _ = said_as_the_kernel((8, ("j", 0)), (8, ("d", 50), ("n", 0)))
    assert joins == [("j", 0, 50)]


def test_resume_ends_a_wait_with_no_limit(said_as_the_kernel):
    """The kernel keeps a task that waits for a notification for as long as it takes with those
    that are suspended, and doesn't tell them apart. With a limit it's with those that sleep."""
    resumes = (8, ("d", 5), ("q", 0), ("r", 0), ("q", 0))
    waits, other = said_as_the_kernel((8, WAIT, ("d", 1)), resumes)
    assert waits == [("w", 0, 5), ("d", 0, 6)] and other[1] == ("q", SUSPENDED, 5)
    waits, other = said_as_the_kernel((8, ("w", 1, 30)), resumes)
    assert waits == [("w", 0, 30)] and other[1] == ("q", BLOCKED, 5)
    # A join has a limit, each 20 ms. Suspended and resumed, it goes on
    other = (8, ("d", 5), ("r", 0), ("q", 0), ("s", 0), ("q", 0), ("d", 3), ("r", 0), ("q", 0))
    joins, _, other = said_as_the_kernel((8, ("j", 1)), (8, ("d", 40)), other)
    assert joins == [("j", 0, 40)]
    # (an equal goes first when it's resumed, so by the last look it waits again)
    assert [gave for what, gave, _ in other if what == "q"] == [BLOCKED, SUSPENDED, BLOCKED]


def test_a_wait_for_a_mutex_outlasts_a_resume(said_as_the_kernel):
    """In a plain run it came back without the mutex, though it was to wait for as long as it
    takes: std::lock_guard throws then."""
    has_it = (8, ("k", 0, FOREVER), ("d", 30), ("g", 0))
    other = (8, ("d", 5), ("q", 0), ("r", 0), ("s", 0), ("r", 0))
    waits, _, other = said_as_the_kernel(
        (8, ("d", 1), ("k", 0, FOREVER)), has_it, other, mutexes=[False]
    )
    assert waits == [("d", 0, 1), ("k", 1, 30)] and other[1] == ("q", BLOCKED, 5)
    # One whose time is up looks once more before it gives up
    has_it = (9, ("k", 0, FOREVER), ("d", 10), ("g", 0))
    _, waits = said_as_the_kernel(has_it, (8, ("k", 0, 10)), mutexes=[False])
    assert waits == [("k", 1, 10)]


@pytest.mark.parametrize("charged", [False, True])
def test_a_join_that_a_period_cuts_short_notifies_the_next_periods_function(host_exe, charged):
    """PROS's competition task always has the same place in memory, and what it had joined still
    notifies that place."""
    modes = {0: "initialize 0", 2: "autonomous 2", 10: "opcontrol 0"}
    request = recording((INIT, [0])) if charged else None
    said, _, _ = run(host_exe, "cut_join", request, until=100, modes=modes)
    assert [words for _, words in said] == [["notified", "40"], ["joined", "60"]]


@pytest.mark.parametrize("charged", [False, True])
def test_a_period_can_end_while_a_task_tells_those_that_join_it(host_exe, charged):
    """The function that a period ends had ended a task, and one of a higher priority that joined
    that task is at work before the others hear of it. They still do, and the next join works."""
    modes = {0: "initialize 0", 2: "autonomous 2", 10: "opcontrol 0"}
    request = recording(("quick", [0, 0, [9000, 1, 9000]])) if charged else None
    said, _, _ = run(host_exe, "cut_delete", request, until=100, modes=modes)
    at = {words[0]: int(words[1]) for _, words in said}
    assert at == {"quick": 14 if charged else 5, "slow": 14 if charged else 5, "later": 40}


def test_a_task_with_a_mutex_runs_at_the_priority_of_the_one_that_waits_for_it(host_exe):
    """Without that, `middle` (8 ms of work) kept `low` from giving `high` its mutex."""
    request = recording(
        (INIT, [0]), ("low", [[3000, 1, 3000]]), ("middle", [0, [8000, 1, 8000]]), ("high", [0])
    )
    said, _, _ = run(host_exe, "cpu_inherit", request, until=20)
    at = {" ".join(words[:-1]): int(words[-1]) for _, words in said}
    assert at["high has it"] == 3000  # as soon as low's 3 ms are done
    assert at["middle"] == 11_000 and at["low gave"] == 11_000  # low is itself again


def test_a_call_that_wasnt_recorded_puts_no_work_inside_a_mutex(host_exe):
    """Marks counted every call alike. So one more than was recorded moved the work that comes
    before a mutex is taken to where the last one is given: the task held that all along."""
    _, _, profile = run(host_exe, "cpu_more", {"mode": "measure"}, until=20)
    request = cpu.charge({**profile, "made_from": {}})
    for env in ({}, {"VEXSIM_TEST_MORE": "1"}):
        said, _, charged = run(host_exe, "cpu_more", request, until=60, env=env)
        assert task_of(charged, "works")["max_ms"] > 10  # (what 2 ms here come to)
        assert len(said) > 15 and max(int(words[1]) for _, words in said) < 5000


def test_the_competition_status_changes_when_the_clock_gets_there(host_exe):
    modes = {0: "initialize 0", 5: "disabled 1"}
    request = recording((INIT, [0]), ("watch", [[300, 3, 300]]))
    said, _, _ = run(host_exe, "cpu_status", request, until=8, modes=modes)
    seen = [(int(words[1]), int(words[2])) for _, words in said if words[0] == "status"]
    assert len(seen) >= 7
    assert all(status == (1 if at >= 5000 else 0) for status, at in seen)


def test_a_pose_counts_once_the_period_has_said_where_it_starts(host_exe):
    """That takes this autonomous() 25 ms. The pose it had before was 62 in off, so every charged
    trial of a sweep had lost its position."""
    from vexsim.algorithms.localization.base import Pose
    from vexsim.bridge.program import CppProgram
    from vexsim.config import load_robot
    from vexsim.runtime.simulation import Simulation

    request = recording(("User Autonomous (PROS)", [[25_000, 2, 25_000], 0]))
    request["made_from"] = cpu.built(host_exe)

    def recorded(charge, mode="autonomous", **limit):
        program = CppProgram(host_exe, env={"VEXSIM_TEST": "cpu_pose"}, cpu=charge)
        sim = Simulation(load_robot(OMNI), program=program, start=Pose(62, 0, 0), echo=None)
        try:
            sim.start(mode, **limit)
            sim.run_for(0.2)
        finally:
            sim.close()
        return sim.recorder

    def unknown(recorder, phase):  # (a row each 10 ms)
        return [math.isnan(row[5]) for row in recorder.rows if row[1] == phase]

    for charge, rows in ((None, 0), (request, 3)):
        found = recorded(charge)
        assert found.pose_error("autonomous").max_in < 0.1
        assert abs(sum(unknown(found, "autonomous")) - rows) <= bool(rows)
    # a period that's over before that doesn't leave the next without one
    cut = unknown(recorded(request, "match", autonomous_limit_s=0.02), "opcontrol")
    assert len(cut) > 10 and not any(cut)


def test_the_time_of_a_deleted_task_is_counted(host_exe):
    request = recording((INIT, [0]), ("victim", [20_000]))
    _, _, profile = run(host_exe, "cpu_deleted", request, until=50)
    victim = task_of(profile, "victim")
    assert victim["max_ms"] == pytest.approx(5) and victim["utilization_pct"] == pytest.approx(10)


def test_costs_are_matched_by_name(host_exe):
    """Not by the order of creation, which a new task in the program changes."""
    request = recording(
        ("contrôle 控制", [600]), ("r?glage", [500]), ("cpu_scenarios", [100]),
        ("0123456789012345678901234567890", [400]), ("cpu_scenarios", [200]), ("not in it", [7]),
    )  # fmt: skip
    _, _, profile = run(host_exe, "cpu_names", request, until=20)
    first, *rest = profile["tasks"]
    assert first["name"] == INIT and first["missing_cost"] and first["max_ms"] == 0
    # (the first went by its creator's name too, until it gave itself one)
    assert [round(t["max_ms"] * 1000) for t in rest] == [600, 100, 200, 500, 400]
    assert not any(t.get("missing_cost") for t in rest)
    # one more of a name than was recorded costs what the last of them did
    request = recording(("cpu_scenarios", [100]))
    _, _, profile = run(host_exe, "cpu_names", request, until=20)
    assert [round(t["max_ms"] * 1000) for t in profile["tasks"][2:4]] == [100, 100]


def test_a_task_goes_by_the_function_that_creates_it(host_exe):
    """Creating it is a PROS call, which another task's may come before: that one had the name."""
    request = recording((INIT, [[3000, 2, 3000]]))
    _, _, profile = run(host_exe, "cpu_origin", request, until=20)
    assert [t["name"] for t in profile["tasks"]] == [
        INIT, "other", "task 3", "cpu_scenarios", "task 5",
    ]  # fmt: skip


def one_task(exe, calls, slices, until, **changes):
    """A task of a list of calls (kernel_model.py), alone: when each was done, and its profile."""
    script = {"name": "t0", "priority": 8, "repeat": 1, "start": "i", "calls": calls}
    said, _, profile = run_scripts(exe, [script], [], recording(("t0", slices), **changes), until)
    return [us / 1000 for *_, us in said], task_of(profile, "t0")


def test_a_task_that_outlasts_its_recording_costs_what_it_did_each_time(host_exe):
    """Not what its last slice did, which may be an odd one: this one's was."""
    done, task = one_task(host_exe, [("d", 10)] * 5, [1000, 1000, 5000], 70)
    assert done == [11, 22, 37, 48, 59] and task["slices"] == 6


def test_a_loop_that_cant_keep_up_says_so(host_exe):
    """It has no wait between one time round and the next, and they counted as one."""
    done, task = one_task(host_exe, [("u", 10)] * 20, [12_000], 250)
    assert done == [12 * (n + 1) for n in range(20)]
    assert task["period_ms"] == 10 and task["overrun"] and task["response_ms"] > 40


def test_a_replays_loops_are_as_they_were_recorded(host_exe):
    """Its waits are longer or shorter with what else there is to do."""
    calls = [("d", 1), ("d", 1), ("d", 8)] * 40
    work = [round(900 * abs(math.sin(k))) for k in range(120)]
    for loop, period in ((3, 11), (1, 2)):
        _, task = one_task(host_exe, calls, work, 500, loop=loop)
        assert task["period_ms"] == pytest.approx(period, abs=1)


def test_a_program_built_by_another_vexsim_is_refused_at_once(tmp_path):
    """It says nothing of the CPU time it's asked for, and the end of the run waited for good for
    what it would never send."""
    from vexsim.bridge.build import BuildError, find_toolchain

    source = tmp_path / "old.cpp"
    source.write_text(
        """#include <iostream>
#include <string>
int main() {
	for (std::string line; std::getline(std::cin, line);) {
		if (line == "GO") std::cout << "READY" << std::endl;
		if (line.rfind("RUN", 0) == 0) std::cout << "W -1" << std::endl;
		if (line == "STOP") return 0;
	}
}
"""
    )
    old = tmp_path / "old.exe"
    try:
        tools = find_toolchain()
    except BuildError as exc:
        pytest.skip(str(exc))
    static = ["-static"] if tools.windows else []  # (no DLLs to find)
    subprocess.run([tools.cxx, *static, "-o", str(old), str(source)], check=True)
    host = RobotHost(old, [])
    assert host.run(0).next_wake_us is None  # it still runs, with nothing asked of its CPU time
    host.close()
    with pytest.raises(HostError, match="built by another version of vexsim.*build it again"):
        RobotHost(old, [], cpu={"mode": "measure"})


# --- what a table was made from ------------------------------------------------------------------


def arguments(*args, run=True):
    parser = argparse.ArgumentParser()
    cpu.options(parser, run=run)
    return parser.parse_args(args)


def table(**changes):
    made_from = {"program": "bot", "build": "1", "robot": "r", "mode": "skills", "settings": {}}
    costs = [{"name": "control", "loop": 1, "slices": [[100, 1, 50], [30]]}]
    return {"factor": 25, "band": [15, 35], "source": "s", "costs": costs, "made_from": made_from,
            **changes}  # fmt: skip


def test_a_table_is_read_or_refused_with_what_to_do(tmp_path):
    file = tmp_path / "cpu.json"

    def read(content, *more):
        file.write_text(content if isinstance(content, str) else json.dumps(content), "utf-8")
        return cpu.config(arguments("--cpu", "charge", "--cpu-costs", str(file), *more))

    request = read(table())  # (with a slice for a task that goes on after its last)
    assert request["costs"] == [{**table()["costs"][0], "slices": [[100, 1, 50], [30], [30]]}]
    assert request["factor"] == 25 and request["file"] == "cpu.json"
    # at another ratio, its costs are as much longer; the calls they're marked at aren't
    slower = read(table(), "--cpu-factor", "35")
    assert slower["costs"][0]["slices"] == [[140, 1, 70], [42], [42]] and slower["factor"] == 35
    assert slower["band"] == [15, 35]
    # one outside the recording's range is what the Brain is taken to be, then
    assert read(table(), "--cpu-factor", "40")["band"] == [40, 40]
    assert read(table(band=[25, 25]), "--cpu-factor", "35")["band"] == [35, 35]
    again = r"record one with vexsim run --cpu measure --cpu-out FILE"
    for bad, why in (
        ({"costs_us": {"1": [100]}, "factor": 25, "band": [15, 35]}, "an older vexsim"),
        ({"source": "s", "points": [], "trials": []}, "a benchmark's or a sweep's"),
        (table(costs=[]), "no recorded costs"),
        (table(made_from=None), "no recorded costs"),
        (table(made_from={"program": "bot", "settings": ["AUTON"]}), "no recorded costs"),
        *(
            (table(costs=[{"name": "x", "loop": 1, "slices": [[100]], **wrong}]), "isn't one")
            for wrong in (
                {"slices": [[-1]]}, {"slices": [[100, 1]]}, {"slices": [[100, 2, 50, 1, 60]]},
                {"slices": [[100, 1, 200]]}, {"slices": []}, {"name": 1}, {"loop": None},
                {"loop": 0},
            )
        ),
    ):  # fmt: skip
        with pytest.raises(ValueError, match=f"{why}.*{again}"):
            read(bad)
    for bad in ("nothing", "[]", table(band=None), table(factor=0)):
        with pytest.raises(ValueError):
            read(bad)
    with pytest.raises(ValueError, match="requires --cpu-costs"):
        cpu.config(arguments("--cpu", "charge"))
    with pytest.raises(ValueError, match="measure with a session"):
        cpu.config(arguments("--cpu", "measure", "--cpu-costs", str(file)))


def test_a_build_under_another_name_is_still_the_program(tmp_path):
    """A project's folder may be renamed, or be a copy."""
    exe = tmp_path / "bot" / "robot_host.exe"
    exe.parent.mkdir()
    exe.write_bytes(b"a program")
    now = cpu.built(exe)
    for made_from, refused in (
        ({"program": "bot", "build": "1"}, False),
        ({"program": "copy of bot", "build": now["build"]}, False),
        ({"program": "other", "build": "1"}, True),
        ({}, True),
    ):
        assert bool(cpu.refusal(cpu.charge(table(made_from=made_from)), exe)) == refused


def test_building_the_same_code_again_gives_the_same_build(build, host_exe):
    """Windows' linker wrote the time in it, and every build was another."""
    before = cpu.built(host_exe)
    time.sleep(1.1)  # (that time had whole seconds)
    host_exe.unlink()
    assert build(PROJECT).executable == host_exe and cpu.built(host_exe) == before


def test_what_has_changed_since_a_recording_is_said():
    before = {"program": "bot", "build": "1", "robot": "r", "mode": "skills",
              "settings": {"PARTICLES": "2048", "GONE": "1"}}  # fmt: skip
    now = {**before, "settings": {"PARTICLES": "512", "NEW": "1"}}
    assert cpu.differences(before, before) == []
    assert cpu.differences(before, now) == ["GONE was 1", "NEW wasn't set", "PARTICLES was 2048"]
    assert cpu.differences(before, {**before, "build": "2", "robot": "s", "mode": "match"}) == [
        "the program was another build", "the robot was another", "the mode was skills",
    ]  # fmt: skip


@pytest.fixture(scope="module")
def recorded(in_cache, tmp_path_factory):
    """The example project's run at the command line, measured: its folder and what it printed.
    Its table goes in a folder that isn't there yet."""
    folder = tmp_path_factory.mktemp("recorded")

    def go(name, *args, project=ROOT / "examples" / "pros_projects" / "minimal_pros4"):
        args = ["run", str(OMNI), "--program", str(project), "--headless", "--start", "0,0,90",
                "--record", str(folder / f"{name}.csv"), *args]  # fmt: skip
        with in_cache():
            return main(args)

    assert go("off") == 0
    assert go("measured", "--cpu", "measure", "--cpu-out", str(folder / "new" / "cpu.json")) == 0
    return folder, go


def test_a_recording_replays_alike_every_time(recorded, capsys):
    folder, go = recorded
    file = folder / "new" / "cpu.json"  # (the folder was made for it)
    profile = CpuProfile.model_validate(json.loads(file.read_text(encoding="utf-8")))
    assert profile.made_from.program == "minimal_pros4" and profile.made_from.mode == "autonomous"
    assert {t.name for t in profile.costs} >= {"odometry", "User Autonomous (PROS)"}
    assert (folder / "off.csv").read_bytes() == (folder / "measured.csv").read_bytes()
    charge = ("--cpu", "charge", "--cpu-costs", str(file))
    sd = ("--sd", str(folder / "card"))  # (where a run's files go is no setting of the program's)
    assert go("once", *charge, *sd, "--cpu-out", str(folder / "once.json")) == 0
    said = capsys.readouterr().out
    assert "recorded • uncalibrated estimate" in said and "--cpu-factor replays them" in said
    assert "since it was recorded" not in said and "no recorded cost" not in said
    assert go("twice", *charge, "--cpu-out", str(folder / "twice.json")) == 0
    for name in ("csv", "json"):
        assert (folder / f"once.{name}").read_bytes() == (folder / f"twice.{name}").read_bytes()
    assert (folder / "once.csv").read_bytes() != (folder / "off.csv").read_bytes()  # (it's slower)
    # the same program told something else: said, and charged all the same
    capsys.readouterr()
    assert go("told", *charge, "--env", "AUTON=left", "--cpu-factor", "35") == 0
    said = capsys.readouterr().out
    assert "since it was recorded: AUTON wasn't set" in said and "k=35.00" in said


def test_work_that_costs_nothing_changes_nothing(recorded):
    """A replay's processor with nothing to do runs the code as it runs uncharged."""
    folder, go = recorded
    free = json.loads((folder / "new" / "cpu.json").read_text(encoding="utf-8"))
    for task in free["costs"]:
        task["slices"] = [[0 for _ in cost[:1]] for cost in task["slices"]]
    file = folder / "free.json"
    file.write_text(json.dumps(free), encoding="utf-8")
    assert go("free", "--cpu", "charge", "--cpu-costs", str(file)) == 0
    assert (folder / "free.csv").read_bytes() == (folder / "off.csv").read_bytes()


def test_another_programs_table_is_refused_before_anything_runs(
    recorded, in_cache, tmp_path, capsys
):
    folder, go = recorded
    charge = ("--cpu", "charge", "--cpu-costs", str(folder / "new" / "cpu.json"))
    refused = "cpu.json was recorded from minimal_pros4, and this is "

    def said():
        return capsys.readouterr().out

    said()
    assert go("other", *charge, project=PROJECT) == 1
    assert f"{refused}bridge_test: record one with vexsim run" in said()
    assert not (folder / "other.csv").exists()
    out = tmp_path / "out"
    with in_cache():
        args = ["bench", str(ROOT / "examples" / "scenarios" / "s_curve.yaml"), "--seeds", "1"]
        args += ["--controllers", "RAMSETE", "--workers", "1", "--out", str(out)]
        assert main([*args, *charge]) == 1
    assert f"error: controller 'RAMSETE': {refused}bench_motions" in said() and not out.exists()
    (tmp_path / ".vexsim").mkdir()
    run = f"{{name: It, robot: '{OMNI.as_posix()}', program: '{PROJECT.as_posix()}'}}"
    (tmp_path / ".vexsim" / "launch.yaml").write_text(f"configurations:\n  - {run}\n", "utf-8")
    with in_cache():
        args = ["sweep", "--root", str(tmp_path), "--runs", "It", "--out", str(out)]
        assert main([*args, *charge]) == 1
    assert f"error: It: {refused}bridge_test" in said() and not out.exists()


def test_a_table_that_cant_be_written_is_an_error_not_a_traceback(recorded, tmp_path, capsys):
    _, go = recorded
    in_the_way = tmp_path / "file"
    in_the_way.write_text("")
    assert go("unwritten", "--cpu", "measure", "--cpu-out", str(in_the_way / "cpu.json")) == 1
    assert "error: couldn't write" in capsys.readouterr().out


# --- what it comes to ----------------------------------------------------------------------------


def test_calibration_band_and_response():
    host = dict.fromkeys(cpu.KEYS, 2)
    brain = dict.fromkeys(cpu.KEYS, 8)
    brain["trig"], brain["rays"] = 4, 16
    k, low, high, ratios, source = cpu.scale(host, brain)
    assert k == pytest.approx(4)
    assert (low, high, len(ratios), source) == (2, 8, 7, "V5 session")
    tasks = [
        dict(priority=p, period_ms=t, work_ms=c) for p, t, c in [(8, 10, 3), (8, 10, 2), (9, 4, 1)]
    ]
    cpu.responses(tasks, (0.5, 2))
    assert [t["response_ms"] for t in tasks] == [7, 7, 1]
    assert tasks[0]["reading_age_ms"] == 17
    # at half and at twice the costs, when the three ask for one and a half times what there is
    assert [t["response_low_ms"] for t in tasks] == [3, 3, 0.5]
    assert [t["response_high_ms"] for t in tasks] == [60, None, 2]
    tasks[0]["work_ms"] = 10
    cpu.responses(tasks)
    assert tasks[0]["overrun"]


def test_an_equal_only_gets_a_tick_for_each_of_the_tasks_own():
    """FreeRTOS shares the processor out by ticks: MCL's 10 ms don't all go before the control
    loop's tenth of one."""
    control = dict(priority=8, period_ms=10, work_ms=0.1)
    mcl = dict(priority=8, period_ms=30, work_ms=10)
    cpu.responses([control, mcl])
    assert control["response_ms"] == pytest.approx(1.1) and not control["overrun"]
    assert mcl["response_ms"] == pytest.approx(10.2)  # (two of control's fit in that)
    above = dict(mcl, priority=9)
    cpu.responses([control, above])
    assert control["response_ms"] == pytest.approx(10.1) and control["overrun"]


def test_a_response_is_the_longest_the_kernel_could_make_it():
    """Tasks that are all due at once, in every order they may come in. An estimate without the
    turns that begin late in a tick is too short for two of these, and one with a turn more for
    everything is for one of them."""
    r = random.Random(21)

    def work():  # (as good as never exactly a tick's)
        return round(r.choice([0.02, 0.1, 0.4, 0.9, 1.2, 2.3, 4, 8]) * r.uniform(0.9, 1.1), 3)

    exact = sets = 0
    while sets < 30:
        tasks = [
            dict(priority=r.choice([8, 8, 8, 9]), period_ms=r.choice([5, 10, 10, 20, 30]),
                 work_ms=work())
            for _ in range(r.randint(2, 4))
        ]  # fmt: skip
        if sum(t["work_ms"] / t["period_ms"] for t in tasks) > 0.85:
            continue
        sets += 1
        scripts, costs = [], {}
        for k, t in enumerate(tasks):
            # all wait for 30 ms; then each does its work, up to a look at the clock, every period
            calls = [("u", 30), *[("m",), ("u", t["period_ms"])] * 9]
            scripts.append({"name": f"t{k}", "priority": t["priority"], "repeat": 1, "start": "i",
                            "calls": calls})  # fmt: skip
            costs[f"t{k}"] = [[0], [round(t["work_ms"] * 1000), 1, round(t["work_ms"] * 1000)]]
        longest = 0
        for order in itertools.permutations(range(len(tasks))):
            said = Kernel([scripts[k] for k in order], [], costs).run(100)
            done = next(us for k, _, letter, *_, us in said if order[k] == 0 and letter == "m")
            longest = max(longest, done / 1000 - 30)
        cpu.responses(tasks)
        assert longest <= tasks[0]["response_ms"] + 1e-6
        exact += longest == pytest.approx(tasks[0]["response_ms"])
    assert exact >= 20


def lines(*tasks):
    """A measured host's profile: (name, [(at_ms, ms of work)]) by task."""
    yield from (f"K {key} 1" for key in cpu.KEYS)
    for number, (name, slices) in enumerate(tasks, 1):
        yield f"T {number} 8 0 {name}"
        yield from (f"{at * 1000:.0f} {at * 1000:.0f} {ms * 1e6:.0f} 1" for at, ms in slices)


def test_a_tasks_loop_is_added_up():
    """Its period is the loop's, and its work all it does in one, however often it waits there."""
    measure = {"mode": "measure", "factor": 1}
    waits = [(10 * k + at, 1) for k in range(50) for at in (0, 1, 2)]  # delays of 1, 1 and 8 ms
    at_once = [(10 * k, 1) for k in range(50) for _ in range(3)]  # (as after a notification)
    for slices in (waits, at_once):
        (task,) = cpu.summarize(lines(("three", slices)), 0.5, measure)["tasks"]
        assert (task["period_ms"], task["work_ms"], task["response_ms"]) == (10, 3, 3)
        assert task["utilization_pct"] == pytest.approx(30) and not task["overrun"]
    # one whose period varies has a loop of one: MCL's, 25 ms while it drives and 35 at rest,
    # even if the two should come in a pattern
    for rest in (range(20, 40), range(0, 60, 5)):
        times = [sum(35 if k in rest else 25 for k in range(n)) for n in range(60)]
        (task,) = cpu.summarize(lines(("mcl", [(t, 5) for t in times])), 2, measure)["tasks"]
        assert (task["period_ms"], task["work_ms"]) == (25, 5)


def test_tasks_that_never_met_dont_wait_for_each_other():
    """LemLib makes a task for each motion, one after another. Nor does a task that's there all
    along wait for more of them than there are at a time."""
    motions = [(f"motion {n}", [(100 * n + 10 * k, 1) for k in range(10)]) for n in range(5)]
    odometry = ("odometry", [(10 * k, 0.5) for k in range(50)])
    profile = cpu.summarize(lines(*motions, odometry), 0.5, {"mode": "measure", "factor": 1})
    assert [t["response_ms"] for t in profile["tasks"]] == [1.5] * 6


def test_a_profile_has_its_numbers_at_both_ends_of_the_range():
    """A Brain is 15 to 35 times slower than the PC, taken to be 25."""
    work = (
        ("control", [(10 * k, 0.13) for k in range(50)]),
        ("mcl", [(20 * k, 0.4) for k in range(25)]),
    )
    profile = cpu.summarize(lines(*work), 0.5, {"mode": "measure"})
    assert (profile["factor"], profile["band"]) == (25, [15, 35])
    ends = [profile[f"total{end}_pct"] for end in ("_low", "", "_high")]
    assert ends == pytest.approx([(1.3 + 2) * k for k in (15, 25, 35)])
    control, mcl = profile["tasks"]
    ends = [mcl[f"brain_{end}_ms"] for end in ("low", "mean", "high")]
    assert ends == pytest.approx([6, 10, 14])
    # (MCL has a tick for each of control's: 1.95, 3.25 and 4.55 ms of work take 2, 4 and 5)
    ends = [control[f"response{end}_ms"] for end in ("_low", "", "_high")]
    assert ends == pytest.approx([1.95 + 2, 3.25 + 4, 4.55 + 5])


def test_a_replays_response_is_what_its_processor_gave():
    request = recording(("slow", [1]))
    said = ["T 1 8 0 slow", *(f"{10000 * k} {10000 * k + 4000} 1000000 1" for k in range(20))]
    (task,) = cpu.summarize(said, 0.2, request)["tasks"]
    assert (task["work_ms"], task["response_ms"], task["reading_age_ms"]) == (1, 4, 14)
    assert task["response_low_ms"] is None and task["response_high_ms"] is None


def profiled(used, name="motion control", *, response=1.0, brain=1.0, band=(25, 25)):
    """A trial's profile with one task, its numbers as they are at 25 times the PC's time."""
    low, high = band[0] / 25, band[1] / 25
    times = {"brain_mean_ms": brain, "brain_low_ms": brain * low, "brain_high_ms": brain * high}
    for key, by in (("response_ms", 1), ("response_low_ms", low), ("response_high_ms", high)):
        times[key] = None if response is None else response * by
    return dict(mode="measure", source="test", factor=25, band=list(band), total_pct=used,
                total_low_pct=used * low, total_high_pct=used * high,
                tasks=[dict(name=name, period_ms=10, **times)])  # fmt: skip


def test_a_profile_can_be_judged_at_another_factor_with_nothing_run_again():
    """Once a Brain is measured, what a sweep recorded is enough. It's what measuring with that
    factor would have said, the tasks that came and went included."""
    said = ["K trig 2.0", "T 1 8 0 motion", *(f"{10000 * k} {10000 * k} 30123 3 2:15001"
            for k in range(40)), "T 2 8 0 MCL"]  # fmt: skip
    said += [f"{25000 * k} {25000 * k} {200000 + 7001 * (k % 5)} 9" for k in range(16)]
    said += ["T 3 9 0 early", *(f"{5000 * k} {5000 * k} 40000 1" for k in range(9))]

    def measured(**request):
        return cpu.summarize(said, 0.4, {"mode": "measure", **request})

    assert cpu.at_factor(measured(), 25, (15, 35)) == measured()
    again, straight = cpu.at_factor(measured(), 40), measured(factor=40)
    assert again["band"] == straight["band"] == [40, 40]
    assert again["total_pct"] == pytest.approx(straight["total_pct"])
    for one, other in zip(again["tasks"], straight["tasks"], strict=True):
        assert one.pop("alive_s") == other.pop("alive_s") and one == pytest.approx(other)
    motion, mcl, early = again["tasks"]  # (MCL waits for both, and `early` for neither)
    assert mcl["response_ms"] > mcl["work_ms"] + motion["work_ms"] + early["work_ms"] - 0.01
    assert early["response_ms"] == pytest.approx(1.6)
    CpuProfile.model_validate({**again, "tasks": []})


def test_a_particle_sweep_is_judged_once_a_brain_is_measured(tmp_path, monkeypatch, capsys):
    """examples/scripts/mcl_particles.py: which settings' errors differ, by seeds that share their
    noise, and which fit a Brain at any factor, from what it keeps of a sweep's results."""
    from examples.scripts import mcl_particles
    from vexsim.app.sweeps import CSV_COLUMNS

    r = random.Random(1)
    noise = [r.gauss(1.5, 0.6) for _ in range(60)]
    worse, lost = {256: 0.5, 512: 0.0, 1024: 0.02}, set()
    motion = ["T 1 8 0 motion control"]
    motion += [f"{10000 * k} {10000 * k} 20000 1" for k in range(99)]

    def result(name, seeds, measured):
        folder = tmp_path / "results" / name
        folder.mkdir(parents=True)
        lines, held = [",".join(CSV_COLUMNS)], []
        for setting, more in worse.items():
            for seed in range(seeds):
                error = noise[seed] + more + random.Random(setting * seed).gauss(0, 0.1)
                row = {"variation": setting, "seed": seed, "max_in": "3.0", "lost": error > 2}
                if error > 2:
                    lost.add((setting, seed))
                row |= {"mean_in": f"{error:.4f}", "final_in": f"{error:.4f}"}
                lines.append(",".join(str(row.get(name, "")) for name in CSV_COLUMNS))
                mcl = [f"{25000 * k} {25000 * k} {setting * 300} 9" for k in range(39)]
                profile = cpu.summarize([*motion, "T 2 8 0 MCL", *mcl], 1.0, {"mode": "measure"})
                held.append(
                    dict(run="It", setting=str(setting), seed=seed, error_in=1, profile=profile)
                )
        (folder / "trials.csv").write_text("\n".join(lines) + "\n", encoding="utf-8")
        if measured:
            (folder / "cpu.json").write_text(json.dumps({"trials": held}), encoding="utf-8")

    def go(*args):
        assert mcl_particles.main([str(a) for a in args]) == 0
        return capsys.readouterr().out

    result("accuracy", 60, False)
    result("costs", 2, True)
    first = go(tmp_path / "results", "--keep", tmp_path / "kept")
    assert first.startswith("60 seeds a setting")
    pairs = {
        line.split()[0] + line.split()[2]: line for line in first.splitlines() if " – " in line
    }
    assert pairs["256512"].count("they differ") == pairs["2561024"].count("they differ") == 3
    assert pairs["5121024"].count("alike to 0.1 in") == 2
    said = [line.split()[-3:] for line in first.splitlines()[2:5]]
    assert said == [[str(sum(p == q for p, _ in lost)), "of", "60"] for q in worse]
    # 512 particles are the best, until a Brain is so slow that nothing fits
    best = "512 is the best that fits"
    assert [line.split("-> ")[1] for line in first.splitlines() if "->" in line] == [best] * 3
    assert go(tmp_path / "kept") == first  # what's kept is all it takes
    slow = go(tmp_path / "kept", "--cpu-factor", 40, "--cpu-factor", 80)
    chosen = [line.split("-> ")[1] for line in slow.splitlines() if "->" in line]
    assert chosen == [best, "none fits"]
    # a session's kernels give a factor of their own: the PC's times 40
    monkeypatch.setattr(cpu, "brain_times", lambda folder: {"trig": 80.0})
    monkeypatch.setattr(cpu, "scale", lambda host, brain: (40.0, 35.0, 45.0, {}, "V5 session"))
    assert go(tmp_path / "kept", "--cpu-session", "here").count("\n          40 ") == 3
    # and the sweep that docs/benchmarking.md tells of is kept, for when there's a Brain to ask
    said = go("--cpu-factor", 15)
    assert said.startswith("160 seeds a setting") and "-> 2048 is the best that fits\n" in said


def test_a_robots_log_says_how_much_slower_its_brain_is(monkeypatch, capsys):
    """examples/scripts/brain_factor.py: 30 times, though a third of its updates had other tasks'
    turns in them, and it used fewer sensors than the replay did."""
    from types import SimpleNamespace

    import numpy as np

    from examples.scripts import brain_factor

    r = random.Random(1)

    def ms(used, resampled):
        return (0.05 + 0.035 * used + 0.02 * resampled) * r.uniform(0.9, 1.1)

    def updates(count, sensors, robot=False):
        for _ in range(count):
            did = r.choice(sensors), float(r.random() < 0.3)
            took = 30 * ms(*did) + (r.random() < 0.33) if robot else math.nan
            stats = {"resampled": did[1], "compute_ms": took}
            readings = [(0,) * 7 + (0 if k < did[0] else 2,) for k in range(6)]
            yield SimpleNamespace(readings=readings, stat=stats.get)

    logs = {
        "robot": SimpleNamespace(updates=[*updates(600, [1, 2, 2, 3], robot=True)]),
        "silent": SimpleNamespace(updates=[*updates(9, [2])]),
    }
    monkeypatch.setattr(brain_factor.MclLog, "read", lambda path: logs[path.stem])
    did = brain_factor.work(SimpleNamespace(updates=[*updates(600, [2, 3, 4])]))
    here = did, np.array([ms(used, resampled) for _, used, resampled in did])
    monkeypatch.setattr(brain_factor, "replay", lambda path, localize: here)
    assert brain_factor.main(["robot.1239e", "silent.1239e"]) == 0
    said = capsys.readouterr().out.splitlines()
    assert said[0] == "silent.1239e doesn't say how long its updates took"
    low, middle, high = (float(n) for n in said[2].split()[-3:])
    assert 25 < low < middle < high < 40 and middle == pytest.approx(31, abs=1.5)
    assert said[3].startswith(f"A Brain is about {middle:.0f} times slower than this PC")


def test_front_includes_near_best_and_budget_choice(tmp_path):
    trials = []
    for setting, cost, error in [("a", 20, 1.08), ("b", 35, 1.04), ("c", 65, 1), ("d", 45, 1.1)]:
        profile = profiled(cost)
        trials.append(dict(run="A", setting=setting, seed=0, error_in=error, profile=profile))
    report = cpu.write_trials(tmp_path, trials, budget=60, epsilon=0.1, control_ms=2)
    a, b, c, d = report["points"]
    assert a["cheapest_near_best"] and b["best_in_budget"]
    assert c["front"] and not c["within_budget"] and not d["front"]
    assert (
        json.loads((tmp_path / "cpu.json").read_text(encoding="utf8"))["points"] == report["points"]
    )


def test_a_choice_says_at_which_costs_it_holds():
    """The Brain's speed is a guess, 15 to 35 times the PC's: a setting that fits the budget at
    25 may not at 35."""

    def trial(setting, used, error):
        profile = profiled(used, response=used / 20, brain=used / 10, band=(15, 35))
        return dict(run="A", setting=setting, seed=0, error_in=error, profile=profile)

    def said(*settings):
        trials = [trial(*s) for s in settings]
        limits = dict(budget=60, epsilon=0.1, control_ms=2)
        report = dict(source="a guess", factor=25, band=[15, 35], advice="",
                      points=cpu.frontier(trials, **limits), **limits)  # fmt: skip
        CpuFront.model_validate(report)
        return cpu.summary_lines(report)

    # by their control loop's response, 256 particles fit at any of them, 512 up to 25 times and
    # 1024 only at 15
    settings = ("256", 20, 3.0), ("512", 32, 2.0), ("1024", 60, 1.0)
    head, small, middle, large, *_ = said(*settings)
    assert "k=25, range 15–35" in head
    assert small.endswith("best in budget at 35×") and middle.endswith("best in budget at 25×")
    assert large.endswith("best in budget at 15×")
    assert "32.00% [19.20, 44.80]" in middle and "control R 1.600 [0.960, 2.240] ms" in middle
    endless = dict(cpu.frontier([trial(*settings[1])])[0], control_high_ms=None)  # (at 35 times)
    limits = dict(budget=60, epsilon=0.1, control_ms=2)
    report = dict(source="a guess", factor=25, band=[15, 35], points=[endless], **limits)
    assert "control R 1.600 [0.960, –] ms" in cpu.summary_lines(report)[1]
    assert said(settings[0])[1].endswith("best in budget over the whole range")
    _, only, nothing, _ = said(settings[2])
    assert only.endswith("best in budget at 15×") and nothing.endswith("both limits at 25×.")


def test_a_setting_that_lost_seeds_isnt_compared():
    """One that finished 1 seed of 5, its easiest, was called the best."""

    def trial(setting, seed, cost, error):
        profile = profiled(cost)
        return dict(run="A", setting=setting, seed=seed, error_in=error, profile=profile)

    whole = [trial("512", seed, 20, 1 + seed / 10) for seed in range(5)]
    crashed = [trial("256", 0, 10, 0.4), trial("256", 1, 10, None)]  # (one never said a pose)
    picks = ("front", "cheapest_near_best", "best_in_budget")
    for seeds in (None, range(5)):
        full, part = cpu.frontier([*whole, *crashed], seeds=seeds)
        assert all(full[pick] for pick in picks) and (full["trials"], full["asked"]) == (5, 5)
        assert not any(part[pick] for pick in picks) and not part["within_budget"]
        assert (part["trials"], part["asked"], part["complete"]) == (1, 5, False)
    # every setting lost the same one: only what was asked for says so
    fewer = [t for t in whole if t["seed"] != 4]
    assert cpu.frontier(fewer)[0]["front"]
    assert not cpu.frontier(fewer, seeds=range(5))[0]["front"]
    # one that crashed every time left nothing here: it's in the table for having been asked for
    limits = dict(budget=60, epsilon=0.1, control_ms=2)
    asked = [("A", "128"), ("A", "512")]
    points = cpu.frontier(fewer, asked=asked, seeds=range(5), **limits)
    assert [(p["setting"], p["trials"], p["p95_in"] is None) for p in points] == [
        ("128", 0, True),
        ("512", 4, False),
    ]
    said = cpu.summary_lines(dict(source="test", points=points, **limits))
    assert said[1] == "  A / 128  not compared: 0 of its 5 seeds gave a result"
    assert said[2].endswith("not compared: 4 of its 5 seeds gave a result")
    assert "every seed's result" in said[3]
    CpuFront(source="test", points=points, advice="", **limits)  # (as the page takes them)


def test_a_setting_whose_costs_lack_a_tasks_says_so():
    """Its task took no time, so it's in no budget: the table gave a control response and seeds'
    results that were there as the reason."""

    def trial(setting, **more):
        profile = profiled(10)
        profile["tasks"].append({**profile["tasks"][0], "name": "moveToPose", **more})
        return dict(run="A", setting=setting, seed=0, error_in=1.0, profile=profile)

    whole, lacks = cpu.frontier([trial("whole"), trial("lacks", missing_cost=True)])
    assert (whole["uncosted"], whole["within_budget"]) == ([], True)
    assert (lacks["uncosted"], lacks["within_budget"]) == (["moveToPose"], False)
    limits = dict(budget=60, epsilon=0.1, control_ms=2)
    said = cpu.summary_lines(dict(source="test", points=[lacks], **limits))
    assert said[1].endswith("no recorded cost for moveToPose, so in no budget")
    assert "every task's cost" in said[2]
    CpuFront(source="test", points=[whole, lacks], advice="", **limits)  # (as the page has them)


def test_results_kept_from_before_still_open():
    """A run and a benchmark the app kept before the range, the names and the marks came."""
    task = dict(id=1, name="control", priority=8, approximate=False, slices=2, period_ms=10.0,
                period_p95_ms=10.0, calls_per_s=1.0, mean_ms=1.0, p95_ms=1.0, max_ms=1.0,
                utilization_pct=1.0, brain_mean_ms=1.0, brain_low_ms=1.0, brain_high_ms=1.0,
                brain_p95_ms=1.0, brain_pct=1.0, response_ms=1.0, reading_age_ms=11.0,
                overrun=False)  # fmt: skip
    CpuProfile.model_validate(
        dict(mode="measure", source="s", factor=25, band=[15, 35], ratios={}, host_kernels_us={},
             duration_s=1.0, tasks=[task], total_pct=1.0, costs_us={"1": [100, 90]})
    )  # fmt: skip
    point = dict(run="A", setting="a", utilization_pct=1.0, p95_in=1.0, control_ms=1.0,
                 brain_ms=1.0, within_budget=True, trials=1, asked=1, complete=True, front=True,
                 cheapest_near_best=True, best_in_budget=True)  # fmt: skip
    front = dict(source="s", points=[point], advice="", budget=60, epsilon=0.1, control_ms=2)
    CpuFront.model_validate(front)
    assert cpu.summary_lines(front)[1].endswith("front, cheapest near best, best in budget")


def test_p95_is_the_one_the_benchmarks_have():
    from vexsim.bench.compare import paired

    values = [3.0, 1.0, 2.0, 5.0, 4.0]
    assert cpu.p95(values) == paired("x", values, values).p95_a == 4.8


def test_unknown_control_response_in_one_seed_excludes_the_setting():
    def trial(seed, profile):
        return dict(run="A", setting="a", seed=seed, error_in=1, profile=profile)

    for unknown in (
        {**profiled(25), "tasks": []},
        profiled(25, response=None),
        profiled(25, "logging"),
    ):
        (point,) = cpu.frontier([trial(0, profiled(25)), trial(1, unknown)])
        assert point["control_ms"] is None
        assert not point["within_budget"] and not point["best_in_budget"]


def test_observing_a_cpp_benchmark_leaves_the_trial_file_identical(tmp_path, in_cache, monkeypatch):
    from vexsim.bench.report import write_csv, write_report
    from vexsim.bench.runner import run_bench

    path = ROOT / "examples/scenarios/s_curve.yaml"
    monkeypatch.setattr("os.cpu_count", lambda: 2)
    with in_cache():
        off = run_bench(path, [0], controllers=["RAMSETE"])
        measured = run_bench(path, [0], controllers=["RAMSETE"], cpu={"mode": "measure"})
    assert (
        write_csv(tmp_path / "off.csv", off.rows).read_bytes()
        == write_csv(tmp_path / "on.csv", measured.rows).read_bytes()
    )
    assert not off.cpu_trials
    (trial,) = measured.cpu_trials
    assert trial["profile"]["costs"]
    assert trial["profile"]["made_from"]["program"] == "bench_motions"
    assert any(task["period_ms"] for task in trial["profile"]["tasks"])
    # the budget's table knows how many seeds were asked for: had another crashed, it would say so
    pytest.importorskip("matplotlib")
    for seeds, complete in (([0], True), ([0, 1], False)):
        measured.seeds = seeds
        write_report(measured, tmp_path / "out", worst_cases=False)
        (point,) = measured.cpu_summary["points"]
        assert (point["complete"], point["asked"]) == (complete, len(seeds))
    kept = json.loads((tmp_path / "out" / "cpu.json").read_text(encoding="utf-8"))
    assert kept["trials"][0]["profile"] == json.loads(json.dumps(trial["profile"]))
    measured.cpu_trials = [{**trial, "setting": "another"}]
    assert [p["trials"] for p in measured.write_cpu(tmp_path)["points"]] == [0, 1]


def test_a_charged_trial_that_runs_again_is_charged_again(tmp_path, in_cache):
    """The log of a benchmark's worst trial was of another run, one without the costs."""
    from vexsim.bench.report import write_worst_cases
    from vexsim.bench.runner import run_bench

    path = ROOT / "examples/scenarios/s_curve.yaml"

    def bench(request):
        with in_cache():
            return run_bench(path, [0], controllers=["RAMSETE"], workers=1, cpu=request)

    measured = bench({"mode": "measure"})
    profile = measured.cpu_trials[0]["profile"]
    slow = [{**task, "slices": [[2000]] * len(task["slices"])} for task in profile["costs"]]
    charged = bench(cpu.charge({**profile, "costs": slow}))
    (again,) = write_worst_cases(charged, tmp_path).values()
    errors = [charged.rows[0]["final_error_in"], measured.rows[0]["final_error_in"]]
    # bench.json says so, for a comparison with one that wasn't
    said = charged.settings()["cpu_charged"]
    assert (said["path"], said["factor"]) == ("the cost table", 25) and said["digest"]
    assert "cpu_charged" not in measured.settings()
    assert again.row()["final_error_in"] == errors[0] != errors[1]


def test_runs_timed_against_two_brains_are_compared_apart(tmp_path):
    """A session's factor is each trial's own (its host times the kernels anew), so it doesn't
    tell two sessions apart: the Brain's own times do."""

    def trial(run, seed, brain, host):
        ratio = brain / host
        profile = {
            "mode": "measure", "source": "timed", "factor": ratio, "band": [ratio, ratio],
            "ratios": {"trig": ratio}, "host_kernels_us": {"trig": host}, "tasks": [],
            "total_pct": 1.0, "total_low_pct": 1.0, "total_high_pct": 1.0,
        }  # fmt: skip
        return {"run": run, "setting": "x", "seed": seed, "error_in": 1.0, "profile": profile}

    trials = [
        trial(run, seed, brain, host)
        for run, brain in (("A", 52.314), ("B", 52.314), ("Old Brain", 60.1))
        for seed, host in ((0, 2.1337), (1, 2.9071))
    ]
    report = cpu.write_trials(tmp_path, trials)
    assert {p["run"] for p in report["points"]} == {"A", "B"}
    assert [{p["run"] for p in way["points"]} for way in report["others"]] == [{"Old Brain"}]
    assert "others" not in cpu.write_trials(tmp_path, trials[:4])


def test_a_sweep_measures_the_runs_that_ask_for_it_and_can_charge_all(
    tmp_path, in_cache, monkeypatch, capsys
):
    """The app's check box for it is a run's own, and is saved with it. Any trial's profile is a
    recording to charge others with."""
    from vexsim.app import results
    from vexsim.workers import default_workers

    asked = []

    def workers(measuring=False):
        asked.append(measuring)
        return min(2, default_workers(measuring))

    monkeypatch.setattr("vexsim.workers.default_workers", workers)
    (tmp_path / ".vexsim").mkdir()
    run = f"robot: '{OMNI.as_posix()}', program: '{PROJECT.as_posix()}'"
    (tmp_path / ".vexsim" / "launch.yaml").write_text(
        f"configurations:\n  - {{name: It, {run}, env: {{VEXSIM_CPU: measure}}}}\n"
        f"  - {{name: Other, {run}}}\n",
        "utf-8",
    )

    def sweep(name, *more):
        out = tmp_path / f"{name}{len(asked)}"
        args = ["--root", str(tmp_path), "--runs", name, "--seeds", "1", "--max-seconds", "0.1"]
        with in_cache():
            assert main(["sweep", *args, "--out", str(out), *more]) == 0
        (about,) = results.list_results(out)
        result = results.read_result(out, about["id"])
        return result.get("cpu"), results.result_dir(out, about["id"])

    said, folder = sweep("It")
    assert said["mode"] == "measure"
    files = "(result.json, trials.csv, steps.csv, cpu_trials.csv, cpu.json)"
    assert f"wrote {folder} {files}" in capsys.readouterr().out  # every file there is
    assert sweep("Other")[0] is None
    assert "(result.json, trials.csv, steps.csv)" in capsys.readouterr().out
    (trial,) = json.loads((folder / "cpu.json").read_text(encoding="utf-8"))["trials"]
    recorded = tmp_path / "recorded.json"
    recorded.write_text(json.dumps(trial["profile"]), encoding="utf-8")
    said, _ = sweep("Other", "--cpu", "charge", "--cpu-costs", str(recorded))
    assert said["mode"] == "charge" and said["source"].startswith("recorded")
    assert asked == [True, False, False]


def test_the_page_gets_a_profile_without_its_costs(monkeypatch):
    """They're for the file, and may be hundreds of kilobytes."""
    from types import SimpleNamespace

    from vexsim.app.worker import Worker

    monkeypatch.setattr("vexsim.app.frames.routine_of", lambda sim, route: {"steps": []})
    program = SimpleNamespace(cpu_report={"tasks": [], "costs": [{"name": "control"}]})
    worker = SimpleNamespace(sim=SimpleNamespace(program=program), route=None)
    assert Worker.routine_now(worker) == {"steps": [], "cpu": {"tasks": []}}


def test_trials_that_are_timed_run_on_half_the_processors(monkeypatch):
    """Two threads that share a core each take longer over the same work."""
    from vexsim.workers import default_workers

    for processors, usual, measuring in ((32, 31, 16), (2, 1, 1), (1, 1, 1)):
        monkeypatch.setattr("os.cpu_count", lambda count=processors: count)
        assert (default_workers(), default_workers(measuring=True)) == (usual, measuring)
