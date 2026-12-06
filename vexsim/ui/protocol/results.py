"""What the long jobs find: motor curves, drift, odometry, benchmarks, sweeps."""

from __future__ import annotations

from typing import Any, Literal

from vexsim.app.runspec import RunSpec
from vexsim.app.sweeps import Sweep
from vexsim.ui.protocol.base import ResultKind, _Message


class MotorCurve(_Message):
    command: str  # "velocity" or "voltage"
    label: str
    speed_rpm: list[float]
    torque_nm: list[float]
    current_a: list[float]
    power_w: list[float]


class MotorCurves(_Message):
    """A motor on the simulated dynamometer, under each command."""

    cartridge: str
    supply_voltage: float
    current_limit_a: float
    curves: list[MotorCurve]


class DriftRun(_Message):
    lateral_mu: float
    true: list[tuple[float, float]]
    odometry: list[tuple[float, float]]
    final_error_in: float


class Drift(_Message):
    """An arc at fixed side speeds, for each roller friction: the true path against what
    drive-encoder odometry believes."""

    left: float
    right: float
    seconds: float
    runs: list[DriftRun]


class OdometryEstimate(_Message):
    name: str
    path: list[tuple[float, float, float]]
    position_error_in: list[float]
    heading_error_deg: list[float]
    final_in: float
    final_deg: float
    worst_in: float


class Odometry(_Message):
    """A scripted drive, and each baseline localizer's estimate against the truth."""

    script: str
    noise: str | None
    seed: int
    time_s: list[float]
    truth: list[tuple[float, float, float]]
    estimates: list[OdometryEstimate]


class ResultAbout(_Message):
    """A saved result of a benchmark, a sweep or a calibration (``GET /api/results/{kind}``)."""

    id: str
    kind: ResultKind
    title: str
    created: float
    summary: str


class ScenarioController(_Message):
    name: str
    kind: str
    project: str | None
    native: bool = False  # robot code (a PROS project) that localizes itself: one combination


class ScenarioInfo(_Message):
    """A benchmark scenario, described (``GET /api/bench/scenario?path=``)."""

    name: str
    description: str
    path: str
    robot: str  # workspace paths
    field: str | None
    task: str
    tolerance_in: float | None
    time_limit_s: float
    noise: str | None
    disturbances: list[str]
    randomized: list[str]  # what each seed changes
    localizers: list[str]
    controllers: list[ScenarioController]


class Metric(_Message):
    key: str
    label: str


class Combination(_Message):
    localizer: str
    controller: str


class Stats(_Message):
    mean: float
    median: float
    p95: float
    max: float


class BenchSummary(_Message):
    localizer: str
    controller: str
    trials: int
    success_rate: float | None
    timeouts: int
    stats: dict[str, Stats | None]  # by metric key; None when no trial has a value
    # how its trials ended (results kept before these were measured have none)
    moving: int = 0  # reported done while the robot still moved
    lost: int = 0  # the estimate more than 6 in off at some point
    touching: int = 0  # ended touching a wall
    reported: dict[str, int] = {}  # the robot code's own words for how its motion ended


class WorstCase(_Message):
    localizer: str
    controller: str
    seed: int
    file: str  # its telemetry log, in the result's folder


class BenchResult(_Message):
    """A benchmark's result (``GET /api/results/bench/{id}``). ``rows`` are the trials, as
    trials.csv has them."""

    about: ResultAbout
    scenario: ScenarioInfo
    first_seed: int
    seeds: int
    workers: int
    wall_time_s: float
    metrics: list[Metric]
    combos: list[Combination]
    summary: list[BenchSummary]
    rows: list[dict[str, Any]]
    worst: list[WorstCase]
    report: str | None  # report.html, when matplotlib is there to draw its charts
    files: list[str]
    command: str  # the vexsim bench command that runs the same benchmark


class ResultReplayRequest(_Message):
    file: str  # a telemetry log in the result's folder (a benchmark's worst case)


class SweepsFile(_Message):
    """The workspace's sweeps (``.vexsim/sweeps.yaml``); ``error`` if that file can't be
    read."""

    file: str
    sweeps: list[Sweep]
    error: str | None = None


class SaveSweeps(_Message):
    sweeps: list[Sweep]


class SweepVariation(_Message):
    label: str
    env: dict[str, str]


class MotionTarget(_Message):
    """What a step aims for, as the robot code has it (LemLib's frame)."""

    x: float | None
    y: float | None
    theta: float | None  # the heading to end at; with ``facing``, the angle off the point
    facing: bool  # to end facing (x, y), not there
    tolerance_in: float | None
    tolerance_deg: float | None


class MotionRow(_Message):
    """One step of a routine as it went (``vexsim.runtime.motions.Motion.row``): a motion the
    robot code reported, or a route's step. Times are seconds into its period; poses are
    LemLib's (x, y in inches, theta in degrees clockwise from +y)."""

    number: int  # from 1
    name: str
    label: str
    phase: str
    target: MotionTarget
    started_s: float | None  # None: the run ended before it
    ended_s: float | None  # None: it was still going when the run ended
    # when it ended on the run's own clock, where a recording of the run has it (results
    # kept before rows had it have none)
    time_s: float | None = None
    duration_s: float | None
    result: str | None  # the code's word for how it ended
    end: Literal["settled", "passed", "gave up"] | None
    pose: tuple[float, float, float] | None  # where the robot really was when it ended
    estimate: tuple[float, float, float] | None  # where the code thought it was
    error_in: float | None  # the robot's true distance to the target
    error_deg: float | None
    believed_in: float | None  # the same from the code's estimate
    believed_deg: float | None
    localization_in: float | None  # the estimate's own error then
    exit_speed_in_s: float | None  # how fast the robot still moved (over 30 ms)
    exit_yaw_deg_s: float | None
    moving: bool  # called settled while moving
    missed: bool  # called settled or passed outside its tolerance


class PeriodRow(_Message):
    """How a competition period went (``vexsim.runtime.motions.Period.row``)."""

    name: str
    limit_s: float | None  # its time limit; None: the code decided
    # field control holds the period to its time (a match, a skills run): it goes on after
    # its function returns. Otherwise a limit only caps it (results kept before this say no)
    held: bool = False
    seconds: float | None  # how long its code took; None: still going when the run stopped
    cut: bool  # field control ended it
    overran: bool  # with no field control, it ran past its time
    # seconds into the period at which the robot was judged: when its time was up, if it
    # was still going or field control held it; else when its code finished
    at_s: float | None = None
    pose: tuple[float, float, float] | None  # the robot then
    estimate: tuple[float, float, float] | None
    perimeter_gap_in: float | None  # from the robot's outline to the nearest wall then
    perimeter_clear: bool | None


class RunMotions(_Message):
    """How a run's routine went (``vexsim.app.frames.routine_of``): each step, against where
    the robot really was, and each competition period."""

    steps: list[MotionRow]
    periods: list[PeriodRow]
    route: bool  # the steps are a route's (the autonomous maker's), not motions the code reported


class Spread(_Message):
    """A number over the trials that have it."""

    n: int
    mean: float
    p95: float
    min: float
    max: float


class StepSummary(_Message):
    """One step over a run and variation's trials."""

    number: int
    label: str
    varies: bool  # it isn't the same step in every trial
    trials: int
    ended: int
    results: dict[str, int]  # how it ended, counted ("not reached", "still going" too)
    moving: int
    missed: int
    ended_s: Spread | None
    duration_s: Spread | None
    error_in: Spread | None
    error_deg: Spread | None
    believed_in: Spread | None
    believed_deg: Spread | None
    localization_in: Spread | None
    exit_speed_in_s: Spread | None
    exit_yaw_deg_s: Spread | None


class SweepSummary(_Message):
    """A run and variation of a sweep, over its seeds (``vexsim.app.sweeps.summarize``)."""

    run: str
    variation: str
    trials: int
    finished: int
    failed: int
    seconds: Spread | None
    autonomous_s: Spread | None
    autonomous_limit_s: float
    late: int  # trials whose autonomous didn't fit in its time
    perimeter_checked: int
    perimeter_clear: int
    perimeter_gap_in: Spread | None
    estimated: int  # trials whose code reported a pose
    lost: int  # of those, the ones more than 6 in off at some point
    mean_in: Spread | None
    max_in: Spread | None
    final_in: Spread | None
    steps: list[StepSummary]


class SweepRank(_Message):
    """A variation of a sweep over all its trials, as ``vexsim.app.sweeps.rank`` orders them:
    best first by how far the code's pose was from the truth."""

    variation: str
    runs: int
    trials: int
    failed: int
    estimated: int  # trials whose code reported a pose
    lost: int  # of those, the ones more than 6 in off at some point
    mean_in: float | None  # the position error, averaged over the trials' means
    final_in: float | None  # ... at the end
    max_in: float | None  # the worst moment of any trial


class SweepTrial(_Message):
    """One run of a sweep: what ran (``spec``, to run it again exactly), whether its program
    finished, and how far the robot code's pose was from the truth (None without one)."""

    index: int
    run: str  # the saved run's name
    variation: str  # its label
    env: dict[str, str]
    seed: int
    start: tuple[float, float, float]  # where the robot was put down
    spec: RunSpec
    finished: bool
    error: str | None
    seconds: float | None  # how long the program ran
    end: tuple[float, float, float] | None  # the true pose at the end
    end_estimate: tuple[float, float, float] | None
    mean_in: float | None
    max_in: float | None
    final_in: float | None
    max_deg: float | None
    lost: bool | None = None  # its pose more than 6 in off at some point
    trace: list[float | None]  # the position error every trace_step_s
    wall_s: float
    # how its routine went (results kept before these were measured have neither)
    steps: list[MotionRow] = []
    autonomous: PeriodRow | None = None


class SweepResult(_Message):
    """A sweep's result (``GET /api/results/sweeps/{id}``); live, its trials arrive one by
    one as the job's items."""

    about: ResultAbout
    sweep: Sweep
    variations: list[SweepVariation]
    trace_step_s: float
    workers: int
    wall_time_s: float
    trials: list[SweepTrial]
    summary: list[SweepSummary] = []
    ranking: list[SweepRank] = []  # its variations, best first (none with one variation)
    files: list[str]
