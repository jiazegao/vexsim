"""What the long jobs find: motor curves, drift, odometry, benchmarks (and two compared),
sweeps."""

from __future__ import annotations

from typing import Any, Literal

from pydantic import model_validator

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
    """One roller friction's arc: the paths every 10 ms, to 0.01 in as ``vexsim drift --csv``
    writes them; where the robot ends and how far off odometry is then, to 0.1 in as the
    command prints them."""

    lateral_mu: float
    true: list[tuple[float, float]]
    odometry: list[tuple[float, float]]
    end_in: tuple[float, float]
    final_error_in: float


class Drift(_Message):
    """An arc at fixed side speeds, for each roller friction: the true path against what
    drive-encoder odometry believes."""

    left: float
    right: float
    seconds: float
    runs: list[DriftRun]


class OdometryEstimate(_Message):
    """A localizer's estimate and its errors; the final and worst errors to 0.01, as ``vexsim
    odometry`` prints them."""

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
    note: str | None = None  # the robot's GPS couldn't work, and why
    time_s: list[float]
    truth: list[tuple[float, float, float]]
    estimates: list[OdometryEstimate]


# What MCL logs say of the distance sensors and the filter (``vexsim.mclstats``), as ``vexsim
# mcl-stats --json`` writes it: None where the logs don't have it (logs before 11/29 have no
# confidence, sizes or filter stats).


class MclSensorStats(_Message):
    """The sensors: what nothing reads as, confidence close up, sizes, repeats, the period."""

    nothing_pct: float | None  # of the readings, nothing (9999 mm)
    nothing_confidence_0_pct: float | None  # of those, with confidence 0
    nothing_size_minus1_pct: float | None  # with size -1
    nothing_velocity_0_pct: float | None  # with velocity 0
    close_confidence_10_pct: float | None  # of the readings 20-200 mm, with confidence 10
    close_confidence_63_pct: float | None  # with confidence 63
    in_range_size_minus1_pct: float | None  # of the readings in range, with size -1
    max_mm: float | None  # the longest reading
    beyond_2000mm_pct: float | None  # of the readings, over 2000 mm
    repeats_while_moving_pct: float | None  # the reading before, again, while the robot moved
    repeats_while_changing_pct: float | None  # again, while what the sensor saw changed
    sample_period_ms: float | None  # the sensors' sample period those repeats imply


class MclLag(_Message):
    median: float | None  # the estimate's lag behind odometry (ms)
    windows: int  # of 0.3 s the robot drove in, each measured


class MclCompute(_Message):
    median: float | None  # each update's compute time (ms)
    max: float | None


class MclPeriod(_Message):
    median: float | None  # between updates (ms)
    p90: float | None
    max: float | None


class MclFilterStats(_Message):
    """The filter: readings used, used readings off the map, lag, jitter, the particles."""

    used_per_update: float | None  # readings MCL used, each update
    used_off_map_pct: float | None  # of those, more than 3 in from what the team's map says
    used_wall_short_pct: float | None  # of the used readings of a wall, over 3 in short of it
    used_wall_long_pct: float | None  # over 3 in past it
    lag_ms: MclLag
    jitter_rms_in: float | None  # how far MCL moved its estimate beyond odometry (RMS)
    jumps_over_1in_pct: float | None  # of the updates, by more than an inch
    ess_median: float | None  # the particles' effective sample size
    particles: int | None
    resamples_per_s: float | None
    collapses: int | None
    compute_ms: MclCompute
    period_ms: MclPeriod


class MclConfidenceRow(_Message):
    """Readings over 200 mm with a confidence in a row's range (a parked robot's once), off the
    map: section 4.7 of the MCL review."""

    readings: int
    median_in: float | None  # how far off the map (in): + long, - short
    within_1in_pct: float | None
    within_2in_pct: float | None
    over_3in_pct: float | None


class MclDelay(_Message):
    """How far a sensor's readings trail the tracking wheel: the median of its runs' best
    delays, and that median's standard error (from 3 runs on)."""

    ms: float | None
    error_ms: float | None
    runs: int


class MclPooled(_Message):
    formats: list[int]  # the sensor lines' widths seen: 4, 5 or 8 numbers
    updates: int
    seconds: float
    readings: int
    sensor: MclSensorStats
    filter: MclFilterStats
    # by confidence: 63, 63 bare wall, 40-62, 20-39, under 20
    confidence: dict[str, MclConfidenceRow]
    # by sensor (front, back, ... for the six-bar's six; sensor 0, 1, ... else), and all but
    # the left and right together
    delay: dict[str, MclDelay]


class MclLogStats(_Message):
    """One log's few numbers."""

    log: str  # its file's name
    updates: int
    used_per_update: float | None
    used_off_map_pct: float | None
    lag_ms: float | None


class MclTruth(_Message):
    """One simulated log's used readings against the team's map (``--truth``): how many are more
    than 3 in off it, cast from the poses in the log, and from where the robot really was."""

    start_s: float  # when its clock started on the telemetry's: as given, or found from the two
    updates: int
    counted: int  # the readings counted: a parked robot's once
    used_per_update: float | None
    off_pct: float | None
    truth_off_pct: float | None


class MclStats(_Message):
    """MCL logs scored with the MCL review's numbers (``vexsim mcl-stats --json``): pooled over
    every log, and each log's few; and one log's against the truth, where that was asked."""

    logs: int
    pooled: MclPooled
    each: list[MclLogStats]
    truth: MclTruth | None = None


class MclStart(_Message):
    """When an MCL log's clock started on its run's telemetry (``GET /api/mclstart``), found by
    lining up the pose the robot's code had in each (``vexsim.mcltruth``); or why it can't be."""

    log: str
    truth: str
    start_s: float | None
    apart_in: float | None  # how far apart the two poses still are then, on average
    why: str | None = None


class ResultAbout(_Message):
    """A saved result of a benchmark, a sweep or a calibration (``GET /api/results/{kind}``)."""

    id: str
    kind: ResultKind
    title: str
    created: float
    summary: str
    kept: bool = False  # kept from pruning: it stays, however many results come after it


class ResultUpdate(_Message):
    """A saved result kept from pruning, or not (``PATCH /api/results/{kind}/{id}``)."""

    kept: bool


class ScenarioController(_Message):
    name: str
    kind: str
    project: str | None  # as the scenario names it
    program: str | None = None  # the same folder, by its workspace path
    native: bool = False  # robot code (a PROS project) that localizes itself: one combination
    options: dict[str, Any] = {}  # as the scenario gives them (an FBLib project's gains, say)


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
    sensor_preset: str | None = None  # the noise, or what the robot's own sensors have
    disturbances: list[str]
    # the motor rules its robot is held to (the ones asked for, ``rules=``, or else its own, which
    # are the scenario's or the robot's), and the robot's motors in watts, all told and the drive's
    rules: str | None = None
    own_rules: str | None = None
    total_w: float | None = None
    drive_w: float | None = None
    check_awp: bool | None = None  # its trials are watched to 15 s, and checked there
    randomized: list[str]  # what each seed changes
    robot_seeds: list[int] | None = None
    run_seeds: list[int] | None = None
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
    timeouts: int  # the time limit cut them off
    gave_up: int = 0  # they ended without arriving, by the controller's own account
    crashed: int = 0  # they stopped with an error (their rows say which), with no numbers
    stats: dict[str, Stats | None]  # by metric key; None when no trial has a value
    # how its trials ended (results kept before these were measured have none)
    awp_checked: int = 0
    awp_perimeter_clear: int = 0
    line_checked: int = 0
    line_crossed: int = 0
    toggle_contact: int = 0
    loader_contact: int = 0
    moving: int = 0  # reported done while the robot still moved
    lost: int = 0  # the estimate more than 6 in off at some point
    touching: int = 0  # ended touching a wall
    reported: dict[str, int] = {}  # the robot code's own words for how its motion ended


class WorstCase(_Message):
    localizer: str
    controller: str
    seed: int
    file: str  # its telemetry log, in the result's folder


class CpuPoint(_Message):
    run: str
    setting: str
    utilization_pct: float | None  # None: no trial of it gave a result
    p95_in: float | None
    control_ms: float | None
    brain_ms: float | None
    within_budget: bool
    trials: int  # those that gave a result
    asked: int = 0  # of these many seeds; fewer: it isn't compared with the others
    complete: bool = True  # (results kept before these were counted have neither)
    uncosted: list[str] = []  # its tasks that the costs charged have nothing for: in no budget
    front: bool
    cheapest_near_best: bool
    best_in_budget: bool
    # the same at the least and the most the costs may be (results from before have neither)
    utilization_low_pct: float | None = None
    utilization_high_pct: float | None = None
    control_low_ms: float | None = None
    control_high_ms: float | None = None
    brain_low_ms: float | None = None
    brain_high_ms: float | None = None
    within_budget_low: bool = False
    within_budget_high: bool = False
    best_in_budget_low: bool = False
    best_in_budget_high: bool = False


class CpuFront(_Message):
    mode: str | None = None  # charge: its trials ran with a recording's costs (results from
    # before have none)
    source: str
    factor: float | None = None  # how many times slower than the PC a Brain is taken to be,
    band: list[float] | None = None  # and the least and the most it may be
    changed: list[str] = []  # a replay: what isn't as it was when its costs were recorded
    points: list[CpuPoint]
    advice: str
    budget: float
    epsilon: float
    control_ms: float
    # a sweep's saved runs whose time was counted in another way than its first's (charged, or at
    # another factor): what each way came to
    others: list[CpuFront] = []


class BenchResult(_Message):
    """A benchmark's result (``GET /api/results/bench/{id}``). ``rows`` are the trials, as
    trials.csv has them."""

    cpu: CpuFront | None = None
    no_cpu: str = ""  # why there's none, of one that asked for it
    about: ResultAbout
    scenario: ScenarioInfo
    first_seed: int
    seeds: int
    workers: int
    wall_time_s: float
    metrics: list[Metric]
    combos: list[Combination]
    summary: list[BenchSummary]
    robot_spread: list[dict[str, str | int | float | None]] = []
    rows: list[dict[str, Any]]
    worst: list[WorstCase]
    rerun_notes: list[str] = []  # the worst trials that didn't run again, to watch, and why
    report: str | None  # report.html, when matplotlib is there to draw its charts
    files: list[str]
    command: str  # the vexsim bench command that runs the same benchmark
    # How its trials ran, as bench.json says (results kept before it said have none of it): the
    # motor rules, and the robot's motors in watts; its sensors' noise; whether each was watched to
    # 15 s and checked there; the grid they are, if they're one; and each controller's options,
    # the defaults it left out among them
    rules: str | None = None
    total_w: float | None = None
    drive_w: float | None = None
    sensor_preset: str | None = None
    check_awp: bool | None = None
    robot_seeds: list[int] | None = None
    run_seeds: list[int] | None = None
    controller_settings: list[dict[str, Any]] = []
    # what they assumed of what nobody has measured on a robot (motor.zero_voltage,
    # motor.hold_target), and the motors' surroundings
    assumes: dict[str, str] = {}
    # what was said of the scenario before its first trial (a GPS with no code strip to read, a
    # layout that comes apart), as ``vexsim bench`` prints it
    notes: list[str] = []
    # a scenario that assumes both voltage caps: its controllers' order under each, and whether
    # it hangs on the cap (empty: it assumes one)
    cap_ranking: str = ""
    ambient_c: float | None = None
    # the workspace folder it was read from (a benchmark run at a terminal, ``vexsim bench
    # --out``: ``about.id`` is the same); None: a result the app keeps
    folder: str | None = None


class ResultReplayRequest(_Message):
    file: str  # a telemetry log in the result's folder (a benchmark's worst case)


class BenchReplayRequest(_Message):
    """A worst case of a benchmark run at a terminal, to watch (``POST /api/bench/replay``)."""

    folder: str  # the benchmark's folder, in the workspace
    file: str  # its telemetry log there (``WorstCase.file``)


class BenchFolder(_Message):
    """A folder of the workspace's that holds a benchmark run at a terminal (``vexsim bench
    --out``: its trials.csv and bench.json), to open and compare (``GET /api/bench/folders``)."""

    path: str
    title: str  # its scenario's name
    created: float  # when its trials were written
    summary: str


class BenchSource(_Message):
    """A benchmark to compare: a result the app keeps (``result``: its id), or a folder of the
    workspace's that holds one (``folder``)."""

    result: str | None = None
    folder: str | None = None

    @model_validator(mode="after")
    def _one(self) -> BenchSource:
        if (self.result is None) == (self.folder is None):
            raise ValueError("name a result or a folder")
        return self


class BenchCompareRequest(_Message):
    """``vexsim bench compare`` (``POST /api/bench/compare``): B's trials against A's, paired by
    seed. With no ``b``, two combinations of A's benchmark. A combination is "localizer /
    controller", or a name only one has; with neither named, each one the two share."""

    a: BenchSource
    b: BenchSource | None = None
    a_combination: str | None = None
    b_combination: str | None = None
    trades_time: bool = False  # B trades completion time for accuracy: its time isn't judged


class ComparedMetric(_Message):
    """A metric, B against A, over the seeds both have a number for (NaN: null)."""

    metric: str
    label: str
    unit: str
    n: int
    mean_a: float | None
    mean_b: float | None
    diff: float | None  # the pairs' mean difference, B - A
    low: float | None  # its 95% interval
    high: float | None
    p95_a: float | None
    p95_b: float | None
    p95_change: float | None


class ComparedSuccess(_Message):
    """Success, B against A, over the paired seeds: each side's rate with its Wilson 95%
    interval, and the seeds B gained and lost, with McNemar's exact p."""

    n: int
    a: int
    b: int
    gained: int
    lost: int
    rate_a: float | None
    rate_b: float | None
    interval_a: tuple[float | None, float | None]
    interval_b: tuple[float | None, float | None]
    mcnemar_p: float


class ComparedTimeouts(_Message):
    """How many trials timed out (or crashed) on each side."""

    a: int
    b: int
    new: int  # B's on seeds A's didn't


class ComparedGrid(_Message):
    """A grid's trials: they share robots and runs, and the intervals and p allow for both."""

    robots: int
    runs: int


class CompareRule(_Message):
    name: str
    holds: bool
    detail: str


class ComparedAssumptions(_Message):
    a: dict[str, str]
    b: dict[str, str]


class ComparedDifference(_Message):
    """Something the two sides ran under that isn't the same: the robot, its rules, the noise."""

    what: str
    a: str
    b: str


class BenchComparison(_Message):
    """Two combinations compared (``vexsim.bench.compare.Comparison.as_dict``, what ``vexsim
    bench compare --json`` writes): each metric, success and timeouts, each rule B must keep
    to, and the verdict."""

    a: str  # what each side is: its combination, and its benchmark's folder
    b: str
    seeds: list[int]  # the paired ones
    only_a: list[int]  # seeds one side has and the other doesn't (left out)
    only_b: list[int]
    grid: ComparedGrid | None  # None: a list of seeds, each with a robot and a run of its own
    metrics: list[ComparedMetric]
    success: ComparedSuccess
    timeouts: ComparedTimeouts
    crashes: ComparedTimeouts  # trials that stopped with an error
    rules: list[CompareRule]
    trades_time: bool
    assumes: ComparedAssumptions
    differs: list[ComparedDifference]
    unrecorded: list[str]  # what an older benchmark doesn't say, so couldn't be checked
    verdict: Literal["regression", "improvement", "no regression"]
    improved: list[str]  # an improvement: in "final error", "control error" or both


class SweepsFile(_Message):
    """The workspace's sweeps (``.vexsim/sweeps.yaml``); ``error`` if that file can't be
    read."""

    file: str
    sweeps: list[Sweep]
    error: str | None = None


class SaveSweeps(_Message):
    sweeps: list[Sweep]


class RenamedInSweep(_Message):
    """A saved sweep that varies FBLIB_AUTON over a name a routine no longer has: each such value,
    and what to write there."""

    name: str  # the sweep's
    values: dict[str, str]


class RenameInSweeps(_Message):
    """A renamed routine's new name into the saved sweeps that have the old one (``PATCH
    /api/sweeps``), as ``RenameInRuns`` has it for the saved runs."""

    sweeps: list[RenamedInSweep]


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


class RouteMotionResult(_Message):
    """What one of vexsim's own motions said of itself as it ended (its ``Result``)."""

    status: str
    error_in: float  # how far its own odometry left it from its target
    exit_speed_in_s: float
    duration_ms: int
    max_lag_in: float  # how far it fell behind its plan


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
    # a route's step that's one of vexsim's own motions: its own account of how it went
    motion_result: RouteMotionResult | None = None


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
    awp_perimeter_gap_in: float | None = None  # the same 15 s into autonomous; None: not seen
    awp_perimeter_clear: bool | None = None
    line_crossed: bool | None = None  # of the autonomous line; None: the field has no divider
    contacts: list[str] = []  # the field elements it touched, by name
    toggle_contact: bool = False
    loader_contact: bool = False


class CpuTask(_Message):
    id: int
    name: str
    priority: int
    approximate: bool
    missing_cost: bool = False
    slices: int
    period_ms: float | None
    period_p95_ms: float | None
    calls_per_s: float
    mean_ms: float
    p95_ms: float
    max_ms: float
    utilization_pct: float
    brain_mean_ms: float
    brain_low_ms: float
    brain_high_ms: float
    brain_p95_ms: float
    brain_pct: float
    work_ms: float | None = None  # what it does each time round its loop (p95, on the Brain)
    alive_s: list[float] | None = None  # from when to when it was there
    response_ms: float | None = None
    response_low_ms: float | None = None  # at the ends of the profile's band
    response_high_ms: float | None = None
    reading_age_ms: float | None = None
    overrun: bool = False


class CpuSource(_Message):
    """What a run's CPU costs are the costs of."""

    program: str
    build: str  # changes with the program's code
    robot: str
    mode: str | None = None
    settings: dict[str, str] = {}  # what the run told the program


class CpuCosts(_Message):
    """A recorded task's costs: how many waits its loop has, and each slice's microseconds on a
    Brain, then for some of its PROS calls which one it was and how many were gone by then."""

    name: str
    loop: int
    slices: list[list[int]]


class CpuProfile(_Message):
    mode: str
    source: str
    factor: float
    band: list[float]
    ratios: dict[str, float]
    host_kernels_us: dict[str, float]
    duration_s: float
    tasks: list[CpuTask]
    total_pct: float
    total_low_pct: float | None = None  # (none of the rest in runs recorded before them)
    total_high_pct: float | None = None
    made_from: CpuSource | None = None
    changed: list[str] = []  # a replay: what isn't as it was when its costs were recorded
    costs: list[CpuCosts] | None = None
    costs_us: dict[str, list[int]] | None = None  # as runs recorded before `costs` have them


class RunMotions(_Message):
    """How a run's routine went (``vexsim.app.frames.routine_of``): each step, against where
    the robot really was, and each competition period."""

    steps: list[MotionRow]
    periods: list[PeriodRow]
    cpu: CpuProfile | None = None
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


class RouteSeed(_Message):
    """How a route went with one seed (``RouteSeeds``)."""

    seed: int
    error: str | None  # why it couldn't run, or stopped
    finished: bool  # every step ended
    ended_s: float | None  # when the last step that ended did, into the autonomous period
    steps: list[MotionRow]


class RouteSeeds(_Message):
    """A route tried over several seeds (``vexsim.app.sweeps.try_seeds``): how each went, what
    its steps came to over them, and when the seeds that finished ended, against the autonomous
    period."""

    seeds: list[RouteSeed]
    steps: list[StepSummary]
    ended_s: Spread | None
    period_s: float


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
    awp_checked: int = 0
    awp_perimeter_clear: int = 0
    line_checked: int = 0
    line_crossed: int = 0
    toggle_contact: int = 0
    loader_contact: int = 0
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
    best first by how far the code's pose was from the truth, then those that aren't ranked."""

    variation: str
    runs: int
    trials: int
    failed: int
    estimated: int  # trials whose code reported a pose
    lost: int  # of those, the ones more than 6 in off at some point
    # trials another variation has a pose for and this one doesn't: with any, it isn't ranked (0
    # in a result from before they were counted)
    missed: int = 0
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

    cpu: CpuFront | None = None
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
