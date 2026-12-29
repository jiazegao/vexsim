"""Long jobs: one's state, and what starts each kind (``StartJob``)."""

from __future__ import annotations

from typing import Annotated, Any, Literal, Union

from pydantic import Field

from vexsim.app.runspec import Cpu
from vexsim.app.sweeps import Sweep
from vexsim.config.robot import NoisePreset, Rules
from vexsim.ui.protocol.base import JobState, Workers, _Message


class JobInfo(_Message):
    """A long task (``GET /api/jobs/{id}?since=n&items_since=k``): its log from line n on,
    its items (parts of its result that came early) from k on, and once it's done, its
    result. Listed jobs (``GET /api/jobs``) carry neither, nor their result."""

    id: str
    kind: str
    title: str
    params: dict[str, Any]
    state: JobState
    log: list[str]
    log_size: int
    progress: tuple[int, int] | None  # done, total
    items: list[dict[str, Any]]
    items_size: int
    result: dict[str, Any] | None
    error: str | None
    created: float
    started: float | None
    finished: float | None


class BuildJob(_Message):
    """``vexsim build``."""

    kind: Literal["build"]
    project: str  # workspace path of a PROS project
    debug: bool = False  # -O0 -g, for a debugger
    workers: Workers | None = None  # parallel compiles (--jobs); None: one per core


class DoctorJob(_Message):
    """``vexsim doctor``: is there a compiler that builds and runs PROS projects?"""

    kind: Literal["doctor"]
    # the g++ to check (--cxx): a name on PATH or its full path; None: the one builds use
    cxx: str | None = None


class MotorCurvesJob(_Message):
    """``vexsim motor-curves``; its result is a ``MotorCurves``."""

    kind: Literal["motor_curves"]
    cartridge: Literal["red", "green", "blue", "5.5w"] = "green"  # "5.5w": the 5.5W motor
    supply_voltage: Annotated[float, Field(ge=6, le=14)] = 12.8
    points: Annotated[int, Field(ge=5, le=401)] = 61


class DriftJob(_Message):
    """``vexsim drift``; its result is a ``Drift``."""

    kind: Literal["drift"]
    robot: str
    left: Annotated[float, Field(ge=-1, le=1)] = 1.0  # fractions of rated speed
    right: Annotated[float, Field(ge=-1, le=1)] = 0.4
    seconds: Annotated[float, Field(gt=0, le=10)] = 1.5
    lateral_mu: Annotated[
        list[Annotated[float, Field(gt=0, le=2)]], Field(min_length=1, max_length=3)
    ] = [0.4, 0.2, 0.1]
    rules: Rules | None = None  # the motor budget the robot is held to (--rules); None: its own


class OdometryJob(_Message):
    """``vexsim odometry``; its result is an ``Odometry``."""

    kind: Literal["odometry"]
    robot: str
    script: Literal["gentle", "aggressive"] = "aggressive"
    noise: NoisePreset | None = None  # None: as configured
    seed: Annotated[int, Field(ge=0)] = 0
    gps_strip: bool = False  # the walls carry the code strip a GPS reads, as in Skills
    rules: Rules | None = None  # the motor budget the robot is held to (--rules); None: its own


class MclStatsJob(_Message):
    """``vexsim mcl-stats``; its result is an ``MclStats``, as the command's --json writes it."""

    kind: Literal["mcl_stats"]
    # MCL logs: the workspace's, or ones a recorded run's code wrote (.vexsim/runs/<id>/sd/...)
    logs: Annotated[list[str], Field(min_length=1)]
    # where the team's map puts the wall stacks' face (in from the middle, the walls at 72): 68.0
    # for logs 99-110; 60 to 72, as the page's field takes it
    stack_face: Annotated[float, Field(ge=60, le=72)] = 67.4
    # against where the robot really was: the run's telemetry (--truth), the workspace's or a
    # recorded run's (.vexsim/runs/<id>/telemetry.csv.gz), for one log; and when the log's clock
    # started on it (--mcl-start-s; None: found as ``GET /api/mclstart`` finds it)
    truth: str | None = None
    mcl_start_s: float | None = None


class CpuLimits(_Message):
    """What a benchmark's or a sweep's settings are held to once their code's time is known."""

    budget: Annotated[float, Field(ge=0, allow_inf_nan=False)] = 60  # % of a Brain (--cpu-budget)
    # as near the best localization (in) counts as good as it (--cpu-epsilon)
    epsilon: Annotated[float, Field(ge=0, allow_inf_nan=False)] = 0.1
    control_ms: Annotated[float, Field(ge=0, allow_inf_nan=False)] = 2  # (--cpu-control-ms)


SeedList = Annotated[list[Annotated[int, Field(ge=0)]], Field(min_length=1)]


class BenchJob(_Message):
    """``vexsim bench``; its result is the id of a ``BenchResult``."""

    kind: Literal["bench"]
    scenario: str
    seeds: Annotated[int, Field(ge=1)] = 20  # (as many as ``benchmarks.check_seeds`` lets it)
    first_seed: Annotated[int, Field(ge=0)] = 0
    # a grid of robots by runs in place of those seeds, or of the scenario's own grid (both, or
    # neither: --robot-seeds, --run-seeds)
    robot_seeds: SeedList | None = None
    run_seeds: SeedList | None = None
    rules: Rules | None = None  # the motor budget its robot is held to (--rules); None: its own
    workers: Workers | None = None  # None: all but one core, or half of them to measure CPU
    localizers: list[str] | None = None  # None: all of the scenario's
    controllers: list[str] | None = None
    worst_cases: bool = True  # re-run each combination's worst trial with full telemetry
    cpu: Cpu | None = None  # its PROS controllers' time measured, or charged (--cpu)
    cpu_limits: CpuLimits | None = None  # None: the command's own


class CalibrateJob(_Message):
    """``vexsim calibrate``; its result is the id of a ``CalibrationResult``."""

    kind: Literal["calibrate"]
    robot: str
    log: str  # a robot log in the workspace
    fit: list[str] | None = None  # parameters to fit; None: the wheel parameters
    compare_only: bool = False  # replay the log as the config has it, fit nothing
    max_iterations: Annotated[int, Field(ge=1, le=100)] = 12
    workers: Workers | None = None


class SweepJob(_Message):
    """A sweep (saved or not); its result is the id of a ``SweepResult``."""

    kind: Literal["sweep"]
    sweep: Sweep
    workers: Workers | None = None
    # its PROS programs' time measured or charged, or neither (--cpu), in place of what a saved
    # run asks (None: as each asks)
    cpu: Cpu | Literal["off"] | None = None
    cpu_limits: CpuLimits | None = None  # None: the command's own


class RouteJob(_Message):
    """A route run headless (``vexsim route run``); its result is a ``RouteRun``."""

    kind: Literal["route"]
    route: str  # its file, in the workspace
    seed: Annotated[int, Field(ge=0)] = 0
    noise: NoisePreset | None = None
    text: str | None = None  # the route as the editor has it, when that isn't saved
    # an FBLib routine of the file `route`, run by its name with the run bar's robot, field
    # and start (x, y, heading)
    routine: str | None = None
    robot: str | None = None
    field: str | None = None
    start: tuple[float, float, float] | None = None


class RouteSeedsJob(_Message):
    """A route (or an FBLib routine: the rest as a ``RouteJob`` has it) run headless over the
    first `seeds` seeds, from 0, side by side; its result is a ``RouteSeeds``."""

    kind: Literal["route_seeds"]
    route: str
    seeds: Annotated[int, Field(ge=1, le=100)] = 5
    noise: NoisePreset | None = None
    text: str | None = None
    routine: str | None = None
    robot: str | None = None
    field: str | None = None
    start: tuple[float, float, float] | None = None
    workers: Workers | None = None


class CalibrationProgramJob(_Message):
    """Plan a calibration session on the field and write its program into a PROS project
    (``vexsim calibration program``); its result is the project's folder."""

    kind: Literal["calibration_program"]
    robot: str
    field: str
    folder: str  # the program's project, in the workspace (made if it isn't there)
    margin: Annotated[float, Field(gt=0, le=24)] = 6.0  # room to keep around each test (in)
    force: bool = False  # write over a src/main.cpp that isn't the program's
    workers: Workers | None = None


class CalibrationPlanJob(_Message):
    """Plan a calibration session on the field, without its program (``vexsim calibration
    plan``): the plan and its maps in the folder's plan/, as the program's would be."""

    kind: Literal["calibration_plan"]
    robot: str
    field: str
    folder: str  # the plan goes in its plan/ (made if it isn't there)
    margin: Annotated[float, Field(gt=0, le=24)] = 6.0  # room to keep around each test (in)
    workers: Workers | None = None


class CalibrationPracticeJob(_Message):
    """A practice session: the simulated student runs the program in vexsim, its logs
    collected into ``session`` (marked as practice)."""

    kind: Literal["calibration_practice"]
    robot: str
    field: str
    program: str  # the program's project, written
    session: str  # the session's folder (made if it isn't there)
    tests: list[str] | None = None  # the menu's tests to run; None: every one
    unlike: bool = True  # the simulated robot as a real one is, not quite as its config says


# A serial port as the PROS CLI names one: COM5 (Windows), /dev/ttyACM0 (Linux), or
# /dev/cu.usbmodem1101 (macOS). Nothing else: it's an argument of the program the app runs.
SerialPort = Annotated[str, Field(pattern=r"^(COM[0-9]{1,3}|/dev/(tty|cu)[A-Za-z0-9._-]{1,64})$")]


class CalibrationUsbJob(_Message):
    """Collect over USB (no card in the brain) until stopped (``DELETE /api/jobs/{id}``):
    each log the program prints, added to the session as it ends."""

    kind: Literal["calibration_usb"]
    session: str  # it listens through `pros terminal` (no other command: a request names none)
    port: SerialPort | None = None  # `pros terminal PORT`; None: the port PROS finds


class CalibrationFitJob(_Message):
    """Fit a calibration session (``vexsim calibrate ROBOT SESSION``): its report, and
    report/report.json for the page (``SessionReport``)."""

    kind: Literal["calibration_fit"]
    robot: str
    session: str
    field: str | None = None  # the field the session ran on (for the distance sweeps)
    workers: Workers | None = None


class CalibrationHardwareJob(_Message):
    """Fit a session's hardware tests (``vexsim calibration hardware ROBOT SESSION``): kept in
    its report/, for the page (``HardwareReport``)."""

    kind: Literal["calibration_hardware"]
    robot: str
    session: str
    field: str | None = None  # the field the distance sweeps ran on
    room_c: Annotated[float, Field(ge=-20, le=60)] | None = None  # as the heat logs ran
    tape: bool = False  # fit the session's taped survey (its tape.yaml)
    profile: str | None = None  # a CPU profile recorded on this computer
    localization_log: str | None = None  # a log of the team's program, on the brain


class CalibrationCheckJob(_Message):
    """The autonomous check (``vexsim calibration check-auton``); its result is the id of an
    ``AutonCheckResult``."""

    kind: Literal["calibration_check"]
    robot: str
    field: str
    program: str  # the PROS project the robot ran
    logs: Annotated[list[str], Field(min_length=1)]  # the real runs' robot logs
    ends: list[str]  # where each ended: two corners' tape marks, one for each log
    routine: str | None = None  # None: the routine the logs are named for
    env: dict[str, str] = {}  # the program's environment (--env), e.g. VEXSIM_TRACKING
    seeds: Annotated[int, Field(ge=1, le=10)] = 3
    max_distance_in: Annotated[float, Field(gt=0)] | None = None  # None: the team's marks
    max_heading_deg: Annotated[float, Field(gt=0)] | None = None
    workers: Workers | None = None


class VscodeJob(_Message):
    """``vexsim vscode [--code EDITOR]``: vexsim's VS Code extension packaged and installed in
    VS Code, or another editor of its kind; its result says where the package is."""

    kind: Literal["vscode"]
    editor: Literal["code", "code-insiders", "cursor", "codium"] = "code"  # its command


StartJob = Annotated[
    Union[  # noqa: UP007 - a named union, for the TypeScript generator
        BuildJob, DoctorJob, MotorCurvesJob, DriftJob, OdometryJob, MclStatsJob, BenchJob,
        CalibrateJob, SweepJob, RouteJob, RouteSeedsJob, CalibrationProgramJob,
        CalibrationPracticeJob, CalibrationUsbJob, CalibrationFitJob, CalibrationCheckJob,
        CalibrationPlanJob, CalibrationHardwareJob, VscodeJob,
    ],
    Field(discriminator="kind"),
]  # fmt: skip
