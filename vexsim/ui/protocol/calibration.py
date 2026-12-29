"""Calibrating to a real robot: the quick fit and its routine, a session (its program, runs,
fit and report), and the autonomous check."""

from __future__ import annotations

from typing import Annotated, Literal

from pydantic import Field

from vexsim.ui.protocol.base import _Message
from vexsim.ui.protocol.configs import ConfigCheck
from vexsim.ui.protocol.results import ResultAbout


class FitParameter(_Message):
    name: str
    value: float  # the robot's now: its override, or the default
    overridden: bool


class CalibrationSetup(_Message):
    """What a fit adjusts unless told otherwise (``GET /api/calibrate/parameters?robot=``), and
    every other parameter it can adjust (``--fit``)."""

    robot: str
    parameters: list[FitParameter]
    others: list[FitParameter]


class RoutineRequest(_Message):
    robot: str
    project: str  # a PROS project in the workspace
    write: bool = False  # False: only say what it would do


class RoutineFile(_Message):
    path: str
    state: Literal["new", "same", "different"]  # as written for this robot, or otherwise


class RoutineStep(_Message):
    name: str
    start_s: float
    seconds: float


class RoutinePlan(_Message):
    """The calibration routine in a PROS project (``POST /api/calibrate/routine``)."""

    project: str
    files: list[RoutineFile]
    seconds: float
    steps: list[RoutineStep]


class LogFacts(_Message):
    rows: int
    seconds: float
    found: str  # e.g. "4 motors, 2 rotation sensors, 1 IMU"
    skipped_lines: int
    ignored_motors: list[int]  # logged motors that aren't in the drivetrain


class FittedParameter(_Message):
    name: str
    before: float
    after: float
    uncertainty: float  # one standard deviation, as a fraction of the value


class DirectParameter(_Message):
    name: str
    before: float | None
    after: float  # read off the log (the battery's resistance)


class RmsGroup(_Message):
    group: str
    unit: str
    before: float | None
    after: float


class PanelSeries(_Message):
    name: str  # "robot log", "simulated, before the fit" or "simulated"
    values: list[float | None]


class CalibrationPanel(_Message):
    title: str
    unit: str
    time_s: list[float]
    series: list[PanelSeries]


class FittedDrive(_Message):
    """The model of the drive fitted to a robot's log (``vexsim.calibration.feedforward``):
    what a route's arcs and smooth paths drive with on that robot, as its drive: section."""

    kS: float  # V
    kV: float  # V per in/s
    kA: float  # V per in/s^2
    kT: float  # V, against the scrub in a turn
    kP: float  # V per in/s the wheels are behind
    max_velocity: float  # in/s: the limits that follow
    max_accel: float  # in/s^2
    max_lateral_accel: float  # in/s^2
    top_speed: float  # in/s
    samples: int
    r2: float
    turned: bool  # whether the log turned the robot: kT is 0 if it didn't
    velocity_rmse: float | None = None
    standard_errors: dict[str, float] = {}
    arc_accel: float | None = None  # in/s^2: how hard a session's arc turned it, sliding
    section: str  # the route's drive: line
    # and an FBLib project's: what its ChassisConfig takes, in C++ (none in an older result)
    cpp: str | None = None
    cpp_note: str | None = None  # what of that is the config's: the log says nothing of it


class CalibrationResult(_Message):
    """A calibration's result (``GET /api/results/calibrations/{id}``)."""

    about: ResultAbout
    robot: str
    log: str
    log_facts: LogFacts
    compare_only: bool
    parameters: list[FittedParameter]
    direct: list[DirectParameter]
    rms: list[RmsGroup]
    overrides: dict[str, float]  # every fitted value, for the robot config
    replays: int
    panels: list[CalibrationPanel]
    files: list[str]
    drive: FittedDrive | None = None  # for vexsim's own motions, if it's a two-sided drive


class ProgramTest(_Message):
    """One of the session's tests, as the program's menu numbers it."""

    number: int
    key: str
    title: str
    kind: Literal["on_hand", "drive", "push", "spin"]  # on_hand: on its side, or by hand
    runs: int  # runs it takes
    place: list[str]  # how to put the robot on its spot, from two walls
    clearance_in: float | None  # the least room around it
    map: str | None  # its map, in the workspace
    scale: float | None  # a driving test slowed for room


class MissingTest(_Message):
    """A test with no spot on the field, left out."""

    key: str
    title: str
    why: str = ""  # why it has none, in a sentence ("": a plan from before it said)
    blocked_by: list[str]
    without: str = ""  # what the session lacks without it, in a sentence ("": nothing it needs)


class ProgramPlan(_Message):
    robot: str
    field: str
    margin_in: float
    tests: list[ProgramTest]
    optional: list[ProgramTest] = []  # the hardware tests that need a spot (the stop comparison)
    missing: list[MissingTest]
    optional_missing: list[MissingTest] = []  # and of the optional ones


class CalibrationProgram(_Message):
    """A calibration program's folder (``GET /api/calibration/program``): whether the program
    and a PROS project are there, and the plan it was written with."""

    folder: str
    exists: bool
    pros_project: bool  # pros c n made it a project: it builds and uploads to the robot
    written: bool  # its src/main.cpp is the calibration program
    again: str | None  # why to write it again before a session: an older vexsim's, say
    other_main: bool  # its src/main.cpp is another program's (written over only when asked)
    other_code: list[str]  # another program's code beside it (src/autons.cpp): never written over
    plan: ProgramPlan | None
    plan_files: list[str]  # the plan's plan.txt and plan.yaml, in the workspace


class SessionRun(_Message):
    """One of a session's runs: its log, what collecting made of it, and what it measured."""

    file: str
    test: str
    run: int
    name: str
    started_ms: int
    ended: str
    quality: str  # "good", or what's wrong with it
    use: bool  # whether the fit uses it
    warnings: list[str]
    result: str  # what it measured, in a line (as the brain's screen said it)
    plays: bool  # it has a path to play on the field (it starts on a spot of the plan's)
    quick_fit: bool  # the code drove it on the floor: a quick fit can replay it


class SessionTest(_Message):
    """A test the session has runs of, as the program's menu names it, whatever plan is there."""

    key: str
    title: str
    runs: int  # runs it takes (0: as often as they're wanted)
    optional: bool  # one of the menu's last: only the hardware tests' fit takes it


class SessionValue(_Message):
    """A value a step of the fit found."""

    key: str
    before: float | None
    after: float | None
    uncertainty: float | None  # one standard deviation; None: the logs can't tell
    tolerance: float | None
    pinned: bool  # known within its tolerance
    note: str
    why_not: str  # why it isn't written ("": it is)


class SessionRms(_Message):
    group: str
    unit: str
    before: float | None
    after: float | None


class SessionStep(_Message):
    name: str
    runs: list[str]
    skipped: str  # why it didn't run ("": it did)
    values: list[SessionValue]
    rms: list[SessionRms]
    notes: list[str]
    warnings: list[str]


class HeldOutGroup(_Message):
    group: str
    unit: str
    rms: float | None  # simulated against logged
    noise: float | None  # what the sensors' noise alone leaves


class HeldOutRun(_Message):
    """The driving run the fit left out, replayed with what it found."""

    run: str
    matches: bool  # within the sensors' noise
    groups: list[HeldOutGroup]


class SessionChange(_Message):
    """One change the fit writes into the robot's config."""

    location: str  # overrides["motor.voltage_cap"], drivetrain.wheels[0].diameter_in, ...
    value: float | list[float]
    key: str  # the value's name in the report


class SessionPlot(_Message):
    title: str
    file: str  # in the session's report/


class SessionReport(_Message):
    """A session's fit (its report/report.json)."""

    robot: str
    robot_file: str  # the robot config it was fitted to
    config_digest: str  # that config's text, as it was: Apply refuses a changed one
    fitted: str  # the date
    session: str
    steps: list[SessionStep]
    held_out: HeldOutRun | None
    drive: str | None  # the drive model, in words
    drive_section: str | None  # the line a route's drive: section takes
    drive_cpp: str | None = None  # and what an FBLib project's ChassisConfig does, in C++
    drive_cpp_note: str | None = None  # what of that is the config's: the logs don't tell it
    changes: list[SessionChange]  # what Apply writes
    warnings: list[str]
    plots: list[SessionPlot]


class CalibrationSessionState(_Message):
    """A calibration session (``GET /api/calibration/session``): its runs and its latest fit."""

    path: str
    name: str
    exists: bool  # it has a session.yaml
    robot: str | None  # the robot's name, as its logs give it
    field: str | None
    practice: bool  # its runs are the simulated student's
    runs: list[SessionRun]
    refused: str | None  # why a fit would refuse its logs, by the robot picked: an old program's
    tests: list[SessionTest]  # those its runs are of, the optional ones last
    report: SessionReport | None


class SessionCollectRequest(_Message):
    session: str
    folder: str | None = None  # a folder of logs (anywhere on this computer); None: the card
    again: bool = False  # the logs that a session beside it has too


class HeldLogs(_Message):
    """Logs that another session has already, left out of the one they were collected for."""

    session: str
    logs: int


class SessionCollected(_Message):
    card: str  # where the logs came from
    added: int  # new runs
    messages: list[str]  # what collecting said of each log
    elsewhere: list[HeldLogs]  # an earlier session's, still on the card
    state: CalibrationSessionState


class CardLog(_Message):
    name: str  # vexsim_0001_left_40.csv
    detail: str  # what it is ("robot log: Left 40", "calibration log: push, run 2")
    size: int  # bytes
    modified: float  # when it was written (s since 1970)


class CardLogs(_Message):
    """The brain's SD card in this computer, and vexsim's logs on it
    (``GET /api/calibration/card``)."""

    card: str | None  # where it is (E:\, /Volumes/NO NAME); None: none with vexsim's logs found
    logs: list[CardLog]


class CardImportRequest(_Message):
    names: Annotated[list[str], Field(min_length=1)]  # logs on the card, by name
    folder: str  # where they go, in the workspace (made if it isn't there)


class CardImported(_Message):
    """The card's logs copied into the workspace (``POST /api/calibration/card``)."""

    card: str
    copied: list[str]  # each, as the workspace names it
    there: list[str]  # those in the folder already, the same


class SessionUseRequest(_Message):
    session: str
    file: str
    use: bool


class TapeSpot(_Message):
    """Where the robot was parked for a Tape survey log, from the field's center (in, and
    degrees counterclockwise from +x). None: not measured, or not a number in the file."""

    log: str  # its file, in the session's runs/
    x: float | None
    y: float | None
    heading: float | None
    hold_out: bool = False  # it only checks the fit


Spans = Annotated[list[float | None], Field(min_length=3, max_length=3)]


class TapeSurvey(_Message):
    """The taped field, as the session's tape.yaml has it (docs/hardware.md)."""

    x_in: Spans  # inside, wall to wall along x: at both ends and in the middle
    y_in: Spans
    spots: list[TapeSpot]


class SaveTapeSurvey(_Message):
    session: str
    survey: TapeSurvey


class TapeLog(_Message):
    file: str
    run: int


class HardwareFile(_Message):
    """A file of the workspace the brain's speed (T9) is told by."""

    path: str
    detail: str


HardwareNumber = float | str


class HardwareValue(_Message):
    """A value the hardware tests found."""

    key: str  # motor.command_latency_ms, or a sensor's: scale_error_cw
    port: int | None  # the sensor's (None: the robot's overrides)
    location: str | None  # where Apply writes it
    before: HardwareNumber | None  # the config's
    after: HardwareNumber
    why_not: str  # why Apply doesn't write it: the same, or the survey's is ("": it does)


class HardwareTest(_Message):
    """One of the hardware tests, T1 to T10 (docs/hardware.md)."""

    test: str
    found: bool
    values: list[HardwareValue]
    note: str  # why it found nothing, or what it couldn't settle


class HeatFit(_Message):
    """How the heat logs fitted: one factor on the heat model's four constants."""

    factor: float
    sd: float | None  # how well it's known (one standard deviation)
    room_c: float | None
    starts_c: list[float]  # where in its sensor's step each log's motor began
    rms_c: float | None  # what's left between the logs and the model


class ImuTurns(_Message):
    """How far off an IMU read by hand's ten turns, as a fraction, each way."""

    port: int
    condition: str  # cold, warm
    cw: float | None
    ccw: float | None


class BrainSpeed(_Message):
    factor: float  # how many times slower than this computer the brain is
    band: list[float]  # its least and most, by kernel
    ratios: dict[str, float]  # each kernel's
    predicted_us: float | None  # a localization update on the brain, by the factor
    measured_us: float | None  # ...and as the team's program timed it
    ratio: float | None  # the measured update against this computer's


class SurveyedSensor(_Message):
    port: int
    scale: float
    offset_in: float
    spots: int
    max_residual_mm: float
    holdout_max_mm: float | None  # at the places held out (None: none it could see)


class SurveyFit(_Message):
    size_in: list[float]
    before_in: list[float] | None  # the field config's
    spread_in: list[float]  # how much each way's three spans vary
    sensors: list[SurveyedSensor]
    missing_ports: list[int]  # sensors it couldn't tell


class HardwareChange(_Message):
    location: str
    value: HardwareNumber


class HardwareReport(_Message):
    """What a session's hardware tests found (its report/hardware_report.json)."""

    robot: str
    robot_file: str  # the config they were fitted to
    field_file: str | None
    config_digest: str  # the configs' text, as it was: Apply refuses a changed one
    field_digest: str | None
    fitted: str  # the date
    room_c: float | None
    profile: str | None
    localization_log: str | None
    tests: list[HardwareTest]
    heat: HeatFit | None
    imu: list[ImuTurns]
    brain: BrainSpeed | None
    survey: SurveyFit | None
    changes: list[HardwareChange]  # what Apply writes into the robot's config
    field_size: list[float] | None  # ...and into the field's (None: it says so already)


class HardwareState(_Message):
    """A session's hardware tests (``GET /api/calibration/hardware``)."""

    session: str
    practice: bool
    refused: str  # why they can't be fitted ("": they can)
    heat_logs: int
    tape_logs: list[TapeLog]  # the runs the survey places
    tape_unused: list[str]  # those left out of its fits: a place the survey has for one is too
    survey: TapeSurvey | None  # its tape.yaml, as far as it reads
    survey_problem: str  # what's wrong with it ("": nothing)
    report: HardwareReport | None
    profiles: list[HardwareFile]  # the workspace's CPU profiles
    localization_logs: list[HardwareFile]  # and its logs of the team's program that time it


class SessionApplyRequest(_Message):
    session: str
    text: str  # the config's text, as its editor has it
    # whose changes: the session's fit's, or the hardware tests', into the robot's config; or
    # the size the taped survey measured, into the field's
    fit: Literal["session", "hardware", "field_size"] = "session"


class SessionApplied(_Message):
    text: str  # with the session's changes written in, its comments kept
    check: ConfigCheck
    changes: int


class PassMarks(_Message):
    """The autonomous check's pass marks: the team's (.vexsim/calibration.yaml), or vexsim's."""

    max_distance_in: float
    max_heading_deg: float
    source: str
    file: str | None
    warnings: list[str]


class SavePassMarks(_Message):
    max_distance_in: Annotated[float, Field(gt=0)]
    max_heading_deg: Annotated[float, Field(gt=0)]


class LoggerRequest(_Message):
    project: str  # a PROS project in the workspace


class WrittenFile(_Message):
    path: str
    state: Literal["new", "updated", "same"]


class ProjectLogger(_Message):
    """vexsim's logger in a PROS project (``GET /api/logger?project=``; ``POST /api/logger``
    adds it, as ``vexsim logger add`` does)."""

    project: str
    files: list[RoutineFile]  # its two files: new, the same as vexsim's, or different
    starts: bool  # the project's src/ calls vexsim_log::start
    lemlib: bool
    main_cpp: str  # what to add to src/main.cpp (with LemLib's pose, for a LemLib project)
    wrote: list[WrittenFile]  # what adding it wrote (none, before)


class EndRequest(_Message):
    """Where two corners' tape marks put the robot (``parse_end``'s words)."""

    robot: str
    field: str
    text: str


class EndFound(_Message):
    x: float
    y: float
    heading: float
    misfit_in: float  # the marks' spacing against the corners'
    corners: list[str]
    warning: str | None


class CheckMarks(_Message):
    max_distance_in: float
    max_heading_deg: float
    source: str


class CheckRun(_Message):
    """A real run, against the simulated ones."""

    log: str
    end: str | None  # its tape marks
    measured: tuple[float, float, float] | None  # where it ended: x, y, heading
    end_off: tuple[float, float] | None  # from the simulated runs' end: in, degrees
    run_rms_in: float | None  # its code's pose against theirs, through the run
    parted_s: float | None  # when it first parted from them by more than the mark


class CheckSim(_Message):
    seed: int
    end: tuple[float, float, float]


class AutonCheckResult(_Message):
    """An autonomous check (``GET /api/results/checks/{id}``)."""

    about: ResultAbout
    routine: str
    env: dict[str, str] = {}  # the program's environment (none in a check from before 27.4)
    robot: str | None
    field: str | None
    program: str | None
    start: tuple[float, float, float] | None
    marks: CheckMarks
    passed: bool
    failures: list[str]
    warnings: list[str]
    runs: list[CheckRun]
    sims: list[CheckSim]
    sim_end: tuple[float, float, float] | None
    end_off: tuple[float, float] | None
    run_rms_in: float | None
    sim_spread: tuple[float, float] | None
    real_spread: tuple[float, float] | None
    plots: list[str]  # in the result's folder
