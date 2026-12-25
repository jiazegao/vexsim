"""One trial: a seed, a localizer and a controller driving the scenario's task."""

from __future__ import annotations

import importlib.util
import inspect
import json
import math
import sys
import traceback
import types
from collections.abc import Iterable, Mapping
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

from vexsim.algorithms.control.arrival import Arrival
from vexsim.algorithms.control.base import ChassisGeometry, Controller
from vexsim.algorithms.control.motions import (
    Boomerang,
    MoveToPoint,
    ProfiledDrive,
    TurnToHeading,
)
from vexsim.algorithms.control.paths import PurePursuit, generate_trajectory, make_ramsete, spline
from vexsim.algorithms.localization.base import Localizer, Pose
from vexsim.algorithms.localization.baselines import GPS_BASELINE, baseline_localizers
from vexsim.bench.metrics import TrialMetrics, no_metrics, score
from vexsim.bench.motions import KIND as MOTIONS_KIND
from vexsim.bench.motions import robot_options
from vexsim.bench.placement import lay_out, place_field
from vexsim.bench.scenario import CONTROLLER_KINDS, ControllerSpec, LoadedScenario
from vexsim.config.field import FieldConfig
from vexsim.config.loader import load_field, load_robot
from vexsim.config.robot import RobotConfig
from vexsim.core.rng import RngStreams
from vexsim.devices.devices import ImuDevice, RotationDevice
from vexsim.devices.suite import gps_note
from vexsim.physics.motor import ControlMode
from vexsim.physics.params import is_whole
from vexsim.physics.world import PRIORITY_RECORD
from vexsim.runtime.motions import GAVE_UP, SETTLED
from vexsim.runtime.simulation import Simulation

ROBOT_CODE = "robot code"  # the localizer of a PROS-project controller: its own
_factory_files: set[str] = set()  # the scenarios' own Python files, loaded


def _load_factory(ref: str, base_dir: Path):
    """``path/to/file.py:name`` -> the callable ``name`` from that file."""
    file, _, name = ref.rpartition(":")
    path = (base_dir / file).resolve()
    _factory_files.add(str(path))
    module_name = f"vexsim_bench_{path.stem}_{abs(hash(str(path)))}"
    module = sys.modules.get(module_name)
    if module is None:
        spec = importlib.util.spec_from_file_location(module_name, path)
        if spec is None or spec.loader is None:
            raise ImportError(f"cannot load {path}")
        module = importlib.util.module_from_spec(spec)
        sys.modules[module_name] = module
        spec.loader.exec_module(module)
    return getattr(module, name)


def available_localizers(loaded: LoadedScenario, config: RobotConfig) -> list[str]:
    names = []
    for ref in loaded.scenario.localizers:
        if ref == "all":
            names += [loc.name for loc in baseline_localizers(config)]
        else:
            names.append(ref)
    return list(dict.fromkeys(names))


def blind_gps(
    config: RobotConfig,
    field: FieldConfig,
    localizers: Iterable[str],
    controllers: Iterable[ControllerSpec],
) -> str | None:
    """``gps_note`` for trials of these localizers and controllers, if any of them may read the
    robot's GPS: the baseline that does, a scenario's own, or a PROS project (vexsim's own
    motions don't)."""
    may = any(ref == GPS_BASELINE or ":" in ref for ref in localizers)
    if not may and not any(controller.kind == "pros" for controller in controllers):
        return None
    remedy = "a benchmark's trials have one only if the field's file says gps_strip: true"
    return gps_note(config, field, "autonomous", remedy if field.gps_strip is None else None)


def make_localizer(ref: str, config: RobotConfig, base_dir: Path) -> Localizer:
    if ":" in ref:
        localizer = _load_factory(ref, base_dir)(config)
        localizer.name = getattr(localizer, "name", ref)
        return localizer
    for loc in baseline_localizers(config):
        if loc.name == ref:
            return loc
    known = ", ".join(loc.name for loc in baseline_localizers(config))
    raise ValueError(f"no localizer {ref!r} for this robot (available: {known})")


def make_controller(
    spec: ControllerSpec, task, geometry: ChassisGeometry, base_dir: Path
) -> Controller:
    # no kind: the task's first built-in, as the scenario's check, its summary and README say
    kind = spec.kind or CONTROLLER_KINDS[task.type][0]
    opts = dict(spec.options)
    if ":" in kind:
        return _load_factory(kind, base_dir)(task, geometry, **opts)
    if kind == "move_to_point":
        return MoveToPoint(task.x, task.y, forwards=task.forwards, **opts)
    if kind == "boomerang":
        return Boomerang(task.x, task.y, task.heading, geometry=geometry, **opts)
    if kind == "turn_pid":
        return TurnToHeading(task.heading, **opts)
    if kind in ("profiled_trapezoid", "profiled_scurve"):
        profile = "trapezoid" if kind == "profiled_trapezoid" else "scurve"
        return ProfiledDrive(task.distance_in, geometry, profile=profile, **opts)
    if kind == "pure_pursuit":
        return PurePursuit(task.waypoints, geometry, **opts)
    if kind == "ramsete":
        return make_ramsete(task.waypoints, geometry, **opts)
    raise ValueError(f"unknown controller kind {kind!r}")


# What make_controller makes each built-in kind from, and the arguments the task gives it.
# Its options are the rest that are numbers; a ramsete's gains go to the controller and the
# rest to the trajectory it follows.
_BUILT_FROM = {
    "move_to_point": (MoveToPoint, ("x", "y", "forwards")),
    "boomerang": (Boomerang, ("x", "y", "heading")),
    "turn_pid": (TurnToHeading, ("heading",)),
    "profiled_trapezoid": (ProfiledDrive, ("distance", "geometry", "profile")),
    "profiled_scurve": (ProfiledDrive, ("distance", "geometry", "profile")),
    "pure_pursuit": (PurePursuit, ("waypoints", "geometry")),
    "ramsete": (generate_trajectory, ("waypoints", "geometry")),
}
_RAMSETE_GAINS = (
    "b",
    "b_bar",
    "zeta",
    "lead_s",
    "stop_speed_in_s",
    "stop_yaw_deg_s",
    "settle_timeout_s",
)


def builtin_options(kind: str) -> tuple[str, ...]:
    """The options a scenario can give a built-in controller kind: the numbers among the
    arguments it's made with, less those the task gives it."""
    made, given = _BUILT_FROM[kind]
    numbers = tuple(
        name
        for name, parameter in inspect.signature(made).parameters.items()
        if name not in given and parameter.annotation in (float, "float", "float | None")
    )
    return (*_RAMSETE_GAINS, *numbers) if kind == "ramsete" else numbers


def check_builtin_options(kind: str, options: dict[str, Any]) -> list[tuple[str, str]]:
    """Problems with a built-in controller's options, each with the option it's about: a name
    it doesn't take, or a value that isn't a number, would fail every trial."""
    known = builtin_options(kind)
    problems = []
    for key, value in options.items():
        if key not in known:
            problems.append(
                (key, f"{kind} has no option {key!r} (its options: {', '.join(known)})")
            )
        elif isinstance(value, bool) or not (
            isinstance(value, int | float) and math.isfinite(value)
        ):
            problems.append((key, f"{key} must be a number, got {value!r}"))
        elif (
            key
            in (
                "b",
                "b_bar",
                "zeta",
                "dt",
                "stop_speed_in_s",
                "stop_yaw_deg_s",
                "settle_timeout_s",
                "max_accel_in_s2",
                "max_speed_fraction",
                "max_lateral_accel_in_s2",
                "max_jerk_in_s3",
            )
            and value <= 0
        ):
            problems.append((key, f"{key} must be positive"))
    if kind == "ramsete" and "b" in options and "b_bar" in options:
        problems.append(("b_bar", "give b or b_bar, not both"))
    return problems


def pair_id(robot: int, run: int) -> int:
    """Stable negative pairing key, disjoint from ordinary single-seed trials."""
    return -1 - (robot + run) * (robot + run + 1) // 2 - run


@dataclass
class TrialResult:
    seed: int
    localizer: str
    controller: str
    metrics: TrialMetrics
    true_start: tuple[float, float, float]
    battery_soc: float
    params: dict[str, float]
    time: np.ndarray = field(repr=False)
    truth: np.ndarray = field(repr=False)
    estimate: np.ndarray = field(repr=False)
    telemetry: Simulation | None = field(default=None, repr=False)
    robot_seed: int | None = None
    cpu: dict | None = None
    derated_s: float = 0.0
    placement: dict = field(default_factory=dict)
    error: str = ""  # why it stopped, if it crashed: it measured nothing then

    def row(self) -> dict[str, Any]:
        return {
            "seed": self.seed if self.robot_seed is None else pair_id(self.robot_seed, self.seed),
            **(
                {"robot_seed": self.robot_seed, "run_seed": self.seed}
                if self.robot_seed is not None
                else {}
            ),
            "localizer": self.localizer,
            "controller": self.controller,
            **self.metrics.as_dict(),
            "battery_soc": self.battery_soc,
            "derated_s": self.derated_s,
            **(
                {"field_placement": json.dumps(self.placement, separators=(",", ":"))}
                if self.placement
                else {}
            ),
            "true_start_x": self.true_start[0],
            "true_start_y": self.true_start[1],
            "true_start_heading": self.true_start[2],
            **{f"param:{k}": v for k, v in self.params.items()},
            "error": self.error,
        }


@dataclass
class _Setup:
    """What a seed randomizes, identical for every localizer and controller."""

    config: RobotConfig
    field: Any
    soc: float
    nominal: Pose  # where the robot believes it starts
    true_start: Pose
    params: dict[str, float]
    placement: dict


def _setup(
    loaded: LoadedScenario, seed: int, robot_seed: int | None = None, cap: str | None = None
) -> _Setup:
    s = loaded.scenario
    r, streams = s.randomize, RngStreams(seed)

    def draw(what: str) -> np.random.Generator:
        # Each from a stream of its own: one more thing to vary leaves what a seed draws for the
        # others as it was, so the seed is still the same trial.
        return streams.stream(f"bench.{what}")

    def number(key: str, lo: float, hi: float) -> float:
        rng = draw(f"params.{key}")
        if is_whole(key):  # any whole number in the range, each as likely
            return float(rng.integers(math.ceil(lo), math.floor(hi), endpoint=True))
        return float(rng.uniform(lo, hi))

    base_config = load_robot(loaded.path(s.robot), rules=s.rules)
    params = {key: number(key, *ends) for key, ends in r.params.items()}
    if cap:
        params["motor.voltage_cap"] = params["motor_5_5w.voltage_cap"] = float(cap == "rated")
    config = base_config.model_copy(update={"overrides": {**base_config.overrides, **params}})
    field_cfg = load_field(loaded.path(s.field)) if s.field else None
    field_cfg, placement = place_field(field_cfg, r, seed, robot_seed)
    soc = float(draw("battery_soc").uniform(*r.battery_soc)) if r.battery_soc else s.battery_soc
    nominal = Pose(s.start.x, s.start.y, s.start.heading)
    dx, dy = draw("start_xy").normal(0.0, r.start_xy_in, size=2) if r.start_xy_in else (0, 0)
    dh = draw("start_heading").normal(0.0, r.start_heading_deg) if r.start_heading_deg else 0.0
    true_start = Pose(nominal.x + dx, nominal.y + dy, nominal.heading + dh)
    return _Setup(config, field_cfg, soc, nominal, true_start, params, placement)


def field_of(row: Mapping[str, Any], field: FieldConfig | None) -> FieldConfig | None:
    """The field a trial was on: ``field``, laid out as the trial's row says its seed put it. As it
    is where the row says nothing: no seed moves it, or the row is from before they said."""
    said = row.get("field_placement")
    if not said:
        return field
    try:
        return lay_out(field or FieldConfig(), json.loads(said))
    except (ValueError, KeyError, TypeError, AttributeError) as exc:
        raise ValueError(f"where its trial's field was laid out doesn't read: {exc!r}") from None


def _lemlib(pose_x: float, pose_y: float, heading: float) -> str:
    """A pose in the LemLib convention (theta clockwise from +y), as VEXSIM_TASK writes it."""
    return f"{pose_x:.6g},{pose_y:.6g},{90.0 - heading:.6g}"


def encode_task(task, start: Pose, time_limit_s: float, options: dict[str, Any]) -> str:
    """The task for a PROS project, read in C++ with vexsim::benchmark_task() (vexsim/sim.hpp)."""
    fields = [
        f"type={task.type}",
        f"start={_lemlib(start.x, start.y, start.heading)}",
        f"timeout_ms={round(time_limit_s * 1000)}",
    ]
    if task.type == "move_to_point":
        fields += [f"target={_lemlib(task.x, task.y, 90.0)}", f"forwards={int(task.forwards)}"]
    elif task.type == "move_to_pose":
        fields.append(f"target={_lemlib(task.x, task.y, task.heading)}")
    elif task.type == "turn_to_heading":
        fields.append(f"target={_lemlib(0.0, 0.0, task.heading)}")
    elif task.type == "drive":
        fields.append(f"distance={task.distance_in:.6g}")
    elif task.type == "follow":
        speed = float(options.get("path_speed", 100))
        points = spline(task.waypoints, 1.0)
        fields.append("path=" + " ".join(f"{x:.4f},{y:.4f},{speed:g}" for x, y in points))
        fields.append("waypoints=" + " ".join(f"{x:.6g},{y:.6g}" for x, y in task.waypoints))
    fields += [f"opt.{k}={v}" for k, v in options.items()]
    return ";".join(fields)


def _saturated(sim: Simulation, max_volts: float | None = None) -> bool:
    """Whether the drive had no more to give in the last 10 ms: a side's motors at their limit
    (``V5Motor.at_limit``), the controller at a limit of its own (``max_volts``, a built-in's), or
    robot code that said so (``vexsim::report_saturated``). In a side with both kinds its 11 W
    motors decide: a 5.5 W one is at its 8 V whenever they get more."""
    held_back = sim.motions.take_saturated()
    for group in sim.robot.groups:
        motors = [motor for _, _, motor in group.motors]
        for motor in [m for m in motors if m.cartridge != "5.5w"] or motors:
            mode, told = motor.requested
            if motor.at_limit or (
                max_volts is not None
                and mode is ControlMode.VOLTAGE
                and abs(told) >= max_volts - 0.01
            ):
                return True
    return held_back


def _last_motion(sim: Simulation) -> tuple[str, str | None]:
    """How the controller says its motion ended, if it reports its motions: the last one's
    word (or "still going"), and what kind of end that is (SETTLED, PASSED or GAVE_UP)."""
    motions = sim.motions.motions
    if not motions:
        return "", None
    return motions[-1].result or "still going", motions[-1].end


def _field_result(sim: Simulation) -> dict:
    period = sim.motions.autonomous
    if period is None:
        return {}
    if period.awp_gap_in is None:
        period.contacts.update(sim.robot.contact_names)
    return period.field_result()


def run_trial(
    loaded: LoadedScenario,
    seed: int,
    localizer_ref: str,
    controller: ControllerSpec,
    *,
    record: bool = False,
    executable: str | Path | None = None,
    cpu: dict | None = None,
    robot_seed: int | None = None,
    run_seed: int | None = None,
) -> TrialResult:
    """One trial. A PROS-project controller (kind: pros) needs its built ``executable``."""
    if run_seed is not None:
        seed = run_seed
    if controller.native:
        if executable is None:
            raise ValueError(f"controller {controller.name!r}: build its project first")
        return _run_pros_trial(
            loaded,
            seed,
            controller,
            Path(executable),
            record=record,
            robot_seed=robot_seed,
            cpu=cpu,
        )
    s = loaded.scenario
    setup = _setup(loaded, seed, robot_seed, loaded.cap_for(controller))
    config, field_cfg, soc = setup.config, setup.field, setup.soc
    nominal, true_start, params = setup.nominal, setup.true_start, setup.params

    localizer = make_localizer(localizer_ref, config, loaded.base_dir)
    geometry = ChassisGeometry.from_config(config)
    ctrl = make_controller(controller, s.task, geometry, loaded.base_dir)
    max_volts = getattr(ctrl, "max_volts", None)  # (a built-in's own limit, below the motors')
    state: dict[str, Any] = {
        "done_at": None,
        "energy": 0.0,
        "peak": 0.0,
        "walls": 0,
        "derated": 0.0,
    }
    samples: list[tuple] = []

    def autonomous(bot):
        world = bot._sim.world
        t0 = world.time
        state["walls"] = -sim.robot.wall_hits  # count from here on
        state["derated"] = -sim.robot.derated_s
        _schedule_disturbances(sim, s.disturbances)

        def sample(w):
            truth = Pose.from_si(sim.robot.pose)
            est = sim.estimated_pose
            power = sim.robot.power
            state["energy"] += power.bus_voltage * power.battery_current_a * 0.01
            state["peak"] = max(
                state["peak"], max(m.temperature_c for m in sim.robot.motors.values())
            )
            samples.append(
                (
                    w.time - t0,
                    truth.x,
                    truth.y,
                    truth.heading,
                    est.x,
                    est.y,
                    est.heading,
                    _saturated(sim, max_volts),
                )
            )

        handle = world.every(10, sample, priority=PRIORITY_RECORD)
        yield from bot.chassis.run(ctrl, timeout_ms=s.time_limit_s * 1000.0)
        state["done_at"] = world.time - t0
        remaining = s.settle_window_s
        while remaining > 1e-9:
            yield
            remaining -= 0.01
        handle.cancel()

    sim = Simulation(
        config,
        program=types.SimpleNamespace(autonomous=autonomous),
        field=field_cfg,
        seed=seed,
        robot_seed=robot_seed,
        noise=s.noise,
        start=true_start,
        believed_start=nominal,
        battery_soc=soc,
        localizer=localizer,
        record=record,
        echo=None,
        drawings=False,  # a trial nobody watches
    )
    sim.start("autonomous")
    calibration = max(
        (d.spec.calibration_s for d in sim.sensors.devices.values() if isinstance(d, ImuDevice)),
        default=0,
    )
    if not sim.run_until_finished(calibration + s.time_limit_s + s.settle_window_s + 5.0):
        raise RuntimeError("the trial did not finish")

    data = np.array(samples)
    reported, end = _last_motion(sim)
    # chassis.run stops it at the limit; a controller that arrives on the last tick has arrived
    timed_out = end != SETTLED and state["done_at"] >= s.time_limit_s - 1e-6
    gap, hits = _gap(sim), state["walls"] + sim.robot.wall_hits
    derated_s = state["derated"] + sim.robot.derated_s
    if s.observes_awp:
        sim.motions.observe_awp(math.inf)
    metrics = score(
        s.task,
        data[:, 0],
        data[:, 1:4],
        data[:, 4:7],
        completion_time_s=s.time_limit_s if timed_out else state["done_at"],
        timed_out=timed_out,
        believed_start=(nominal.x, nominal.y, nominal.heading),
        reported=reported if isinstance(ctrl, Arrival) else "",
        gave_up=end == GAVE_UP and not timed_out,
        energy_j=state["energy"],
        peak_motor_temp_c=state["peak"],
        plan=sim.motions.plan,
        saturated=data[:, 7],
        field_result=_field_result(sim),
        wall_contacts=hits,
        perimeter_gap_in=gap,
    )
    return TrialResult(
        seed=seed,
        localizer=localizer_ref if ":" in localizer_ref else localizer.name,
        controller=controller.name,
        metrics=metrics,
        derated_s=derated_s,
        placement=setup.placement,
        true_start=(true_start.x, true_start.y, true_start.heading),
        battery_soc=soc,
        params=params,
        time=data[:, 0],
        truth=data[:, 1:4],
        estimate=data[:, 4:7],
        telemetry=sim if record else None,
        robot_seed=robot_seed,
    )


def crashed_trial(
    loaded: LoadedScenario,
    seed: int,
    localizer_ref: str,
    controller: ControllerSpec,
    error: str,
    robot_seed: int | None = None,
) -> TrialResult:
    """What a trial that stopped with an error leaves: where it started, if it got that far,
    why it stopped, and no numbers."""
    try:
        setup = _setup(loaded, seed, robot_seed, loaded.cap_for(controller))
    except Exception:  # (it's what stopped it)
        setup = None
    start = setup.true_start if setup else Pose(math.nan, math.nan, math.nan)
    nothing = np.empty((0, 3))
    return TrialResult(
        seed=seed,
        localizer=localizer_ref,
        controller=controller.name,
        metrics=no_metrics(),
        true_start=(start.x, start.y, start.heading),
        battery_soc=setup.soc if setup else math.nan,
        params=setup.params if setup else {},
        placement=setup.placement if setup else {},
        derated_s=math.nan,
        time=np.empty(0),
        truth=nothing,
        estimate=nothing,
        robot_seed=robot_seed,
        error=error,
    )


def describe_error(exc: BaseException) -> str:
    """Why a trial stopped. What vexsim raises itself says it (what the robot code did, with its
    last lines). Any other error, and one from the scenario's own Python, is named with the line
    it came from: there's no traceback to read, since the benchmark goes on."""
    if isinstance(exc.__cause__, StopIteration):  # (a next() that found nothing)
        exc = exc.__cause__
    said = str(exc)
    frames = traceback.extract_tb(exc.__traceback__)
    own = [frame for frame in frames if frame.filename in _factory_files]
    if said and not own and (not frames or (frames[-1].line or "").startswith("raise ")):
        return said
    at = "".join(f" ({Path(f.filename).name}, line {f.lineno})" for f in (own or frames)[-1:])
    first, *more = said.splitlines() or [""]
    return "\n".join([f"{type(exc).__name__}{': ' if first else ''}{first}{at}", *more])


def _run_pros_trial(
    loaded: LoadedScenario,
    seed: int,
    controller: ControllerSpec,
    executable: Path,
    *,
    record: bool,
    cpu: dict | None = None,
    robot_seed: int | None = None,
) -> TrialResult:
    """The robot code runs initialize() (calibration) and then autonomous(), which reads
    the task; it localizes itself and the pose it reports is the estimate."""
    from vexsim.bridge.program import CppProgram

    s = loaded.scenario
    setup = _setup(loaded, seed, robot_seed, loaded.cap_for(controller))
    options = dict(controller.options)
    if controller.kind == MOTIONS_KIND:
        # what the robot is, as its config (not this seed's draw) has it, as an export would
        robot = robot_options(load_robot(loaded.path(s.robot), rules=s.rules))
        options = {**robot, **options}
    env = {"VEXSIM_TASK": encode_task(s.task, setup.nominal, s.time_limit_s, options)}
    sim = Simulation(
        setup.config,
        program=CppProgram(executable, env=env, cpu=cpu),
        field=setup.field,
        seed=seed,
        robot_seed=robot_seed,
        noise=s.noise,
        start=setup.true_start,
        believed_start=setup.nominal,
        battery_soc=setup.soc,
        record=record,
        echo=None,
        drawings=False,
    )
    state: dict[str, Any] = {"t0": None, "energy": 0.0, "peak": 0.0, "walls": 0, "derated": 0.0}
    samples: list[tuple] = []

    def sample(w):
        if state["t0"] is None:
            if sim.phase != "autonomous":
                return
            state["t0"] = w.time
            state["walls"] = -sim.robot.wall_hits
            state["derated"] = -sim.robot.derated_s
            _schedule_disturbances(sim, s.disturbances)
        truth = Pose.from_si(sim.robot.pose)
        est = sim.estimated_pose
        power = sim.robot.power
        state["energy"] += power.bus_voltage * power.battery_current_a * 0.01
        state["peak"] = max(state["peak"], max(m.temperature_c for m in sim.robot.motors.values()))
        t = w.time - state["t0"]
        samples.append(
            (t, truth.x, truth.y, truth.heading, est.x, est.y, est.heading, _saturated(sim))
        )

    handle = sim.world.every(10, sample, priority=PRIORITY_RECORD)
    try:
        sim.start("autonomous", autonomous_limit_s=s.time_limit_s)
        if not sim.run_until_finished(s.time_limit_s + 30.0):
            raise RuntimeError("the trial did not finish")
        if state["t0"] is None:
            raise RuntimeError("the robot code's autonomous() returned at once: no task was run")
        # The period's own word for whether the limit ended it. (The clock can't tell: its
        # first sample comes up to 10 ms after the code starts.)
        period = sim.motions.autonomous
        timed_out = period is not None and period.cut
        done_at = s.time_limit_s if timed_out else sim.world.time - state["t0"]
        sim.run_for(s.settle_window_s)
        handle.cancel()
        gap = _gap(sim)
        hits = state["walls"] + sim.robot.wall_hits
        derated_s = state["derated"] + sim.robot.derated_s
        if s.observes_awp:
            sim.motions.observe_awp(math.inf)
    finally:
        sim.close()

    data = np.array(samples)
    reported, end = _last_motion(sim)
    metrics = score(
        s.task,
        data[:, 0],
        data[:, 1:4],
        data[:, 4:7],
        completion_time_s=done_at,
        timed_out=timed_out,
        believed_start=(setup.nominal.x, setup.nominal.y, setup.nominal.heading),
        energy_j=state["energy"],
        peak_motor_temp_c=state["peak"],
        plan=sim.motions.plan,
        saturated=data[:, 7],
        field_result=_field_result(sim),
        wall_contacts=hits,
        perimeter_gap_in=gap,
        reported=reported,
        gave_up=end == GAVE_UP and not timed_out,
    )
    true_start = setup.true_start
    return TrialResult(
        seed=seed,
        localizer=ROBOT_CODE,
        cpu=sim.program.cpu_report,
        controller=controller.name,
        metrics=metrics,
        derated_s=derated_s,
        placement=setup.placement,
        true_start=(true_start.x, true_start.y, true_start.heading),
        battery_soc=setup.soc,
        params=setup.params,
        time=data[:, 0],
        truth=data[:, 1:4],
        estimate=data[:, 4:7],
        telemetry=sim if record else None,
        robot_seed=robot_seed,
    )


def _gap(sim: Simulation) -> float:
    """The robot's outline to the nearest wall now (in); NaN on a field without walls."""
    from vexsim.runtime.motions import perimeter_gap_in

    gap = perimeter_gap_in(sim)
    return math.nan if gap is None else gap


def _schedule_disturbances(sim: Simulation, disturbances) -> None:
    world, robot = sim.world, sim.robot

    def at(seconds: float, action) -> None:
        world.after(round(seconds * 1000.0), lambda w: action())

    for d in disturbances:
        if d.type == "push":
            force = np.array(d.force_n, dtype=float)

            def start(force=force):
                robot.external_force = robot.external_force + force

            def stop(force=force):
                robot.external_force = robot.external_force - force

            at(d.at_s, start)
            at(d.at_s + d.duration_s, stop)
        elif d.type == "imu_bias_step":
            imus = [
                dev for dev in sim.sensors.devices.values()
                if isinstance(dev, ImuDevice) and (d.port is None or dev.port == d.port)
            ]  # fmt: skip

            rate = math.radians(d.deg_per_s)

            def step(imus=imus, rate=rate):
                for imu in imus:
                    imu.bias += rate

            at(d.at_s, step)
        elif d.type == "tracking_wheel_liftoff":
            device = sim.sensors.devices.get(d.port)
            if not isinstance(device, RotationDevice):
                raise ValueError(f"tracking_wheel_liftoff: port {d.port} is not a rotation sensor")

            def lift(device=device, duration=d.duration_s):
                device.lift(robot.time, duration)

            at(d.at_s, lift)
