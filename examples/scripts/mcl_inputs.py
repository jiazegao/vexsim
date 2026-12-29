"""What a replay of team 1239E's MCL logs is given: the robot, field, filter and program as the
logs have them, where the historical files (docs/mcl-replay.md) and the current program differ.

Each number is measured on the logs of 11/29 outside ``paired_mcl.py``'s two groups, and checked on
those. They describe one robot and its practice field. Nothing here is a default of vexsim's.
"""

from __future__ import annotations

import math
import re
import shutil
import sys
from pathlib import Path

import numpy as np

from vexsim.config import load_field, load_robot
from vexsim.config.robot import OcclusionConfig
from vexsim.mclstats import TeamMap
from vexsim.runtime.follow import PathFollower

ROOT = Path(__file__).resolve().parent.parent.parent
PROGRAM = ROOT / "examples" / "pros_projects" / "1239e_six_bar_fblib"
CAD_ROBOT = ROOT / "examples" / "robots" / "1239e_six_bar_cad_match.yaml"
GAME_FIELD = ROOT / "examples" / "fields" / "v5rc_override.yaml"

# Where the logs' code had the six distance sensors, in the order of a log's sensor lines: forward,
# left (in) and where they point. The program itself has the first four elsewhere now.
MOUNTS = (
    (2.754921, 6.500079, 0.0), (-5.374094, -4.756890, math.pi),
    (0.289449, 6.759719, 0.5 * math.pi), (0.289449, -6.759720, 1.5 * math.pi),
    (-5.833577, 6.104867, 0.75 * math.pi), (-5.833577, -6.104868, 1.25 * math.pi),
)  # fmt: skip
# How near a distance sensor has to be to read an element of the field (in): where the readings
# along a beam's axis fall to half of what they are close up. The logs' map expects them at any
# range, and past these the sensors read nothing there, or with a confidence no code uses.
SEEN_WITHIN = {
    "pin or cup": 30.0,
    "scored alliance base": 30.0,
    "center": 30.0,  # the pole and its base
    "neutral base": 18.0,  # read by none of them from here on; nearer, the logs say too little
    "alliance base": 0.5,  # with nothing on it: not read at any range
}
# On 11/29, three readings in four along a beam that meets the upper right loader are the wall's
UNREAD_1129 = {"match loader": 0.5}
# The side sensors' beams, 2.08 in up, pass under the pins and cups the others read
LOWEST_BEAM = {"pin or cup": 2.5, "scored alliance base": 2.5}
# The share of each sensor's samples with something in front that no map has, by port: what the
# logs' short readings leave once the field is as above (the review's shares, 0.12, 0.06, 0.40,
# 0.05, 0.12 and 0.15, were fitted with every element in sight)
OCCLUDED = {2: 0.0, 21: 0.10, 3: 0.27, 5: 0.13, 4: 0.0, 11: 0.0}
# What two sensors facing opposite walls read across the field, 143.7 in, over the map's 140.4.
# A field that much wider would do as well: the logs can't tell (PLAN.md section 21, T10).
SENSOR_GAIN = 0.0235
# The robot's mass as worked out from the CAD's parts, and its wheels as sold: ROLLER_MU was fitted
# at these. The CAD's file has the team's own figure for the mass, and the wheels as calibrated.
MASS_KG = 6.2
WHEEL_IN = 2.75
# The omni wheels' sideways friction, the best single one for the logs' slides (mcl_motion.py). The
# opening alone gives 0.45 to 0.6, the swings 0.25 to 0.35: docs/mcl-replay.md has why
ROLLER_MU = 0.45
MECHANISM_SENSORS = {0: 2, 1: 21}  # the front sensor, behind the lift, and the back, by the claw
MECHANISM_MM = 200.0  # the furthest the review saw either read
MAP_CLEAR_IN = 12.0


def as_logged_robot(robot):
    """The historical robot with the body and wheels of the CAD's file (a V at the back that a goal
    sits in, and six wheels, the middle ones level with the others: assumed) at MASS_KG and
    WHEEL_IN, the rollers' friction the logs' slides give, and its distance sensors' gain and
    unmapped readings as the logs show them."""
    cad = load_robot(CAD_ROBOT)
    wheels = tuple(w.model_copy(update={"diameter_in": WHEEL_IN}) for w in cad.drivetrain.wheels)

    def corrected(sensor):
        if sensor.type != "distance":
            return sensor
        share = OCCLUDED[sensor.port]
        occlusion = OcclusionConfig(share=share) if share else None
        return sensor.model_copy(
            update={"occlusion": occlusion, "scale": SENSOR_GAIN, "offset_in": 0.0}
        )

    return robot.model_copy(
        update={
            "body": cad.body.model_copy(update={"mass_kg": MASS_KG}),
            "drivetrain": cad.drivetrain.model_copy(update={"wheels": wheels}),
            "sensors": tuple(map(corrected, robot.sensors)),
            "overrides": {**robot.overrides, "wheel.omni.lateral_mu": ROLLER_MU},
        }
    )


def as_logged_field(field, number: int | None = None):
    """The historical field with what the logs' sensors don't see hidden from them; ``number``,
    a log's, for what was so on its day only."""
    ranges = dict(SEEN_WITHIN)
    if number is not None and generation(number) == "1129":
        ranges.update(UNREAD_1129)

    def corrected(element):
        name = getattr(element, "name", None) or ""
        kind = next((k for k in ranges if name.startswith(k)), None)
        if kind is None:
            return element
        update = {"seen_within_in": ranges[kind]}
        if kind in LOWEST_BEAM:
            update["bottom_in"] = LOWEST_BEAM[kind]
        return element.model_copy(update=update)

    return field.model_copy(update={"elements": tuple(map(corrected, field.elements))})


def solid_bases(field):
    """The historical field with its alliance bases as the game has them: solid, in the shape
    their base plates have on the floor."""
    plates = [
        e
        for e in load_field(GAME_FIELD).elements
        if (e.name or "").startswith(("red goal", "blue goal")) and not e.bottom_in
    ]
    assert len(plates) == 4
    rest = [e for e in field.elements if not (e.name or "").startswith("alliance base")]
    return field.model_copy(update={"elements": (*rest, *plates)})


def stack_face(number: int) -> float:
    """Where a log's map has the wall stacks' faces (in): moved in after log 110."""
    return 68.0 if number <= 110 else 67.4


def generation(number: int) -> str:
    """Which of the four generations of the team's code wrote a log (sensor review, section 8)."""
    if number >= 1000:
        return "1203"
    return "1130" if number >= 160 else "1129"


def filter_settings(number: int) -> dict[str, str]:
    """FBLib's MCL settings that make it the filter of the log's own generation, as the log's
    statistics and the review give them: before December, no compensation of the sensors' lag, no
    floor for long readings, a sync of 0.15; and on 11/29, 1,024 particles."""
    if generation(number) == "1203":
        return {}
    settings = dict(sensor_lag_ms=0, long_reading_tolerance=0.2)
    settings.update(sync_prop_driving=0.15, sync_prop_idle=0.15)
    if generation(number) == "1129":
        settings.update(particles=1024, resample_threshold=512, critical_resample_threshold=256)
    return {f"FBLIB_MCL_{k.upper()}": str(v) for k, v in settings.items()}


def element_changes(log) -> list[tuple[float, int, int]]:
    """When (s from the log's start) the code said a pin was gone or a base scored, and its masks
    from then: the pins and cups off the field, the alliance bases scored."""
    changes = []
    for update in log.updates:
        now = int(update.stat("pins_off") or 0), int(update.stat("bases_scored") or 0)
        if not changes or now != changes[-1][1:]:
            changes.append((round(update.t - log.start_t, 3), *now))
    return changes


def replay_settings(log, number: int) -> dict[str, str]:
    """The program's settings (``replay_program``) for a replay of ``log``, or a part of it."""
    changes = " ".join(f"{t}:{pins}:{bases}" for t, pins, bases in element_changes(log))
    disabled = [
        i
        for i in range(len(log.updates[0].readings))
        if all(u.reading(i, "status") == 1 for u in log.updates)
    ]
    return {
        **filter_settings(number),
        "FBLIB_REPLAY_ELEMENTS": changes,
        "FBLIB_REPLAY_DISABLED": " ".join(map(str, disabled)),
    }


def blocked_readings(log, number: int) -> dict[int, list[float | None]]:
    """What the robot itself put in front of the front and back sensors, by port, one an update
    (mm; None: nothing). No log has where the lift and claw were, so their readings are the only
    record of them: MECHANISM_MM or less where the team's map has nothing within MAP_CLEAR_IN."""
    team_map = TeamMap(stack_face(number))
    masks = np.array(
        [[u.stat("pins_off") or 0, u.stat("bases_scored") or 0] for u in log.updates], float
    ).T
    found = {}
    for slot, port in MECHANISM_SENSORS.items():
        mm, x, y, angle = np.array([u.readings[slot][:4] for u in log.updates], float).T
        clear = team_map.cast(x, y, angle, *masks)[0] > MAP_CLEAR_IN
        found[port] = [
            float(m) if 20 <= m <= MECHANISM_MM and c else None
            for m, c in zip(mm, clear, strict=True)
        ]
    return found


class LogFollower(PathFollower):
    """Drives along a log's path with the robot's own mechanisms in front of its sensors when
    they were in the log (``blocked_readings``)."""

    def __init__(self, path, times, blocked, **kwargs):
        super().__init__(path, **kwargs)
        self.times, self.blocked = np.asarray(times), blocked

    def poll(self, time_s):
        sticks = super().poll(time_s)
        if self.start_s is not None:
            k = max(int(np.searchsorted(self.times, time_s - self.start_s, side="right")) - 1, 0)
            for port, readings in self.blocked.items():
                device, mm = self.sim.sensors.device(port), readings[k]
                # (less the sensor's own scale and offset, which it will put back)
                device.blocked_mm = (
                    None if mm is None else (mm - device.offset_mm) / (1.0 + device.scale)
                )
        return sticks


OPCONTROL = """void opcontrol() {
	// The log's elements: "seconds:pins off:bases scored ..." from the start of driver control
	static pros::Task logged([] {
		const std::uint32_t start = pros::millis();
		std::istringstream off(FBLIB::simulator::text("replay_disabled"));
		for (int slot; off >> slot;) chassis.mcl().disableSensor(slot);
		std::istringstream given(FBLIB::simulator::text("replay_elements"));
		float seconds;
		int pins, bases;
		for (char colon; given >> seconds >> colon >> pins >> colon >> bases;) {
			const std::uint32_t due = start + static_cast<std::uint32_t>(seconds * 1000.0f);
			while (pros::millis() < due) pros::delay(5);
			for (int i = 0; i < 12; i++) setPinAndCupDisability(i, (pins >> i) & 1);
			for (int i = 0; i < 4; i++) setAllianceBaseScored(i, (bases >> i) & 1);
		}
	});
"""


def replay_program(folder: Path) -> Path:
    """A copy of the six-bar's program in ``folder`` that a log can be replayed through as its own
    code ran: with the distance sensors where that had them (MOUNTS), without the near cuts, which
    came after the last log, and with pins, bases and disabled sensors as the log says
    (``replay_settings``). The program itself stays as it is."""
    project = folder / "1239e_six_bar_replay"
    shutil.copytree(PROGRAM, project, dirs_exist_ok=True)
    main = project / "src" / "main.cpp"
    text = main.read_text(encoding="utf-8")
    assert text.count("void opcontrol() {\n") == 1
    text = text.replace("void opcontrol() {\n", OPCONTROL)
    main.write_text("#include <sstream>\n" + text, encoding="utf-8", newline="\n")
    configs = project / "include" / "custom" / "configs.hpp"
    text = configs.read_text(encoding="utf-8")
    mounts = ", ".join(f"{{{x}f, {y}f, {angle}}}" for x, y, angle in MOUNTS)
    mounts = ".sensorMounts = {{" + mounts + "}},\n"
    for name, logged in (("sensorMounts", mounts), ("nearCuts", "")):
        text, found = re.subn(rf"\.{name} = \{{\{{.*?\}}\}},\n", logged, text, flags=re.S)
        assert found == 1, f"{configs} has {found} .{name} to replace, not one"
    configs.write_text(text, encoding="utf-8", newline="\n")
    return project


if __name__ == "__main__":
    from vexsim.bridge.build import build_project

    if len(sys.argv) != 2:
        sys.exit("usage: python mcl_inputs.py FOLDER   (builds the replays' program in it)")
    target = Path(sys.argv[1])
    target.mkdir(parents=True, exist_ok=True)
    print(build_project(replay_program(target)).executable)
