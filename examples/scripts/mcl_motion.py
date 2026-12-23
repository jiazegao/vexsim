"""Replay 1239E's backing turns and test opening contact on the supplied field.

Use a level, centered tracking wheel. The wall inference assumes a clear view of
the left wall from the back-left sensor near the end of this particular swing.
"""

from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path

import numpy as np

from vexsim.config import load_field, load_robot
from vexsim.mcllog import MclLog
from vexsim.runtime.simulation import Pose, Simulation
from vexsim.units import m_to_in

if __package__:
    from .paired_mcl import replay, scratch_card, source
else:
    from paired_mcl import replay, scratch_card, source


def backing(log):
    """Bound a swing by its peak reverse 5-tick window and near-normal wall returns."""
    t = np.asarray(log.times())
    v = np.cumsum([u.stat("d_vert") for u in log.updates], dtype=float)
    h = np.asarray([u.stat("imu_theta") for u in log.updates], dtype=float)
    if (
        len(t) < 6
        or not np.isfinite([t, v, h]).all()
        or np.any(np.diff(t) <= 0)
        or any(len(u.readings) < 5 for u in log.updates)
    ):
        raise ValueError(
            "Backing analysis needs increasing times, wheel, IMU and back-left readings"
        )
    h = np.unwrap(h)
    speed = (v[5:] - v[:-5]) / (t[5:] - t[:-5])
    peak = int(np.argmin(speed))
    begin = peak - np.searchsorted(t[peak] - t[: peak + 1][::-1], 0.9)
    if begin < 0 or not np.isfinite(speed[peak]) or speed[peak] > -40:
        raise ValueError("No fast reverse segment")
    x0 = log.updates[begin].estimate[0]
    projected = np.r_[0, (np.diff(v) * np.cos(0.5 * (h[1:] + h[:-1]))).cumsum()]
    samples = []
    for j in range(peak, min(len(t), peak + 50)):
        u = log.updates[j]
        mm, sx, _, angle = u.readings[4][:4]
        if 1600 < mm < 2400 and math.cos(angle) < -math.cos(math.radians(3)):
            x = u.estimate[0]
            wall = -70.2 - math.cos(angle) * mm / 25.4 - (sx - x)
            dr = x0 + projected[j] - projected[begin]
            samples.append((j, wall, dr, x))
            if len(samples) == 5:
                break
    if len(samples) < 3:
        raise ValueError("No near-normal back-left returns")
    index, wall, dr, x = np.array(samples).T
    end = int(index[-1])
    metrics = dict(
        start_s=t[begin],
        end_s=t[end],
        peak_in_s=speed[peak],
        wall_x=np.median(wall),
        dr_x=np.median(dr),
        estimate_x=np.median(x),
        wall_gap_in=np.median(wall - dr),
    )
    return MclLog(log.name, log.updates[begin : end + 1]), metrics


def lateral_x(rows):
    """X component of sideways travel at the body origin (inches)."""
    x, y, a = np.array([r[2:5] for r in rows]).T
    angle = np.unwrap(np.radians(a))
    mid = (angle[1:] + angle[:-1]) / 2
    sideways = np.diff(y) * np.cos(mid) - np.diff(x) * np.sin(mid)
    return float(np.sum(-sideways * np.sin(mid)))


def opening(robot, field):
    """One second of the opening's logged-era voltage settings."""
    sim = Simulation(robot, field=field, start=Pose(62.2, 6.3, 0), echo=None)
    try:
        body = sim.robot
        body.group("left").set_voltage(-12 * 15 / 127)
        body.group("right").set_voltage(-12)
        travel = 0.0
        headings = []
        for _ in range(4):
            for _ in range(250):
                sim.world.run_for(0.001)
                travel -= m_to_in(body.body_velocity[0]) * 0.001
            headings.append(-math.degrees(body.pose[2]))
        return dict(
            zip(("deg_250", "deg_500", "deg_750", "deg_1000"), headings, strict=True),
            travel_in=travel,
            contacts="|".join(sorted(body.contact_names)),
        )
    finally:
        sim.close()


def measure(segment, robot, field, exe):
    with scratch_card() as card:
        sim, follow = replay(segment, robot, field, 1, card, exe, "on")
    if not follow.done:
        raise RuntimeError("Backing run incomplete")
    rows = [r for r in sim.recorder.rows if 0 <= r[0] - follow.start_s <= segment.duration]
    return dict(
        sim_slide_x_in=lateral_x(rows),
        sim_final_x=rows[-1][2],
        follow_in=np.mean(follow.following),
        contacts="|".join(sorted(sim.robot.contact_names)),
    )


def grid(args, robot, field):
    # A deterministic path-following sensitivity check. Neither lateral grip
    # nor the physical contact geometry can be inferred from the MCL log alone.
    with (args.out / "grid.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("log", "mu", "wall_gap_in", "lateral_x_in", "follow_in", "opening_deg"))
        for mu in (0.05, 0.1, 0.15, 0.2, 0.25, 0.3, 0.35, 0.4, 0.5):
            candidate = robot.model_copy(
                update={"overrides": {**robot.overrides, "wheel.omni.lateral_mu": mu}}
            )
            turn = opening(candidate, field)["deg_1000"]
            for n in (136, 152, 128):
                segment, metrics = backing(source(args.logs, n))
                run = measure(segment, candidate, field, args.exe)
                writer.writerow(
                    (n, mu, metrics["wall_gap_in"], run["sim_slide_x_in"], run["follow_in"], turn)
                )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("logs", "robot", "field", "exe", "out"):
        parser.add_argument(name, type=Path)
    parser.add_argument(
        "--grip-grid", action="store_true", help="also sweep roller friction on all three swings"
    )
    args = parser.parse_args()
    robot, field = load_robot(args.robot), load_field(args.field)
    args.out.mkdir(exist_ok=True, parents=True)
    solid = field.model_copy(
        update={
            "elements": tuple(
                e.model_copy(update={"solid": True})
                if e.type == "obstacle" and e.name == "alliance base 2"
                else e
                for e in field.elements
            )
        }
    )
    if solid == field:
        parser.error("Supply the historical field with drive-over alliance base 2")
    fields = {"drive_over": field, "solid": solid}
    with (args.out / "opening.csv").open("w", newline="") as stream:
        for i, (key, fld) in enumerate(fields.items()):
            row = dict(field=key, **opening(robot, fld))
            if not i:
                writer = csv.DictWriter(stream, fieldnames=list(row))
                writer.writeheader()
            writer.writerow(row)
    with (args.out / "backing.csv").open("w", newline="") as stream:
        for i, n in enumerate((128, 136, 152)):
            segment, metrics = backing(source(args.logs, n))
            row = dict(log=n, **metrics, **measure(segment, robot, field, args.exe))
            if not i:
                writer = csv.DictWriter(stream, fieldnames=list(row))
                writer.writeheader()
            writer.writerow(row)

    if args.grip_grid:
        grid(args, robot, field)


if __name__ == "__main__":
    main()
