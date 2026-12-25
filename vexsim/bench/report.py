"""Benchmark outputs: trial and summary CSVs, charts, worst-case replays, one HTML report."""

from __future__ import annotations

import base64
import csv
import html
import io
import json
import math
import os
import re
from dataclasses import replace
from pathlib import Path

import numpy as np

from vexsim.algorithms.control.paths import spline
from vexsim.bench.metrics import target_of
from vexsim.bench.runner import (
    SUMMARY_METRICS,
    BenchResult,
    crash_notes,
    robot_spread,
    trial_name,
)
from vexsim.bench.trial import TrialResult, describe_error, run_trial
from vexsim.physics.params import told_and_assumed
from vexsim.workers import WorkerDied, run_jobs

# Reference palette (dataviz skill): categorical slots in fixed order, light surface.
SERIES = ["#2a78d6", "#eb6834", "#1baf7a", "#eda100", "#e87ba4", "#008300", "#6250d6", "#e34948"]
SURFACE = "#fcfcfb"
TEXT_PRIMARY = "#0b0b0b"
TEXT_SECONDARY = "#52514e"
GRID = "#e4e3df"


def _display(path: str | Path) -> str:
    """A path relative to the working directory when possible, so commands work elsewhere."""
    try:
        return Path(os.path.relpath(path)).as_posix()
    except ValueError:  # another drive on Windows
        return str(path)


def slug(text: str) -> str:
    return re.sub(r"[^a-z0-9]+", "_", text.lower()).strip("_")


def write_csv(path: Path, rows: list[dict]) -> Path:
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=keys)
        writer.writeheader()
        for r in rows:
            writer.writerow({k: _cell(k, v) for k, v in r.items()})
    return path


def _cell(column: str, value):
    """Numbers to 4 decimals, but a parameter's to 9 digits, however small it is."""
    if not isinstance(value, float):
        return value
    return f"{value:.9g}" if column.startswith("param:") else f"{value:.4f}"


def _flat_summary(result: BenchResult) -> list[dict]:
    rows = []
    for entry in result.summary():
        row = {
            k: entry[k]
            for k in ("localizer", "controller", "trials", "success_rate", "timeouts", "gave_up")
        }
        row["crashed"] = entry["crashed"]
        for key in (
            "moving",
            "lost",
            "touching",
            "awp_checked",
            "awp_perimeter_clear",
            "line_checked",
            "line_crossed",
            "toggle_contact",
            "loader_contact",
        ):
            row[key] = entry[key]
        for key, _ in SUMMARY_METRICS:
            stats = entry[key]
            for stat in ("mean", "median", "p95", "max"):
                row[f"{key}_{stat}"] = stats[stat] if stats else ""
        rows.append(row)
    return rows


# --- charts -------------------------------------------------------------------------------------


def _style(ax) -> None:
    ax.set_facecolor(SURFACE)
    ax.grid(True, color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(GRID)
    ax.tick_params(colors=TEXT_SECONDARY, labelsize=8)


def _legend_below(ax) -> None:
    ax.legend(
        frameon=False, fontsize=8, labelcolor=TEXT_PRIMARY, ncol=2,
        loc="upper center", bbox_to_anchor=(0.5, -0.2),
    )  # fmt: skip


def _panels(result: BenchResult, height: float) -> tuple:
    """A figure for a chart of every combination, and for each of its panels, one under another
    on one scale, the combinations to draw in it with their colors: no more than there are
    colors, since two that shared one couldn't be told apart."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    combos, most = result.combos(), len(SERIES)
    parts = [combos[at : at + most] for at in range(0, len(combos), most)]
    fig, axes = plt.subplots(
        len(parts), 1, figsize=(7.2, height * len(parts)), facecolor=SURFACE,
        squeeze=False, sharex=True, sharey=True,
    )  # fmt: skip
    panels = []
    for ax, part in zip(axes.flat, parts, strict=True):
        _style(ax)
        ax.tick_params(labelbottom=True)
        if len(parts) > 1:
            first, last = combos.index(part[0]) + 1, combos.index(part[-1]) + 1
            which = f"combination {first}" if first == last else f"combinations {first} to {last}"
            ax.set_title(f"{which} of {len(combos)}", color=TEXT_SECONDARY, fontsize=9, loc="left")
        panels.append((ax, list(zip(part, SERIES, strict=False))))
    return fig, panels


def _png(fig) -> bytes:
    buffer = io.BytesIO()
    fig.savefig(buffer, format="png", dpi=120, facecolor=SURFACE)
    import matplotlib.pyplot as plt

    plt.close(fig)
    return buffer.getvalue()


def _ecdf_chart(
    result: BenchResult, key: str, label: str, threshold: float | None = None
) -> bytes | None:
    if all(np.isnan(r[key]) for r in result.rows):
        return None
    fig, panels = _panels(result, 4.2)
    for ax, combos in panels:
        for (loc, ctrl), color in combos:
            rows = result.rows_for(loc, ctrl)
            values = np.sort([r[key] for r in rows])
            values = values[~np.isnan(values)]
            if len(values) == 0:
                ax.plot([], [], color=color, linewidth=2, label=f"{loc} / {ctrl} (no numbers)")
                continue
            ys = np.arange(1, len(values) + 1) / len(rows)  # (one that crashed never got there)
            ax.step(values, ys, where="post", color=color, linewidth=2, label=f"{loc} / {ctrl}")
        if threshold is not None:
            ax.axvline(threshold, color=TEXT_SECONDARY, linewidth=1, linestyle=(0, (4, 3)))
            ax.annotate("tolerance", xy=(threshold, 0.02), xytext=(4, 0),
                        textcoords="offset points", color=TEXT_SECONDARY, fontsize=8)  # fmt: skip
        ax.set_xlabel(label, color=TEXT_SECONDARY)
        ax.set_ylabel("share of trials at or below", color=TEXT_SECONDARY)
        ax.set_ylim(0, 1.02)
        _legend_below(ax)
    fig.tight_layout()
    return _png(fig)


def _scatter_chart(result: BenchResult) -> bytes:
    fig, panels = _panels(result, 4.4)
    for ax, combos in panels:
        for (loc, ctrl), color in combos:
            rows = result.rows_for(loc, ctrl)
            ax.scatter(
                [r["loc_error_final_in"] for r in rows],
                [r["final_error_in"] for r in rows],
                s=14, color=color, alpha=0.75, edgecolors=SURFACE, linewidths=0.5,
                label=f"{loc} / {ctrl}",
            )  # fmt: skip
    lim = max(ax.get_xlim()[1], ax.get_ylim()[1])  # (the panels share theirs)
    for ax, _ in panels:
        ax.plot([0, lim], [0, lim], color=TEXT_SECONDARY, linewidth=1, linestyle=(0, (4, 3)))
        ax.annotate("final error = localization error", xy=(lim * 0.55, lim * 0.55),
                    xytext=(6, -12), textcoords="offset points",
                    color=TEXT_SECONDARY, fontsize=8)  # fmt: skip
        ax.set_xlabel("localization error at end (in)", color=TEXT_SECONDARY)
        ax.set_ylabel("final position error (in)", color=TEXT_SECONDARY)
        _legend_below(ax)
    fig.tight_layout()
    return _png(fig)


def _worst_case_chart(result: BenchResult, trials: dict) -> bytes:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    combos = list(trials)
    cols = min(len(combos), 2)
    rows = math.ceil(len(combos) / cols)
    fig, axes = plt.subplots(
        rows, cols, figsize=(3.9 * cols, 3.7 * rows), facecolor=SURFACE, squeeze=False
    )
    task = result.loaded.scenario.task
    for ax in axes.flat[len(combos) :]:
        ax.set_visible(False)
    for ax, combo in zip(axes.flat, combos, strict=False):
        _style(ax)
        trial = trials[combo]
        if task.type == "follow":
            ref = spline(task.waypoints, 0.5)
            ax.plot(ref[:, 0], ref[:, 1], color=SERIES[1], linewidth=1.5, label="reference")
        tx, ty, _ = target_of(task, tuple(trial.truth[0]))
        ax.plot(tx, ty, "o", color=SERIES[1], markersize=7, markerfacecolor="none")
        ax.plot(
            trial.truth[:, 0], trial.truth[:, 1], color=TEXT_PRIMARY, linewidth=1.8, label="true"
        )
        ax.plot(
            trial.estimate[:, 0],
            trial.estimate[:, 1],
            color=SERIES[0],
            linewidth=1.2,
            label="estimated",
        )
        ax.set_aspect("equal", adjustable="datalim")
        m = trial.metrics
        ax.set_title(
            f"{combo[0]} / {combo[1]}\nseed {trial.seed}: final {m.final_error_in:.1f} in, "
            f"localization {m.loc_error_final_in:.1f} in",
            color=TEXT_PRIMARY, fontsize=8.5, loc="left",
        )  # fmt: skip
    axes.flat[0].legend(frameon=False, fontsize=7, labelcolor=TEXT_PRIMARY)
    fig.tight_layout()
    return _png(fig)


# --- report -------------------------------------------------------------------------------------


def describe_assumptions(assumes: dict[str, str]) -> str:
    """``motor.zero_voltage: brake_mode, motor.hold_target: command``: what its trials assume
    that nobody has measured, not what they were told (``describe_told``)."""
    return told_and_assumed(assumes)[1] or "not recorded"


def describe_told(assumes: dict[str, str]) -> str:
    """``thermal.initial_c: 45``: how hot its motors start, where the robot's overrides say."""
    return told_and_assumed(assumes)[0]


def write_settings(path: Path, result: BenchResult) -> Path:
    """bench.json: how the trials beside it were run (the scenario, seeds, assumptions), a
    setting a line."""
    settings = {**result.settings(), "scenario_path": _display(result.scenario_path)}
    for used in ("robot", "field"):
        if settings[used]:
            settings[used] = {**settings[used], "path": _display(settings[used]["path"])}
    lines = [f"  {json.dumps(key)}: {json.dumps(value)}" for key, value in settings.items()]
    path.write_text("{\n" + ",\n".join(lines) + "\n}\n", encoding="utf-8")
    return path


def write_report(result: BenchResult, out_dir: str | Path, *, worst_cases: bool = True) -> Path:
    """Write trials.csv, summary.csv, worst-case telemetry, charts/*.png and report.html."""
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    result.write_cpu(out)
    write_csv(out / "trials.csv", result.rows)
    spread = robot_spread(result.rows, result.combos())
    if spread:
        write_csv(out / "robot_spread.csv", spread)
    write_csv(out / "summary.csv", _flat_summary(result))
    write_settings(out / "bench.json", result)

    s = result.loaded.scenario
    tolerance = getattr(s.task, "tolerance_in", None)
    charts = [
        ("Final position error", _ecdf_chart(result, "final_error_in", "final position error (in)", tolerance)),
        ("Localization error at the end", _ecdf_chart(result, "loc_error_final_in", "localization error at end (in)")),
        ("Completion time", _ecdf_chart(result, "completion_time_s", "completion time (s)")),
        ("Path tracking error (RMS)", _ecdf_chart(result, "path_rms_in", "path RMS error (in)")),
        ("Where the final error comes from", _scatter_chart(result)),
    ]  # fmt: skip
    worst_html = ""
    if worst_cases:
        trials = write_worst_cases(result, out)
        replays = [
            (
                loc,
                ctrl,
                trial.seed
                if trial.robot_seed is None
                else f"{trial.robot_seed}, run seed {trial.seed}",
                worst_case_name(loc, ctrl),
            )
            for (loc, ctrl), trial in trials.items()
        ]
        if trials:
            charts.append(("Worst case of each combination", _worst_case_chart(result, trials)))
        robot = _display(result.loaded.path(s.robot))
        rules = f" --rules {s.rules}" if s.rules else ""  # (what its robot's own may refuse)
        items = "".join(
            f"<li><b>{html.escape(loc)} / {html.escape(ctrl)}</b>: seed {seed}. "
            f"<code>vexsim replay {html.escape(robot)} {html.escape(_display(out / name))}{rules}"
            "</code></li>"
            for loc, ctrl, seed, name in replays
        )
        items += "".join(f"<li>{html.escape(note)}</li>" for note in rerun_notes(result))
        worst_html = f"<h2>Worst cases</h2><p>Re-run with full telemetry (runs are deterministic):</p><ul>{items}</ul>"

    chart_dir = out / "charts"
    chart_dir.mkdir(exist_ok=True)
    for title, png in charts:
        if png:
            (chart_dir / f"{slug(title)}.png").write_bytes(png)
    (out / "report.html").write_text(_html(result, charts, worst_html), encoding="utf-8")
    return out / "report.html"


def worst_case_name(localizer: str, controller: str) -> str:
    """The telemetry log of a combination's worst trial, in the report's folder."""
    return f"worst_{slug(localizer)}__{slug(controller)}.csv"


def write_worst_cases(result: BenchResult, out: Path) -> dict:
    """Re-run each combination's worst trial with full telemetry (runs are deterministic)
    and write its log; returns the trials by (localizer, controller): none for a combination
    whose every trial crashed, or whose worst one crashes now, as code that doesn't depend on its
    seed alone can (``result.rerun_errors``). They run in worker processes where the benchmark's
    trials did: one that kills its process costs only itself."""
    controllers = {c.name: c for c in result.loaded.controllers}
    worst = [(combo, row) for combo in result.combos() if (row := result.worst(*combo))]
    jobs = [
        (
            result.loaded,
            row,
            loc,
            controllers[ctrl],
            result.executables.get(ctrl),
            result.cpu_request,
            out,
        )
        for (loc, ctrl), row in worst
    ]
    found: dict[int, TrialResult | str] = {}

    def done(index: int, trial: TrialResult | str | WorkerDied) -> None:
        found[index] = str(trial) if isinstance(trial, WorkerDied) else trial

    if result.isolated:
        run_jobs(_rerun, jobs, min(result.workers, max(1, len(jobs))), done)
    else:
        for index, job in enumerate(jobs):
            done(index, _rerun(job))
    trials = {}
    for index, (combo, row) in enumerate(worst):
        if isinstance(found[index], str):
            result.rerun_errors[combo] = f"{trial_name(row)}: {found[index]}"
        else:
            trials[combo] = found[index]
    return trials


def _rerun(args: tuple) -> TrialResult | str:
    """A trial run again, its log written: the trial without its telemetry, or why it stopped.
    Top-level so it pickles for worker processes."""
    loaded, row, localizer, controller, executable, cpu, out = args
    try:
        trial = run_trial(
            loaded,
            row.get("run_seed", row["seed"]),
            localizer,
            controller,
            robot_seed=row.get("robot_seed"),
            record=True,
            executable=executable,
            cpu=cpu,
        )
    except KeyboardInterrupt:
        raise
    except BaseException as exc:
        return describe_error(exc)
    trial.telemetry.recorder.write_csv(out / worst_case_name(localizer, controller.name))
    return replace(trial, telemetry=None)


def rerun_notes(result: BenchResult) -> list[str]:
    """The worst cases there's no telemetry of, since they didn't run again."""
    return [
        f"the worst trial of {loc} / {ctrl} didn't run again: {why.splitlines()[0]}"
        for (loc, ctrl), why in result.rerun_errors.items()
    ]


def ending_notes(summary: list[dict], rows: list[dict]) -> list[str]:
    """What stands out in how the trials ended (phase 19.2), a line for each kind: the trials
    that stopped with an error; the combinations whose controller reported done while the robot
    still moved, whose estimate lost the robot, or that left the robot touching a wall; and,
    where the robot code reports its motions, its own words for how they ended."""

    def which(key: str) -> str:
        found = [
            f"{e['localizer']} / {e['controller']} in {e[key]} of {e['trials']}"
            for e in summary
            if e.get(key)
        ]
        return "; ".join(found)

    notes = [f"stopped with an error: {note}" for note in crash_notes(rows)]
    for key, what in (
        ("moving", "reported done while the robot still moved (over 2 in/s or 10 deg/s)"),
        ("lost", "the estimate was over 6 in off at some point"),
        ("touching", "ended touching a wall"),
        ("line_crossed", "crossed the autonomous line"),
        ("toggle_contact", "contacted a toggle"),
        ("loader_contact", "contacted a loader"),
    ):
        if which(key):
            notes.append(f"{what}: {which(key)} trials")
    said = []
    for entry in summary:
        if entry.get("awp_checked"):
            notes.append(
                f"{entry['localizer']} / {entry['controller']} clear of walls at 15 s "
                f"in {entry['awp_perimeter_clear']} of {entry['awp_checked']} trials"
            )
        if entry.get("reported"):
            words = ", ".join(f"{word} {count}" for word, count in entry["reported"].items())
            said.append(f"{entry['localizer']} / {entry['controller']}: {words}")
    if said:
        notes.append("how each controller says its motion ended: " + "; ".join(said))
    return notes


def _fmt(value, digits: int = 2) -> str:
    if value is None or (isinstance(value, float) and math.isnan(value)):
        return "&ndash;"
    return f"{value:.{digits}f}"


def _wall_contacts(entry: dict) -> str:
    if not _stat(entry, "wall_contacts", "max"):
        return "&ndash;"  # the column only shows when some trial hit a wall
    return _fmt(_stat(entry, "wall_contacts", "mean"), 1)


def _html(result: BenchResult, charts: list[tuple[str, bytes | None]], worst_html: str) -> str:
    s = result.loaded.scenario
    summary = result.summary()
    any_crashed = any(e["crashed"] for e in summary)  # (the column is there only then)
    columns = [
        ("success", lambda e: f"{e['success_rate'] * 100:.0f}%"),
        ("final error mean / p95 (in)", lambda e: _pair(e, "final_error_in")),
        ("heading error p95 (deg)", lambda e: _fmt(_stat(e, "final_heading_error_deg", "p95"), 1)),
        ("completion median (s)", lambda e: _fmt(_stat(e, "completion_time_s", "median"))),
        ("plan RMS mean (in)", lambda e: _fmt(_stat(e, "plan_rms_in", "mean"))),
        ("drive saturation share", lambda e: _fmt(_stat(e, "sat_share", "mean"), 3)),
        (
            "clear at 15 s",
            lambda e: (
                f"{e['awp_perimeter_clear']}/{e['awp_checked']}" if e["awp_checked"] else "&ndash;"
            ),
        ),
        ("path RMS mean (in)", lambda e: _fmt(_stat(e, "path_rms_in", "mean"))),
        ("localization error mean / p95 (in)", lambda e: _pair(e, "loc_error_final_in")),
        ("control error mean / p95 (in)", lambda e: _pair(e, "control_error_in")),
        ("speed at done mean (in/s)", lambda e: _fmt(_stat(e, "exit_speed_in_s", "mean"), 1)),
        ("energy mean (J)", lambda e: _fmt(_stat(e, "energy_j", "mean"), 0)),
        ("wall contacts mean", _wall_contacts),
        ("timeouts", lambda e: str(e["timeouts"])),
        ("gave up", lambda e: str(e["gave_up"])),
        ("crashed", lambda e: str(e["crashed"]) if any_crashed else "&ndash;"),
    ]
    columns = [(c, fn) for c, fn in columns if any(fn(e) != "&ndash;" for e in summary)]
    head = "".join(f"<th>{html.escape(c)}</th>" for c, _ in columns)
    body = "".join(
        f"<tr><td>{html.escape(e['localizer'])}</td><td>{html.escape(e['controller'])}</td>"
        + "".join(f"<td class='num'>{fn(e)}</td>" for _, fn in columns)
        + "</tr>"
        for e in summary
    )
    notes = ending_notes(summary, result.rows)
    endings = ""
    if notes:
        items = "".join(f"<li>{html.escape(note)}</li>" for note in notes)
        endings = f"<p>How the trials ended:</p><ul>{items}</ul>"
    if result.notes:
        items = "".join(f"<li>{html.escape(note)}</li>" for note in result.notes)
        endings = f"<p>About the scenario:</p><ul>{items}</ul>{endings}"
    images = "".join(
        f"<figure><figcaption>{html.escape(title)}</figcaption>"
        f"<img alt='{html.escape(title)}' src='data:image/png;base64,{base64.b64encode(png).decode()}'></figure>"
        for title, png in charts
        if png
    )
    r = s.randomize
    randomized = [
        f"true start within &sigma; {r.start_xy_in:g} in, {r.start_heading_deg:g}&deg; of where odometry believes",
    ]
    randomized.extend(r.describe_placement(result.placement_tolerance_in))
    if r.field_xy_in:
        scope = "robot" if r.fix_field_offsets else "run"
        randomized.append(f"field placement per {scope}, &sigma; {r.field_xy_in:g} in")
    if r.battery_soc:
        randomized.append(f"battery charge {r.battery_soc[0]:.0%}&ndash;{r.battery_soc[1]:.0%}")
    randomized += [f"{html.escape(k)} {lo:g}&ndash;{hi:g}" for k, (lo, hi) in r.params.items()]
    disturbances = "; ".join(describe_disturbance(d) for d in s.disturbances) or "none"
    seeds = result.seeds
    settings = [
        ("robot", html.escape(s.robot)),
        (
            "motor rules",
            f"{result.rules or 'unspecified'}, {result.total_w:g} W total, {result.drive_w:g} W drive",
        ),
        ("task", describe_task(s.task)),
        ("sensor noise", html.escape(result.sensor_preset)),
        (
            "seeds",
            f"{len(result.robot_seeds)} robots × {len(result.run_seeds)} runs"
            if result.robot_seeds
            else (f"{len(seeds)} ({seeds[0]}&ndash;{seeds[-1]})" if seeds else "none"),
        ),
        (
            "trials",
            f"{len(result.rows)} on {result.workers} worker(s) in {result.wall_time_s:.0f} s",
        ),
        ("varies per seed", "; ".join(randomized)),
        ("disturbances", disturbances),
        ("time limit", f"{s.time_limit_s:g} s"),
        ("assuming (not measured on a robot)", html.escape(describe_assumptions(result.assumes))),
    ]
    if told := describe_told(result.assumes):
        settings.append(("with", html.escape(told)))
    if result.cap_ranking():
        settings.append(("voltage cap ranking", html.escape(result.cap_ranking())))
    settings.append(
        ("controller settings", html.escape(json.dumps(result.settings()["controllers"])))
    )
    settings_html = "".join(f"<tr><th>{k}</th><td>{v}</td></tr>" for k, v in settings)
    command = (
        f"vexsim bench {_display(result.scenario_path)} --seeds {len(seeds)} "
        f"--first-seed {seeds[0] if seeds else 0}"
    )
    cpu_html = ""
    if result.cpu_summary:
        from vexsim.bridge.cpu import summary_lines

        cpu_html = (
            "<h2>Brain CPU</h2><div class='wrap'><pre>"
            + html.escape("\n".join(summary_lines(result.cpu_summary)))
            + "</pre></div>"
        )
    grid_html = ""
    spread = robot_spread(result.rows, result.combos())
    if spread:
        command = (
            f"vexsim bench {_display(result.scenario_path)} --robot-seeds "
            + ",".join(map(str, result.robot_seeds))
            + " --run-seeds "
            + ",".join(map(str, result.run_seeds))
        )
        grid_html = (
            "<h2>Run-to-run spread</h2><p>Sample standard deviations for each robot "
            "and for all robots pooled. A single observation has no deviation.</p>"
            "<div class='wrap'><table><tr><th>Combination</th><th>Robot seed</th>"
            "<th>Trials</th><th>Final (in)</th><th>Heading (deg)</th>"
            "<th>Time (s)</th><th>Control (in)</th></tr>"
        )
        for row in spread:
            robot = row["robot_seed"] if row["robot_seed"] is not None else "Pooled"
            label = html.escape(row["localizer"] + " / " + row["controller"])
            grid_html += f"<tr><td>{label}</td><td>{robot}</td><td>{row['trials']}</td>"
            grid_html += "".join(
                f"<td>{_fmt(v, 3)}</td>" for k, v in row.items() if k.endswith("_sd")
            )
            grid_html += "</tr>"
        grid_html += "</table></div>"
    if result.rules:
        command += f" --rules {result.rules}"
    return f"""<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>{html.escape(s.name)} - vexsim benchmark</title>
<style>
:root {{ color-scheme: light; --surface: #fcfcfb; --panel: #f4f3f0; --text: #0b0b0b; --text-2: #52514e; --grid: #e4e3df; --accent: #2a78d6; }}
body {{ margin: 0; background: var(--surface); color: var(--text); font: 15px/1.5 system-ui, -apple-system, "Segoe UI", sans-serif; }}
main {{ max-width: 1000px; margin: 0 auto; padding: 24px 16px 48px; }}
h1 {{ font-size: 24px; margin: 0 0 4px; }} h2 {{ font-size: 18px; margin: 32px 0 8px; }}
p.lead {{ color: var(--text-2); margin-top: 0; }}
table {{ border-collapse: collapse; width: 100%; font-size: 13px; }}
th, td {{ text-align: left; padding: 6px 8px; border-bottom: 1px solid var(--grid); vertical-align: top; overflow-wrap: anywhere; }}
td.num {{ text-align: right; font-variant-numeric: tabular-nums; }}
.settings th {{ width: 30%; max-width: 160px; color: var(--text-2); font-weight: 500; }}
.wrap {{ overflow-x: auto; }}
figure {{ margin: 20px 0; }} figcaption {{ font-weight: 600; margin-bottom: 6px; }}
img {{ max-width: 100%; height: auto; border: 1px solid var(--grid); border-radius: 6px; }}
code {{ background: var(--panel); padding: 1px 5px; border-radius: 4px; font-size: 12px; word-break: break-all; }}
</style></head>
<body><main>
<h1>{html.escape(s.name)}</h1>
<p class="lead">{html.escape(s.description)}</p>
<table class="settings">{settings_html}</table>
<h2>Summary</h2>
<p>A trial succeeds when the robot finishes within the task tolerance before the time limit. p95 = 95th percentile.</p>
<div class="wrap"><table><thead><tr><th>localizer</th><th>controller</th>{head}</tr></thead><tbody>{body}</tbody></table></div>
{endings}
{cpu_html}
{grid_html}
<h2>Distributions</h2>
<p>Each curve shows the share of trials (y) that did at least as well as x: further left and higher is better.
In the scatter plot, points far above the diagonal missed the target even though the robot knew where it was
(a control problem); points near it missed because it didn't (a localization problem).</p>
{images}
{worst_html}
<h2>Reproduce</h2>
<p><code>{html.escape(command)}</code></p>
<p>Replay a row of <code>trials.csv</code> with its seed or, for a grid, both its robot and run seeds.</p>
</main></body></html>
"""


def describe_task(task) -> str:
    t = task.type
    if t == "move_to_point":
        return f"move to ({task.x:g}, {task.y:g}), tolerance {task.tolerance_in:g} in"
    if t == "move_to_pose":
        return (
            f"move to ({task.x:g}, {task.y:g}) facing {task.heading:g}&deg;, tolerance "
            f"{task.tolerance_in:g} in / {task.heading_tolerance_deg:g}&deg;"
        )
    if t == "turn_to_heading":
        return f"turn to {task.heading:g}&deg;, tolerance {task.heading_tolerance_deg:g}&deg;"
    if t == "drive":
        return f"drive {task.distance_in:g} in, tolerance {task.tolerance_in:g} in"
    points = " &rarr; ".join(f"({x:g}, {y:g})" for x, y in task.waypoints)
    return f"follow {points}, tolerance {task.tolerance_in:g} in at the end"


def describe_disturbance(d) -> str:
    if d.type == "push":
        fx, fy = d.force_n
        return f"push ({fx:g}, {fy:g}) N for {d.duration_s:g} s at {d.at_s:g} s"
    if d.type == "imu_bias_step":
        which = f"IMU {d.port}" if d.port is not None else "IMU"
        return f"{which} gyro bias jumps {d.deg_per_s:g}&deg;/s at {d.at_s:g} s"
    return f"tracking wheel {d.port} lifts off for {d.duration_s:g} s at {d.at_s:g} s"


def _stat(entry: dict, key: str, stat: str):
    values = entry.get(key)
    return values[stat] if values else None


def _pair(entry: dict, key: str) -> str:
    return f"{_fmt(_stat(entry, key, 'mean'))} / {_fmt(_stat(entry, key, 'p95'))}"
