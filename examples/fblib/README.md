# FBLib in vexsim

[FBLib](https://github.com/jiazegao/FBLib) is a PROS 4 library: odometry, Monte Carlo and wall-distance localization, eight motions, and a touchscreen selector with a path preview. Its competition template is team 1239E's six-bar robot. vexsim builds and runs the whole project as it is. [docs/fblib.md](../../docs/fblib.md) says what that takes on each side, what it measures, and how another library can do the same.

FBLib is its own repository, and nothing of it is copied here. Its side of the integration is in it, on its branch `claude/vexsim-integration` (not yet merged into its `main`).

## Get it

```bash
python examples/scripts/fetch_fblib.py fblib    # FBLib at the commit vexsim is tested with
cd fblib
vexsim sweep Routes                             # both routes, 8 runs each: every motion against the truth
vexsim bench sim/scenarios/turn_90.yaml         # one turn with 7 sets of gains
vexsim sweep "MCL: sensor lag"                  # a constant of its localization, ranked
vexsim ui                                       # the same, in a browser
```

Its `sim/README.md` has the rest: the settings a run can give, the saved runs and sweeps, the four benchmarks, replaying a real robot's MCL logs through its filter, and what the first runs showed. The script needs git and the network.

## What FBLib has for vexsim

- **One file that knows about the simulator** (`FBLib/Simulator.hpp`): in a simulated run FBLib reports its pose and each motion's target and exit, takes its gains, exit conditions and MCL constants from the run, lets the run choose the selector's routine, seeds MCL from the run's seed, and runs a benchmark's task with its own motion. In a robot build its functions return at once.
- **Additions that work on the robot too:** `Motion::goal()`, `AutonSelector::select()`, `MclTracking::Config::seed`, and MCL's log of every update in the format of 1239E's logs (`MclTracking::startLog()`).
- **For its template:** the six-bar robot and the 2026-27 field for vexsim (copies of [1239e_six_bar_as_logged.yaml](../robots/1239e_six_bar_as_logged.yaml) and [its field](../fields/1239e_six_bar_as_logged.yaml)), saved runs, sweeps and benchmarks.

## What keeps it working

- **vexsim's tests of FBLib** are [tests/test_fblib.py](../../tests/test_fblib.py): the project builds; a run picks the routine; all 18 motions of the left route are reported with their targets; the field follows the routine; a seed repeats a run exactly; MCL can be left off; its MCL log reads and `vexsim mcl-stats` scores it; a log replays through its filter; the saved runs, sweeps and benchmarks work, from its folder too. They run where `VEXSIM_FBLIB_DIR` names a checkout and are skipped elsewhere.
- **CI** has a job for it, on Linux and Windows: it fetches FBLib with the script, runs those tests, then a route, a sweep and a benchmark from its folder.
- **FBLib's own tests** (`make -C tests` in it) cover its side with no vexsim installed, against a stand-in for `vexsim/sim.hpp`.

## Moving to a newer FBLib

Set `COMMIT` in [fetch_fblib.py](../scripts/fetch_fblib.py) to the new commit, fetch it into a new folder, and run `pytest tests/test_fblib.py` with `VEXSIM_FBLIB_DIR` set to that folder.
