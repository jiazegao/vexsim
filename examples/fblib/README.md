# FBLib in vexsim

[FBLib](https://github.com/jiazegao/FBLib) is a PROS 4 library: odometry, Monte Carlo and wall-distance localization, eight motions, and a touchscreen selector with a path preview. Its competition template is team 1239E's six-bar robot. vexsim builds and runs the whole project as it is. [docs/fblib.md](../../docs/fblib.md) says what that takes on each side, what it measures, and how another library can do the same.

FBLib is its own repository, so nothing of it is copied here. This folder holds only its side of the integration, as patches, until FBLib has them itself.

## Get it

```bash
python examples/scripts/fetch_fblib.py fblib    # FBLib at the commit below, with the patches applied
cd fblib
vexsim sweep Routes                             # both routes, 8 runs each: every motion against the truth
vexsim bench sim/scenarios/turn_90.yaml         # one turn with 7 sets of gains
vexsim ui                                       # the same, in a browser
```

Its `sim/README.md` (the third patch adds it) has the rest: the settings a run can give, the saved sweeps, the four benchmarks, and what the first runs showed. The script needs git and the network; it fetches the commit it names from FBLib's repository.

## The patches

They apply to FBLib at `7898e3f` (5 December 2026), the head of its pull request's branch `claude/vex-v5-library-structure-gdvmis`, which is 28 commits ahead of its `main`.

| Patch | What it does |
|---|---|
| [0001-simulator.patch](patches/0001-simulator.patch) | The library: `FBLib/Simulator.hpp`, the one file that knows about vexsim. In a simulated run FBLib reports its pose and each motion's target and exit, takes its gains, exit conditions and MCL constants from the run, lets the run choose the selector's routine, seeds MCL from the run's seed, and runs a benchmark's task with its own motion. Three additions work on the robot too: `Motion::goal()`, `AutonSelector::select()`, `MclTracking::Config::seed`. With FBLib's tests of all of it |
| [0002-template.patch](patches/0002-template.patch) | The template: the six-bar robot and the 2026-27 field for vexsim (copies of [1239e_six_bar_as_logged.yaml](../robots/1239e_six_bar_as_logged.yaml) and [its field](../fields/1239e_six_bar_as_logged.yaml)), saved runs, four sweeps, four benchmarks, and two lines in its code |
| [0003-docs.patch](patches/0003-docs.patch) | FBLib's README and `sim/README.md` |

Each is a commit with its message, made with `git format-patch`. To put them into FBLib itself:

```bash
git clone https://github.com/jiazegao/FBLib && cd FBLib
git checkout claude/vex-v5-library-structure-gdvmis
git am /path/to/vexsim/examples/fblib/patches/*.patch
make -C tests        # FBLib's own tests: 74 + 3 + 7 pass
```

Nothing in them changes what runs on the robot: in a robot build every simulator function returns at once and every setting is the code's own value.

To change them, commit in an FBLib checkout on top of the three, then `git format-patch 7898e3f..HEAD` and put the files here under these names.

## What keeps it working

- **vexsim's tests of FBLib** are [tests/test_fblib.py](../../tests/test_fblib.py): the project builds; a run picks the routine; all 18 motions of the left route are reported with their targets; the field follows the routine; a seed repeats a run exactly; MCL can be left off; the saved runs, sweeps and benchmarks work, from its folder too. They run where `VEXSIM_FBLIB_DIR` names a patched checkout and are skipped elsewhere.
- **CI** has a job for it, on Linux and Windows: it fetches FBLib with the script, runs those tests, then the route, a sweep and a benchmark from its folder.

## When FBLib has the patches

Delete this folder's `patches/`, and set `COMMIT` in [fetch_fblib.py](../scripts/fetch_fblib.py) to the FBLib commit that has them. The script, the tests and the CI job stay as they are.
