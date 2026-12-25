# FBLib in vexsim

[FBLib](https://github.com/jiazegao/FBLib) is a PROS 4 library: odometry, Monte Carlo and wall-distance localization, eight motions, and a touchscreen selector with a path preview. Its competition template is team 1239E's six-bar robot. vexsim builds and runs the whole project as it is. [docs/fblib.md](../../docs/fblib.md) says what that takes on each side, what it measures, and how another library can do the same.

FBLib is its own repository, and nothing of it is copied here. Its side of the integration is in it, on its `main` since 12/9 (its pull request #3), with its MCL saying which readings it used since 12/10 (#5). (Its `six-bar` branch, team 1239E's own program on FBLib, is the exception: it is ported here as a PROS project, [examples/pros_projects/1239e_six_bar_fblib](../pros_projects/1239e_six_bar_fblib/README.md).)

## Get it

```bash
python examples/scripts/fetch_fblib.py fblib    # FBLib at the commit vexsim is tested with
cd fblib
vexsim sweep Routes                             # both routes, 8 runs each: every motion against the truth
vexsim bench sim/scenarios/turn_90.yaml         # one turn with 7 sets of gains
vexsim sweep "MCL: sensor lag"                  # a constant of its localization, ranked
vexsim route run . "Left 2 pin"                 # its sample routine, step by step against FBLib's plan
vexsim ui                                       # the same, in a browser: a run's motions, its settings as a form, a routine's Edit opens the maker
```

With the app already open on the folder the checkout is in (this repository, here), there's no need for `cd` or a second `vexsim ui`: *Open folder…*, in the app's menu (⋯), offers the `fblib` checkout under *Inside this folder*, and opens it in place of that folder, with its saved runs, sweeps and robot.

Its `sim/README.md` has the rest: the settings a run can give, the saved runs and sweeps, the five benchmarks, replaying a real robot's MCL logs through its filter, routines edited on the field in the autonomous maker, and what the first runs showed. The script needs git and the network.

## What FBLib has for vexsim

- **One file that knows about the simulator** (`FBLib/Simulator.hpp`): in a simulated run FBLib reports its pose and each motion's target and exit, takes its gains, exit conditions and MCL constants from the run and tells vexsim which settings it reads (the app's *Settings* form is made from that), lets the run choose the selector's routine, seeds MCL from the run's seed, says which readings MCL used after each update and draws MCL's disabling obstacles, runs a benchmark's task with its own motion, and runs a route of the autonomous maker where its selector would run a routine. In a robot build its functions return at once.
- **Additions that work on the robot too:** `Motion::goal()`, `AutonSelector::select()`, `MclTracking::Config::seed`, `Chassis::lastMotionId()`, `Chassis::moveThrough()` (a path through points, made where the robot is), the motions vexsim's routes have, planned ones among them, and a limit for how hard a bend is taken ([docs/fblib.md](../../docs/fblib.md#its-motions-beside-vexsims)), MCL's log of every update in the format of 1239E's logs (`MclTracking::startLog()`), and `FieldObstacles`, the field's elements declared once for MCL and RCL, each change of what the sensors see reaching both (and vexsim's field).
- **Found in the simulator and fixed in the library:** `moveRAMSETE` now leaves the start whatever its top speed, slows for the end and for a bend, and settles inside its tolerances ([docs/fblib.md](../../docs/fblib.md#routines-drawn-on-the-field) has the runs before and after).
- **For its template:** the six-bar robot and the 2026-27 field for vexsim (`sim/robot.yaml` and `sim/field.yaml`: copies of the robot and the field as the team's logs showed them, which this repository no longer has), saved runs, sweeps and benchmarks; a sample routine (`robot::left2Pin` in `src/robot/autons.cpp`, registered beside it with `FBLIB_AUTON` and ending on a path through two points), and two functions a routine's steps call (`startLocalizationHere()`, `liftTo()`).

## What keeps it working

- **vexsim's tests of FBLib** are [tests/test_fblib.py](../../tests/test_fblib.py): the project builds; a run picks the routine; all 18 motions of the left route are reported with their targets; the field follows the routine; a seed repeats a run exactly; MCL can be left off; its MCL log reads and `vexsim mcl-stats` scores it; a log replays through its filter; its API is read from its headers, every statement of its routines reads, and a build error is on its line of the auton file; its sample routine runs by its name step by step, with FBLib's own dry run as its plan; FBLib makes a step's path where the robot is and follows it, run by name and from the selector; a route with every motion converts into a routine that builds, is picked by name and drives as its run by name did; a run says FBLib's settings, each with the code's value; the saved runs, sweeps and benchmarks work, from its folder too. They run where `VEXSIM_FBLIB_DIR` names a checkout and are skipped elsewhere.
- **vexsim's CI** runs those tests, then the commands of FBLib's README from its folder: on the commit the script names (Linux and Windows; it has to pass), and on FBLib's `main` as it is (`fetch_fblib.py --head`; a failure there says FBLib has moved on, and doesn't fail the build). Its browser tests fetch the same commit and run the app on FBLib's folder ([frontend/e2e/fblib.spec.ts](../../frontend/e2e/fblib.spec.ts)): a routine of the template opened against FBLib's plan; a routine made, drawn, dragged and saved, changing only the auton file; the settings as a form before anything has run; a run's motions; a sweep's ranking and steps; the sample routine run live from the run bar.
- **FBLib's CI** runs, in vexsim, its routes, its sample routine by its name with FBLib's dry run of it, each registered routine picked by its name, a run that writes its settings, and a benchmark (`sim/check.py` in it), against vexsim's `ui` branch.
- **FBLib's own tests** (`make -C tests` in it) cover its side with no vexsim installed, against a stand-in for `vexsim/sim.hpp`.

## Moving to a newer FBLib

CI's *FBLib (head)* job is red when FBLib's `main` no longer passes vexsim's tests of it. Fetch the head into a new folder (`python examples/scripts/fetch_fblib.py NEW --head`), run `pytest tests/test_fblib.py` with `VEXSIM_FBLIB_DIR` set to that folder (and `npm run e2e -- fblib` in `frontend/`, with the same), change what has to change on either side, and set `COMMIT` in [fetch_fblib.py](../scripts/fetch_fblib.py) to the new commit.
