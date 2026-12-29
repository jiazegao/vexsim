# Calibrating vexsim to your robot: a step-by-step guide

vexsim simulates your robot from its *config*: a file that describes the robot's weight and shape, its wheels and motors, and its sensors. Some of what the simulation needs can't be read off the robot with a ruler: how well the wheels grip your tiles, how far the robot rolls when the motors let go, how far off your IMU reads, how your distance sensors see the walls. Calibrating measures those on the real robot:

1. You describe the robot carefully: its weight, outline, wheels and sensors.
2. vexsim writes a program of tests for your robot, and plans where on your field each test fits.
3. At the field you run the tests, one after another, from a menu on the brain. Each test saves a log to the SD card.
4. vexsim fits the logs: it finds the numbers that make the simulated robot do what the real one did, and writes them into the config.
5. You run your real autonomous, and vexsim checks that the simulated robot drives it the same way.

This guide takes you through all of it. The example all the way through is team 1239E's six-bar robot as its CAD has it, with the middle pair of wheels that the CAD lacks (six omni wheels driven by six motors, two of them 5.5 W ones; an IMU, a tracking wheel and six distance sensors), its session on an empty field, and its competition code, the team's program on FBLib. Every picture was made by vexsim with that robot: the program running in the simulator, on a simulated six-bar made a little different from its config, as a real robot is (its wheels a little smaller, its IMU further off, its tiles less grippy), and the tools fitting what it logged ([examples/scripts/calibration_guide_pictures.py](../examples/scripts/calibration_guide_pictures.py) makes them all). The example starts from the robot as it was drawn: its file has been calibrated since (on December 26, 2026), and its distance sensors' places corrected, so it has other numbers now than the example's before the fit. How the fits work is in [calibration.md](calibration.md); this guide is about doing it.

| Step | Where | How long |
|---|---|---|
| [1. What you need](#1-what-you-need) | | |
| [2. Set up the laptop](#2-set-up-the-laptop-once) | anywhere | 30 minutes, once |
| [3. Describe the robot](#3-describe-the-robot) | with the robot and a laptop | about an hour |
| [4. Make the program](#4-make-the-program-and-put-it-on-the-robot) | laptop, then the robot | 15 minutes |
| [5. The session](#5-the-session) | at the field | about an hour |
| [6. Collect and fit](#6-collect-the-logs-and-fit-them) | laptop | 10 minutes |
| [7. The report](#7-read-the-report-and-apply-it) | laptop | 15 minutes |
| [8. The autonomous check](#8-the-autonomous-check) | at the field, then the laptop | 20 minutes |

Then: [9. When to calibrate again](#9-when-to-calibrate-again), [10. A new robot](#10-a-new-robot), [11. Troubleshooting](#11-troubleshooting), [12. The checklist to print](#12-the-checklist).

## How this guide writes commands
- You type commands into a terminal: **PowerShell** on Windows, **Terminal** on macOS. Where a command is different on the two, the guide gives each. Where it gives one, it's the same on both. Paths are written with `/`, which PowerShell understands too.
- Every `vexsim` command runs **in the vexsim folder, with vexsim's environment active** ([section 2](#every-time-you-open-a-terminal)): the prompt starts with `(.venv)`.
- The commands use 1239E's files. For another robot, put your own files' names in their place. (1239E's session and its autonomous each have a field of their own: with the session on the game's field, its elements in place, one field config does for both.)

| What | 1239E's |
|---|---|
| the robot's config | `examples/robots/1239e_six_bar_cad.yaml` |
| the field's config, for the session ([section 3.7](#37-check-the-fields-config-against-your-field)) | `examples/fields/v5rc_empty.yaml` |
| the field's config, for the autonomous check: the game's | `examples/fields/v5rc_override.yaml` |
| the competition code (a PROS project) | `examples/pros_projects/1239e_six_bar_fblib`, copied to `calibration/1239e_six_bar_fblib` with vexsim's logger added ([section 8.1](#81-your-competition-code-logs-its-autonomous-once)) |
| the calibration program (made in section 4) | `calibration/vexsim_calibration` |
| the session: its logs and report (section 6), named by its date | `calibration/2026-11-07` |

**Or in the app.** You can do everything from section 4 on in vexsim's app instead of typing vexsim's commands. Only PROS's own commands (`pros c n`, `pros make` and `pros upload`) still go in the PROS terminal. Open it with `vexsim ui` ([section 3](#3-describe-the-robot)) and click *Calibrate* at the top.
- The *Session* tab has the steps, numbered, in this guide's order, and each one names the command it runs. A row at its top says which are done and which is next; *In the guide* on a step opens its section of this guide, which the app has on its *Guide* page.
- In its step 3, *Practice in vexsim first* runs the whole session on a simulated robot. It's a good way to learn the steps before the field.
- The *Autonomous check* tab is [section 8](#8-the-autonomous-check), from adding vexsim's logger to your competition code to copying its logs off the card.

Each section below gives the command, then what the app calls that step.

---

## 1. What you need
**At the field, for the session:**
- The robot, built as it competes, with every device plugged in.
- Two charged batteries. The tests want 80% or more.
- The controller, paired with the robot.
- A microSD card in the brain, formatted FAT32 (cards of 32 GB or less usually come that way). Old logs that you've collected can stay on it: collecting leaves out those that another session in the same folder has. It takes every other calibration log on the card, so move off old ones that you never collected.
- The laptop, set up as in section 2, with a USB cable for the robot and a way to read the card (a microSD reader, or an adapter). Without a card reader, the logs can come over the USB cable instead ([section 6](#6-collect-the-logs-and-fit-them)).
- The field, with this season's elements where they belong and **every game piece taken off**: the tests drive between the elements, and a piece in the way spoils a run. Or an empty field, as 1239E's session in this guide is ([section 3.7](#37-check-the-fields-config-against-your-field)).
- A tape measure in inches with ⅛ in marks, painter's tape and a marker.
- A towel or a mat, to lay the robot on its side.
- The plan's maps ([section 4](#42-the-plans-maps)), printed or on a phone, and [the checklist](#12-the-checklist).
- Two people: one with the controller, who reads the screen out loud, and one who handles the robot.

**To describe the robot (section 3):** a bathroom scale, a ruler or tape measure, and (if you measure the center of gravity) a phone with a level app.

---

## 2. Set up the laptop (once)
### vexsim
vexsim needs **Python 3.11 or newer**. If you don't have it, install it from https://www.python.org/downloads/ (on Windows, tick *Add python.exe to PATH*). Then get vexsim and install it in an environment of its own:

**Windows (PowerShell)**
```powershell
cd $HOME
git clone https://github.com/jiazegao/vexsim.git
cd vexsim
py -3 -m venv .venv
.venv\Scripts\Activate.ps1
python -m pip install -e ".[viz,ui]"
```

**macOS (Terminal)**
```bash
cd ~
git clone https://github.com/jiazegao/vexsim.git
cd vexsim
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -e ".[viz,ui]"
```
- No `git`? On Windows install it from https://git-scm.com; macOS offers to install it the first time you type `git`. Or download vexsim as a ZIP from its GitHub page and unzip it into your home folder as `vexsim`.
- PowerShell says *running scripts is disabled on this system*? Run this once, then the `Activate.ps1` line again:
  ```powershell
  Set-ExecutionPolicy -Scope CurrentUser RemoteSigned
  ```
- On macOS, `python3 --version` must say 3.11 or newer.

### Every time you open a terminal
Go to the vexsim folder and activate its environment:

**Windows (PowerShell)**
```powershell
cd $HOME\vexsim
.venv\Scripts\Activate.ps1
```

**macOS (Terminal)**
```bash
cd ~/vexsim
source .venv/bin/activate
```
The prompt now starts with `(.venv)`. Every `vexsim` command in this guide runs from here.

### A C++ compiler
vexsim builds PROS programs for the laptop, to run them in the simulator: your autonomous, for the check in section 8.

**Windows:** install MSYS2 from https://www.msys2.org (keep its folder, `C:\msys64`). Open *MSYS2 UCRT64* from the Start menu and run:
```
pacman -S --needed mingw-w64-ucrt-x86_64-gcc
```

**macOS:** with Homebrew (https://brew.sh):
```bash
brew install gcc
ls $(brew --prefix)/bin/g++-*
```
The last line shows the compiler's name, such as `g++-15`. Tell vexsim to use it (once, with the name it showed), then open a new terminal:
```bash
echo 'export VEXSIM_CXX=g++-15' >> ~/.zprofile
```
The app gets it too when you open it from a terminal, and so does a shortcut made after that line (`vexsim shortcut` in a new terminal, or *Shortcuts to this folder…* in the menu, ⋯, of an app opened from one): it carries `VEXSIM_CXX` as it was set where it was made. A shortcut made before doesn't: make it again, or name the compiler once on the app's *Build* page, under *Toolchain* (type it in *Compiler*, click *Check the compiler*, then *Save*), which the app uses however it's opened. The commands you type in a terminal still need the line above.

Then, on both:
```
vexsim doctor
```
Its three lines must each start with `[ ok ]`.

### PROS
Your team already programs the robot with PROS in VS Code. The PROS extension's terminal knows the `pros` command: in VS Code, click the PROS icon in the left bar, then *Integrated Terminal*. In that terminal, go to the vexsim folder and activate it (above), so `pros` and `vexsim` both work there. Check:
```
pros --version
vexsim --version
```

---

## 3. Describe the robot
The tests measure what a ruler can't, but they build on what the config already says. The plan keeps the robot's outline clear of the field's elements, the fit uses its weight and where its wheels are, and the autonomous check finds where the robot stopped from its corners. Take your time here: a wrong measurement makes every fit after it a little wrong.

Open the config in vexsim's app:
```
vexsim ui
```
The app opens in your browser. In the workspace list on the left, under *Robots*, right-click **1239E six-bar (CAD)** and choose *Edit*; then click **Design** in the editor's bar. You change everything below in the panel beside the drawing; save with Ctrl+S (⌘S on a Mac). The YAML file changes in place, its comments kept ([README, section 7](../README.md#7-the-browser-app-vexsim-ui) has all of the Design view).

![The Design view (of another robot): the robot drawn from above, with the panel of its numbers](img/ui_design.png)

**Where things are on the robot.** Every position is in inches from the robot's *origin*: the middle of its drive, halfway between the left and right wheels and halfway between the front and back wheels. **x** is forward and **y** is to the left: behind the origin x is negative, and to the right of it y is negative.

### 3.1 Weigh it
Weigh the robot as it competes, battery in. With a bathroom scale: weigh yourself holding the robot, then yourself alone; the difference is the robot. Type it into *Body*, *Mass*, in kilograms: pounds × 0.4536.

### 3.2 Its outline
The outline is the robot seen from above: everything that can touch a wall or an element when it drives, intakes and bumpers included. Measure each part from the origin.
- Draw the drive base, and anything rectangular that sticks out, with **Rectangle**; then type its exact center (x, y) and size (length along x, width along y) into the panel.
- Draw angled parts, such as the V at the back of 1239E's six-bar that a goal sits in, with **Outline**: click each corner in turn, then the first one again to close it. Then type each corner's exact x and y into the panel. For example, a V cut 2.5 in into the back of a base that ends at x = -7.5, 12 in wide at the back and 6 in wide at its bottom, has its corners at (-7.5, 6), (-5, 3), (-5, -3) and (-7.5, -6).
- Parts that overlap merge into one outline. *Mirror* draws a part and its mirror image across the robot's middle, for parts on both sides.
- The outline's furthest points to the front-left, front-right, back-left and back-right are the robot's *corners*. The autonomous check asks you to measure two of them ([section 8](#82-run-it-and-measure-where-it-stopped)). On most robots they're simply the drive base's corners.

### 3.3 The wheels and the motors
- Under *Drive*, *Wheels*, for each wheel: its x (its axle, forward of the origin), its y (the middle of the wheel, left of the origin), and its diameter (⌀) **as sold**: 3.25 in, 2.75 in, 4 in. Don't measure the diameter yourself: the push test measures how far the wheels really roll.
- Under *Drive*, *Motor groups*, for each side: its motors' *Ports*, negative for a motor your code reverses (as PROS writes them); the cartridge (blue is 600 rpm); and the gear ratio from motor to wheel: `36:48` is a 36-tooth gear on the motor driving a 48-tooth gear on the wheel. If you aren't sure which motors are reversed, the device check ([section 5.1](#51-device-check)) tells you.
- A 5.5 W motor among a side's 11 W ones: its port goes in the group's *5.5 W* box too, and vexsim gears it to turn the wheels as fast as the others. 1239E's six-bar has one a side, on ports 15 and 8.

### 3.4 The center of gravity (10 minutes)
The center of gravity (the CG) is the point the robot's weight balances on. Its height sets how much weight shifts onto the back wheels as the robot speeds up, and its place front to back how the weight is shared between the wheels. You can find both by tipping the robot, with a phone's level app (on an iPhone, the Measure app's *Level*):
1. Put the phone flat on a part of the robot that's level when the robot stands on the floor. It should read 0°.
2. Lift the robot's front until it balances on its back wheels by itself: hold it lightly and feel for the angle where it pulls neither way. Read the angle: **A**.
3. Lift its back the same way, balancing it on its front wheels: **B**.
4. Measure **L**, the distance from the front wheels' axle to the back wheels', and **r**, half the wheels' diameter.

Then, with a calculator:
- the CG's height = r + L ÷ (tan A + tan B)
- its x = the back axle's x + (height - r) × tan A

For example, with the six-bar's wheels 9.5 in apart, 2.75 in wheels (r = 1.375 in), A = 47.5° and B = 50°: tan 47.5° + tan 50° = 1.091 + 1.192 = 2.283, so the height is 1.375 + 9.5 ÷ 2.283 = 5.54 in, and x = -4.75 + 4.161 × 1.091 = -0.21 in.

Type them into *Body*, *CG* (x, y and height). Most robots are balanced side to side: leave y at 0 unless one side is clearly heavier.

The driving tests find x and y better than this does, to a few hundredths of an inch, and the robot's *Inertia* (how hard it is to turn) too: leave that at `auto`. Your x and y are where the fit starts looking, some 3 in either way. The height is yours to measure. The tests only check it, and the report says if it looks more than half an inch or so off.

### 3.5 The sensors
Under *Sensors*, each sensor has its port and where it is:
- **The IMU:** its port.
- **Distance sensors:** where the sensor's face is (*Position*: x, y); which way its beam points (*Heading*: 0 forward, 90 left, 180 back, -90 right); and its *Height* above the floor, to the middle of the sensor, which decides what it sees over: a low base, say. The distance sweeps check every reading against where the config says the sensor is, and the report names a sensor that's placed wrong.
- **Tracking wheels** (rotation sensors with a wheel): the wheel's place (x, y), which way it rolls (*Heading*: 0 for a wheel that tracks forward, 90 for one that tracks sideways), its *Diameter* as sold, and *Reversed* as your code has it. The device check tests which way they count, and the push and the slow spin measure their diameter and where they are.

### 3.6 Check the config
Save it, then:
```
vexsim validate-config examples/robots/1239e_six_bar_cad.yaml --field examples/fields/v5rc_empty.yaml
```
It prints the robot as vexsim builds it, then any problems. There must be no errors. Read the warnings, if any: each says what looks odd.

### 3.7 Check the field's config against your field
The plan puts each test between the field's elements where the field's config says they are. Check them on your field:
1. **Name the walls.** vexsim calls them the -x, +x, -y and +y walls, as your code's coordinates do: the +x wall is the one your code's x grows toward. 1239E's routines on the left side start at (57, 6.75) facing the +x wall. Put a strip of tape on each wall with its name. The plan's maps draw the field with the -y wall at the bottom and the +x wall on the right.
2. **Its size.** Measure inside the walls, from one wall's inside face to the opposite one's, at two or three places each way. Real fields come out under 144 in: 1239E's is 140.4 in, as the game's field in vexsim has it. Put the average into the field's `size_in`. An inch off here is an inch off everywhere: in the spots, and in what the distance sensors should read. (Where the push lane is square to the walls, the fit checks the size by it, and says if the two don't agree.)
3. **The elements.** Measure a few elements' centers from the walls: the center goal, two of the others. Each should be within about an inch of the config's. (`pos_in` is from the field's center: its x is the distance from the -x wall less half the field's size.) Move any that aren't, in the field's config.

You edit the field's config as you do the robot's: in the app, right-click it under *Fields* and choose *Edit*. *New…* beside *Fields* makes one of your own, from an empty field or a copy of one of vexsim's: change the copy, not vexsim's.

**An empty field.** 1239E's session in this guide is on an empty field, every element off it, where each test has a spot square to the walls; its config is vexsim's empty field, `examples/fields/v5rc_empty.yaml`, 144 in (on a real field, your size goes into a copy of it, as in step 2). On the game's field as vexsim has it, `examples/fields/v5rc_override.yaml`, its pins and cups standing where they start, the plan finds no spot for the six-bar's push or its distance sweeps, and one for the straight and the arc only at 55% of their speed. With the pins and cups off, it fits every test at full speed, some of them turned at an angle to the walls: `examples/fields/override_2026-27_no_pieces.yaml` is the game's field without them. To use it, take every pin and cup off your field, those on the goals and along the walls too, and leave the goals, loaders and toggles. The autonomous check ([section 8](#8-the-autonomous-check)) is on the game's field, where the routine plays.

---

## 4. Make the program and put it on the robot
### 4.1 Make it
The calibration program is a PROS project of its own: it doesn't touch your competition code, and it goes in a spare slot on the brain (slot 8 here). In the PROS terminal, in the vexsim folder:
```
mkdir calibration
pros c n calibration/vexsim_calibration
vexsim calibration program examples/robots/1239e_six_bar_cad.yaml examples/fields/v5rc_empty.yaml calibration/vexsim_calibration
```
- `pros c n` makes a new, empty PROS project. It takes a minute or two.
- `vexsim calibration program` first plans the session: it simulates each driving test many times, as your robot might really be (rolling further than its config says, stopping sooner, sliding more, gripping more), and finds a spot on your field where every one of those runs stays 6 in clear of the walls and the elements. That takes a minute or two. Then it writes the program for your robot, and that plan, into the project.

It ends by listing the tests and where each one goes:
```
5. Push, each way
   Facing the +x wall (right on the map).
   Its back 16 in from the -x wall (left on the map).
   Its right side 65 in from the -y wall (bottom of the map).
   Tape the start line across the lane 31.7 in from the -x wall (left on the map).
   Tape the end line across the lane 96 in past the start line: measure it from that line, as the wheels' size goes by it.
   Its front edge starts on the start line; push it 96 in, to the end line.
   Room to spare: 15.9 in.

6. Straight (3 runs)
   Facing the +x wall (right on the map).
   Its back 35 in from the -x wall (left on the map).
   Its right side 65 in from the -y wall (bottom of the map).
   Room to spare: 32.6 in.
...
```
If a test doesn't fit anywhere on your field, it says so (*Left out*), names what's in the way, and says what the session lacks without it: with no spot for a distance sweep, the distance sensors aren't calibrated. Check the field's config ([section 3.7](#37-check-the-fields-config-against-your-field)): an element in the wrong place takes up room it doesn't really have.

*In the app:* on the *Session* tab, pick the robot and the field in step 1. In step 2, type the program's folder (`calibration/vexsim_calibration`) and click *Plan and write the program*; *What it wrote* lists each file it wrote. The plan's table lists each test, where it goes, its room to spare, and its map. *Plan only* writes the plan and its maps alone, into the folder's `plan/` (as `vexsim calibration plan ... --out calibration/vexsim_calibration/plan` would), to check the field's config before the program is written. *Workers*, in the same row, is how many simulations run at once (`--workers`; empty: the laptop's cores, up to 8).

**A program from before.** Write it again, and put it on the robot again, after vexsim has been updated, or after a motor or a sensor has changed ports. The *Session* tab says when that's needed (*Write this program again before you run a session*). It matters most for one from before December 26, 2026: that one doesn't tell the brain which cartridges the motors have, and no fit can use its logs.

### 4.2 The plan's maps
The plan's maps are in `calibration/vexsim_calibration/plan/`, one for each test that needs a spot, numbered as the program's menu numbers the tests. Print them, or have them on a phone at the field.

| The push lane (map 5) | A driving test's spot (map 6) | A distance sweep's spot (map 10) |
|---|---|---|
| ![Map 5: the push lane across the middle of the field, its start and end lines taped across it](img/guide/map_push.png) | ![Map 6: the straight test's spot, the robot's back 35 in from the -x wall and its right side 65 in from the -y wall](img/guide/map_straight.png) | ![Map 10: the first distance sweep's spot, near the +y wall](img/guide/map_sweep.png) |

Each map shows:
- the robot (orange) on its spot, an arrow at its front, and the two measurements that put it there: two of its sides (or corners) from two walls;
- where the robot might go during the test (blue), and the room around that, which must be clear;
- for the push lane, the start line and the end line to tape across it.

The same measurements are on the brain's screen when you get to each test.

*In the app:* in step 2, click a test's map in the plan's table to open it full size, to print. `plan.txt` (the plan in words, as the command printed it) and `plan.yaml` download from above the table.

### 4.3 Put it on the robot
Plug the laptop into the brain (or the controller) with the USB cable, then:
```
cd calibration/vexsim_calibration
pros make
pros upload --slot 8
cd ../..
```
The brain now has the program in slot 8, as *vexsim_calibration*. Your competition program stays in its own slot.

*In the app:* once the program is written, step 2 shows these commands for its folder. They're PROS's own, so run them in the PROS terminal.

---

## 5. The session
Before the first test (the [checklist](#12-the-checklist) has these too):
- The field as its config has it: the elements in place (or none, on an empty field like 1239E's), every game piece off, each wall labelled with its name.
- The push lane's tape lines, from map 5 ([section 5.5](#55-push-each-way)), and a straight tape line for the IMU turns, along a tile seam, away from the elements.
- A charged battery in the robot, and the card in the brain.

On the brain, run *vexsim_calibration*. It calibrates the IMU first (keep the robot still for two seconds), then shows its menu:

![The menu: the tests in order, the cursor on 1 Device check](img/guide/screen_menu.png)

**The screens.** The brain's top two lines always show the robot's name, then the battery, the hottest drive motor, whether there's an SD card, and how many logs are saved. The controller's top line says the same in short. Below them, each step says what to do: on the brain in full, on the controller in short. The brain's bottom line says what the buttons do.

**The menu** lists the tests in order: UP and DOWN choose, A starts. Do them in order, because each fit uses what the ones before it found. A finished test says *done*, and one with runs left says how many are done (*1/3*). After a test, the menu moves on to the next one. To run a finished one again, choose it: it asks, and starts from its first run. *Drive mode*, after the session's last test, drives the robot between spots: tank drive at half speed, the left stick for the left side and the right stick for the right. B goes back to the menu. **The items after *Drive mode* aren't part of the session:** they're optional, and each needs something of its own. Read [section 5.9](#59-the-optional-tests) before you start any of them.

**Safety.** A test that turns the wheels waits until the robot is still, then counts down from 3, with a rumble each second: stand clear.

![The countdown before a driving test: Starting in 3, stand clear](img/guide/screen_countdown.png)

**Any button, or a stick pushed, stops every motor at once.** So does the controller losing its connection, and so does the robot going further than the plan expected. If a competition switch or field control disables the robot in the middle of a test, or takes it to autonomous, that test is over. The screen says what stopped it. A stopped run is saved, marked as stopped, and doesn't count: run it again. One test works the other way round: in the optional *Heat log*, the left stick is the throttle, and letting go of it stops the motor.

**Before each test** the program checks the robot, and stops to say so if something's wrong:

| The screen says | What to do |
|---|---|
| `Port 21: distance sensor missing` | Plug that device in (or fix its port in the config), then B and start the test again. |
| `The battery is at 64%` | Swap in a charged battery: tests on a low battery fit less well. A runs the test anyway. |
| `Motor 10 is 47 C` | Wait for it to cool below 45 °C, then A to check again. A hot motor is weaker, and the fit would learn that. |

### 5.1 Device check
Checks that every device is where the config says, and that the wheels turn and the sensors count the right way. It changes nothing, but the fit won't start until a device check has passed.
1. Lay the robot on its side on the towel, its wheels off the ground and nothing touching them. Press A.

   ![Device check, on its side: lay the robot on its side, its wheels off the ground](img/guide/screen_device_side.png)
2. Each side's wheels spin slowly for 1.5 s, one side at a time, after a countdown. Watch them, then answer: did they spin forward? *Forward* means the top of each wheel moves toward the robot's front. A: yes. B: no, backward. X: they didn't turn.

   ![Did the left wheels spin forward? A yes, B no, X they didn't](img/guide/screen_device_forward.png)

   If one motor on a side fights the others, it spins each motor alone and asks about each.
3. Stand the robot on its wheels and press A. The IMU calibrates: keep it still.
4. Turn the robot by hand about a quarter turn to the left (counter-clockwise, seen from above), then press A.

   ![IMU: turn the robot a quarter turn to the left](img/guide/screen_device_turn.png)
5. A robot with tracking wheels (the six-bar has one): push it straight forward about 12 in and press A; then to its left about 12 in, and A.
6. A robot with distance sensors: turn it so nothing is within a foot of any of its sensors, and press A. Then it names each sensor in turn, by where it is on the robot and its port: cover that one with your hand, close to it, and press A. When it says so, take your hand away (A).

   ![Cover the sensor at the front left, facing forward (port 2) with your hand](img/guide/screen_device_cover.png)
7. The result:

   ![Device check: passed](img/guide/screen_device_passed.png)

   Or what to fix. Here, the six-bar with motor 7 wired the other way, and its left and right distance sensors, on ports 3 and 5, in each other's ports:

   ![Device check: 2 to fix. Motor 7 runs backward: make it -7. Ports 3 and 5 are swapped.](img/guide/screen_device_failed.png)

**If it says what to fix:** fix the wiring, or fix the config and then make the program again and put it on the robot ([sections 4.1 and 4.3](#41-make-it): the program has the config's ports in it). Then run the device check again. The fit uses the last one.

| The screen says | Fix |
|---|---|
| `motor 7 runs backward: make it -7` | That motor's port in the config: `7` becomes `-7` (or the other way). |
| `left: all backward: flip each motor's sign` | Every motor on that side has the wrong sign in the config. |
| `left: the motors turn, but not the wheels` | Something mechanical: a gear, a shaft or a set screw. |
| `motor 7 doesn't turn the wheels` | That motor's gear or shaft, or its cable. |
| `left: the motors fight each other` | Each motor turned the wheels forward alone, but not together: check the gears and the motors' cartridges. |
| `IMU: it reads turns backward` | The IMU is mounted upside down: turn it over. |
| `IMU: it saw only 4 deg: is it on port 6?` | The IMU's port in the config, or the robot wasn't turned. |
| `tracking wheel 9 counts backward: flip reversed` | That sensor's `reversed` in the config. |
| `tracking wheel 9 didn't turn: on the floor?` | The wheel doesn't touch the floor, or its port is wrong. |
| `ports 3 and 5 are swapped` | Swap those two ports in the config, or their cables. |
| `the sensor at the front left, facing forward is on port 21, not 2` | That sensor's port in the config. |
| `port 2: nothing read close: plugged in?` | Cover the sensor closer, or check its port. |
| `port 2: more than one read close` | Cover one sensor at a time, with nothing else near the robot. |

### 5.2 Free spin
Measures the motors: how fast they run with nothing to push, and the current they draw.
1. Lay the robot on its side again, its wheels free, and press A. After the countdown the wheels spin up to full speed, in steps, for about 12 s. Hands off.

   ![Free spin, on its side: the wheels spin up to full speed, about 12 s](img/guide/screen_free_spin.png)
2. Stand it back on its wheels and press A.

### 5.3 IMU, still for 60 s
Measures how the IMU drifts when nothing moves. Put the robot down flat where nobody will bump it, and press A. It calibrates the IMU, then counts down 60 s: don't touch the robot, or anything it stands on. Any button stops it. Then it says how far the IMU drifted, and A goes on.

![IMU, still for 60 s: put the robot down flat where nobody will bump it](img/guide/screen_imu_still.png)

### 5.4 IMU, 10 turns by hand each way
Measures how far off the IMU reads a turn.
1. Line the robot up along the tape line, one side flat against it, and press A.

   ![IMU: 10 turns to the left. Line the robot up along a tape line](img/guide/screen_imu_turns.png)
2. Turn it 10 full turns to the left by hand, slowly and smoothly, counting out loud. Line it up along the tape line again, exactly as it started, and press A.

   ![Turn it 10 times to the left, then line it up on the tape again](img/guide/screen_imu_turning.png)
3. It shows what the IMU read. Every IMU reads turns a little more or less than they really are: the one in these pictures reads 1.82% less, where its config says 1.57% less (the scale 1239E's code corrects for).

   ![Saved: the IMU read 3534.6 deg for 3600, 1.82% less than it turns](img/guide/screen_imu_saved.png)
4. Then the same, 10 turns to the right.

Lining it up well matters: a robot left 2° off its line reads as an IMU 0.06% off. If the screen says `That's not 10 turns: count, and run it again.`, the count was off; it asks for that way again.

### 5.5 Push, each way
Measures how far the wheels really roll in a turn: their real size.
1. Tape the lane from map 5, before you start. The start line goes across it at the distance the map gives from its wall, square to the wall (a tile seam helps). The end line goes 96 in past the start line: **measure it from the start line**, not from the wall, as closely as you can. The wheels' size and the distance sensors' scale both go by it.
2. Put the robot on the lane as the map and the screen say: facing the +x wall, its right side 65 in from the -y wall, its front edge on the start line. Press A.

   ![Push lane (map 5): the robot on the lane, its front edge on the start line](img/guide/screen_push_lane.png)
3. Push it by hand, slowly and straight, without lifting it, until its front edge is on the end line. Press A.

   ![Push it to the end line, slowly and straight, 96 in](img/guide/screen_push.png)
4. It shows how far the wheels say it went. A little off is normal: that's what the push measures.

   ![Saved: the wheels say 95.8 in for 96 in, 0.2% less](img/guide/screen_push_saved.png)

   More than about 5% off? Check the config's gear ratio and wheel size, and the tape lines. On a drive with 5.5 W motors among 11 W ones, like the six-bar's, check too that the config's `motors_5_5w` names them: geared to turn the wheels as fast at their 200 rpm, the six-bar's turn a third as far as its blue motors, and the screen counts each motor's turns by its own gearing. Here it says 0.2% less, though these wheels are a little smaller than the config's 2.75 in, and so turn further: coasting wheels creep a little as they're pushed, which the fit allows for. Section 6.2 finds them 2.698 in.
5. Then push it back to the start line the same way, front edge on the line.

### 5.6 The driving tests: straight, spin and arc
Measure how the wheels grip, roll and slide. Each test starts from its own spot on the plan, and runs three times.
1. Carry the robot to its spot, or drive it there in the menu's *Drive mode*. Put it on the spot as the screen and the map say: facing that wall, its sides those distances from those walls, square to the walls, measured to the half inch. Press A, and stand clear.

   ![Straight, run 1 of 3 (map 6): put the robot on its spot](img/guide/screen_place.png)
2. It waits until the robot is still, counts down, then drives by itself for a few seconds: the straight test speeds up, coasts, reverses and brakes; the spin turns in place; the arc drives a fast curve.
3. Then it says how the run went. A: put it back on its spot for the next run. B: back to the menu.

   ![Straight, run 1: saved. 3.3 s, wheels up to 52 in/s, turned 0 deg](img/guide/screen_saved.png)

What a run can say:

| The screen says | What to do |
|---|---|
| `Stopped: a button or stick.` | Run it again. |
| `Stopped: the controller disconnected.` | Check the controller's battery and its link to the robot (the bars on its screen), then run it again. |
| `Stopped: went further than planned.` | The robot went further than any of the plan's simulations. Check its spot, and run it again. If it happens again, the config is far from the robot: check its weight, gear ratio and wheel size, then make the program again (section 4). |
| `Stopped: turned further than planned.` | The same. |
| `Stopped: the IMU stopped answering.` | Check its cable and its port, then run the device check again. |
| `It slowed suddenly: did it hit something?` | Check that nothing's in its path, and run it again. The fit leaves this run out. |
| `Motor 10 is hot: let it cool.` | Wait a few minutes before the next run. |
| `The battery sagged to 10.6 V: charge it.` | Swap in a charged battery. |
| `It moved while the IMU calibrated: redo IMU.` | The robot moved while the IMU calibrated: run *IMU, still for 60 s* again, which calibrates it again, then this test. |

### 5.7 Distance sweeps (and the slow spin)
Each distance sweep is one slow turn to the left and one back, on a spot of its own, the distance sensors reading the walls and the elements all the way around. Put the robot on its spot from the map, press A, and stand clear: it does both turns by itself, in about 14 s. It may wander as it turns. The six-bar's middle wheels hold it to within half an inch of where it began, but a robot on four omni wheels turns about a point nearer one of its axles than its middle, and its middle goes several inches. The map's shaded circle has room for what yours may do.

![Distance sweep 1 (map 10): put the robot on its spot](img/guide/screen_sweep.png)

A robot with tracking wheels also has a *slow spin*: five turns on a spot, which finds where each tracking wheel is. The six-bar's is test 9, before its two sweeps.

### 5.8 When every test is done
Every test above *Drive mode* in the menu says *done*: the session is complete. Stop the program, then take the card out of the brain: each log was saved as its run ended.

### 5.9 The optional tests
The items after *Drive mode* measure what the session's fit doesn't need: how the robot's own motors, brain and sensors differ from vexsim's estimates. `vexsim calibrate` leaves their logs alone, and `vexsim calibration hardware` ([section 6.3](#63-fit-the-optional-tests)) fits them. Skip them unless you want those answers, and do them after the session, with a charged battery. Two of them need care: the *Stop comparison* launches the robot six times, and the *Heat log* stalls a motor for minutes.

| In the menu | What it tells | What you do | How long |
|---|---|---|---|
| *CPU* | How fast the brain computes, for simulated runs that count your code's time. | Nothing: it starts as you press A, and the motors stay off. | 5 s |
| *Latency* | How long a motor takes to act on a command. | Lay the robot on its side, as for the free spin. The wheels jump five times. | 2 s |
| *Stop comparison* | What `move_voltage(0)` does in each brake mode, against `brake()`. | Six launches along a lane, with a gentle push after each: below. | 5 minutes |
| *Tape survey* | Whether the distance sensors read long, or the field is smaller than its config says. | Park the robot at measured places, and record at each: [hardware.md](hardware.md#taped-field-survey). | 3 s a place |
| *Heat log* | How fast a drive motor heats up. | Stall one motor, held so it can't turn: below. | up to 5 minutes, twice |

**The stop comparison.** The plan has a spot for it too, and a map with its number (map 15 for the six-bar). The robot launches from there at 30 in/s and is stopped after ¾ of a second: the six-bar rolls 21 to 28 in from its spot in all. Like the driving tests, it's stopped if it goes further than the plan expected. If your field has no room for it, the menu doesn't have it.

| The stop comparison's spot (map 15) |
|---|
| ![Map 15: the stop comparison's spot, its lane shaded ahead of the robot](img/guide/map_stops.png) |

1. Put the robot on its spot, as the screen and the map say, with nobody in front of it. Press A, and stand clear.

   ![Stops, run 1 of 6: coast, 0 V. Put the robot on its spot](img/guide/screen_stops.png)
2. It launches, and stops. **Wait** until the screen and the controller say to push it (the controller rumbles too). Then push the robot's frame gently, ahead or back, for 3 seconds: how hard it is to move is what the test is after. Keep your fingers off the wheels.

   ![Now push it gently, ahead or back, for 3 seconds](img/guide/screen_stops_push.png)
3. Press A, put it back on its spot, and do the next: six runs in all, two in each brake mode. B goes back to the menu, which keeps count.

**The heat log.** It warms one drive motor (the first 11 W one: the screen says its port) from cold to 55 °C by stalling it at up to 6 V, which takes up to 5 minutes, and once more from warm. Do it with a mentor there, somewhere the robot can lie undisturbed.

![Heat log: motor 14 only, on a fixed load](img/guide/screen_heat.png)

- **Lock that side's wheels first,** so that they can't turn at all: with a rod or a long screw through a wheel or a gear, against the frame, say. Don't hold them by hand, and don't rely on a towel or a tile: they slip. The test stops if the motor turns more than 5 degrees.
- **The left stick is the throttle.** After the countdown, push it all the way forward and hold it there. Letting go stops the motor, and so do any button, another stick, the controller disconnecting, the motor reading 55 °C or too hot, and 5 minutes going by. Only a log that reached 55 °C is used: at less than full stick, a cold motor may not get there in time.
- **Keep your hands away** from the wheels and gears while the stick is forward. Afterwards the motor's case is too hot to hold.
- **Write down the room's temperature,** in Celsius: how fast a motor warms depends on it, and the fit asks for it.
- Then let the motor cool to about 40 °C (the brain's second line shows the hottest one), and run it again.

---

## 6. Collect the logs and fit them
### 6.1 Collect the logs
Put the brain's card in the laptop, then:
```
vexsim calibration collect calibration/2026-11-07 --from-card
```
It finds the card, copies the session's logs into `calibration/2026-11-07/runs/`, checks each, and lists them in `calibration/2026-11-07/session.yaml`:
```
the card: E:\
vexsim_0001_device_check.csv: device_check, run 1: good
vexsim_0002_free_spin.csv: free_spin, run 1: good
...
vexsim_0019_sweep_2.csv: sweep_2, run 1: good

19 new run(s); 19 in calibration/2026-11-07/session.yaml for 1239E six-bar (CAD).
  device_check: 1 used
  free_spin: 1 used
  imu_still: 1 used
  imu_turns: 2 used
  push: 2 used
  straight: 3 used
  spin: 3 used
  arc: 3 used
  slow_spin: 1 used
  sweep_1: 1 used
  sweep_2: 1 used
```
- **It doesn't find the card?** Give it the card's folder:

  **Windows:** the card's drive letter, as File Explorer shows it:
  ```powershell
  vexsim calibration collect calibration/2026-11-07 --from E:\
  ```
  **macOS:** the card's name, as Finder shows it:
  ```bash
  vexsim calibration collect calibration/2026-11-07 --from "/Volumes/NO NAME"
  ```
- **No card?** The logs can come over the USB cable instead, as the program sends them: plug the brain into the laptop, run this before the first test, and press Ctrl+C when the session is done. It runs `pros terminal` (so run it in the PROS terminal, [section 2](#pros)) and saves each log as it arrives. If it says it couldn't run `pros terminal`, set `VEXSIM_PROS` to the PROS CLI's full path, or give the whole command with `--command`. The cable has to stay in the brain all session, wherever the robot drives (the controller's wireless link is too slow for logs), so a card is much easier.
  ```
  vexsim calibration collect calibration/2026-11-07 --usb
  ```
- **Another visit, the same session?** Collect into the same folder again: it adds only the logs it doesn't have.
- **Leaving a run out.** A run that was stopped, a failed device check, IMU turns that weren't 10, and a run that slowed suddenly are left out by themselves: `use: false` in `session.yaml`, its `quality` saying why. If you know a run went wrong (someone bumped the robot), open `session.yaml` and change that run's `use: true` to `use: false`.

*In the app:* in step 3, type the session's folder (`calibration/2026-11-07`), then click *Collect from the card*. Without a card reader, use *Collect* for a folder, or *Over USB…*, which runs `pros terminal` too: if the app can't find `pros`, type the PROS CLI's full path in *PROS CLI*, under *Toolchain* on the *Build* page, and *Save*. Step 4 lists each run with what it measured; untick *Use* to leave a run out.

### 6.2 Fit them
```
vexsim calibrate examples/robots/1239e_six_bar_cad.yaml calibration/2026-11-07 --field examples/fields/v5rc_empty.yaml
```
It fits the tests one by one, each using what the ones before it found (a minute or so, and the laptop works hard). It writes a report into `calibration/2026-11-07/report/`, and prints what it found:
```
Calibration session calibration/2026-11-07: 19 runs of 1239E six-bar (CAD)
  free spin
  ...
  distance sweeps

1. Free spin: the motors
   motor.voltage_cap: 0 -> 1
   motor.natural_free_rpm: 121 -> 121  (not written: the same as the config's, as near as the logs tell)
   ...

2. IMU: scale error, noise and drift
   sensors.6.scale_error: -0.01571 -> -0.01821
   ...

3. Push: wheel diameters
   wheels.left.diameter_in: 2.75 -> 2.698
   wheels.right.diameter_in: 2.75 -> 2.698
   sensors.9.tracking_wheel.diameter_in: 2.75 -> 2.74

4. Drive: friction, balance and inertia
   wheel.omni.longitudinal_mu: 0.9 -> 0.7509
   wheel.omni.lateral_mu: 0.2 -> 0.2499
   wheel.omni.rolling_resistance: 0.1 -> 0.1299
   wheel.omni.lateral_velocity_m_s: 0.02 -> 0.03018
   body.cg_in[0]: -0.19 -> 0.2091
   body.cg_in[1]: -0.07 -> 0.08184
   body.inertia_kgm2: 0.1242 -> 0.1428
   ...

5. Slow spin: where the tracking wheels are
   sensors.9.tracking_wheel.pos_in: 0 -> -0.112

6. Distance sweeps: the distance sensors
   ...
   sensor.distance.glancing_miss: 0 -> 0.84

The held-out run (vexsim_0016_arc.csv) matches within the sensors' noise.

Drive model for vexsim's own motions: kS 1.261 V, kV 0.1407 V per in/s, kA 0.0182 V per in/s^2, kT 0.747 V (fits 1561 samples, R² 0.998); top speed 63.6 in/s. ...
For the robot's routes, add to them:
  drive: {kS: 1.261, kV: 0.1407, kA: 0.0182, kT: 0.747}
For a project on FBLib, in its ChassisConfig after any stallTimeoutMs, in place of its own:
  .maxLateralAccel = 16.1f, .driveModel = {.kS = 1.261f, .kV = 0.1407f, .kA = 0.0182f, .kT = 0.747f, .maxVelocity = 50.9f, .maxAccel = 196.9f},

wrote calibration/2026-11-07/report/report.md (and changes.yaml, with the plots)
28 change(s) to write: vexsim calibrate examples/robots/1239e_six_bar_cad.yaml calibration/2026-11-07 --apply
```
It doesn't change the config yet: read the report first. If it stops with `error: the device check (...) found what to fix first`, fix what it lists ([section 5.1](#51-device-check)), run the device check again and collect its log.

*In the app:* in step 5, click *Fit the session*. The report shows below it when the fit is done.

### 6.3 Fit the optional tests
Only if you ran some of [section 5.9's tests](#59-the-optional-tests). Collect their logs into the same session, as in section 6.1, then:
```
vexsim calibration hardware examples/robots/1239e_six_bar_cad.yaml calibration/2026-11-07 --field examples/fields/v5rc_empty.yaml --room-c 22
```
`--room-c` is the room's temperature as you ran the heat log, in Celsius. The command says what each test found, by its number in [hardware.md](hardware.md#measurements-for-t1t10) (T1 is the stop comparison, T3 the heat log, T4 the latency), and which are still open and why. It changes nothing until you add `--apply`, which writes what it found into the robot's config, every comment kept, as `calibrate --apply` does. Like `calibrate`, it won't start unless the session's device check passed.

*In the app:* in step 6, type the room's temperature and click *Fit the hardware tests*. For the tape survey, fill in the form there first: the field's three spans each way, and where the robot was parked for each log. The table says what each test found beside what the config has, or what it needs; *Apply the changes* opens the config with them written in, to look over and save.

---

## 7. Read the report and apply it
Open `calibration/2026-11-07/report/report.md`: in VS Code, open the file, then right-click its tab and choose *Open Preview*. [A whole example](img/guide/report_example.md) is the one this guide's pictures come from.

**First, the held-out run.** The fit uses every driving run but the last. Then it simulates that last run, which it never saw, and compares it with the real one. If they match within what the sensors' noise alone would leave, the calibrated simulator predicts a run it wasn't fitted to:

> The held-out run (vexsim_0016_arc.csv), which the fit didn't use, matches within the sensors' noise: motor velocity 2.407 rpm (noise 2.575), motor current 0.0006953 A (noise 0.1), tracking wheels 1.697 deg/s (noise 1.548), heading rate 0.4381 deg/s (noise 0.5085).

![The held-out arc: the logged motor speeds, tracking wheel and IMU turn rate (black) under the simulated ones (blue)](img/guide/report_held_out.png)

**Then what `--apply` writes:** each value the logs pin down that differs from the config. **The drive model** is a line for routes you make in vexsim's autonomous maker (below). **Then each test**, with its plot, and a table of its values: before, after, how well the logs know each (±, one standard deviation), whether that's *pinned down* (known within its tolerance: 0.5% for a wheel's size, for example), and why a value isn't written.

![The free spin: the logged motor speeds against the simulated ones before the fit (dashed) and after](img/guide/report_free_spin.png)

Above, the first motor of each side, on the six-bar a 5.5 W one: vexsim's default motors (dashed) ran past their 200 rpm at 12 V, where this robot's stopped at 200. The report says *voltage commands are held to rated speed*, and the fit sets that. (It fits the free spin from the 11 W motors, which do the same; the report says it leaves the 5.5 W ones out.)

![The distance sweeps: each sensor's readings (blue) against what it should have read (black), the misses marked](img/guide/report_distance.png)

What to look for:

| In the report | It means | What to do |
|---|---|---|
| The held-out run *matches* | The calibrated simulator predicts a run it didn't see. | Apply it (below). |
| The held-out run *DOESN'T match* | That run isn't like the others, or the robot does something vexsim doesn't model. | Look at `held_out.png`: where do they part? A bumped run: leave it out (`use: false`, [section 6.1](#61-collect-the-logs)) and fit again. Something rubbing, a loose wheel: fix the robot and run the driving tests again. The robot's weight is the other thing to check: [weigh it](#31-weigh-it) again, correct the config, and fit again: no need to run the tests again. |
| *It looks like a robot that balances 7.1 in above the floor, and its config says 5.55* | The height of its center of gravity, or its weight, isn't what the config says. | [Weigh it](#31-weigh-it) and [tip it](#34-the-center-of-gravity-10-minutes) again, correct the config, and fit again: no need to run the tests again. |
| *It drives as if it balanced 1.2 in further to its left* | More drags on that side than weight explains. | Turn each wheel by hand, with the motors off: does one rub, or a shaft bind? Fix it, and run the push and the driving tests again. |
| A value isn't pinned down | The logs can't tell it well enough. | Nothing: `--apply` leaves it as it is. A sideways tracking wheel's place often isn't on a robot with few distance sensors: go by a ruler. |
| A sensor reads more than 8% off near square, or *looks to be 1.2 in away* or *turned 5 degrees* from where the config has it | It isn't where the config says, or faces another way. Its scale and delay aren't written. | [Measure the sensor's position and direction](#35-the-sensors), correct the config, and fit again: no need to run the tests again. |
| *By the push lane the field is about 140.5 in across, and its config says 144* | The field isn't the size its config says, or the lane's lines weren't 96 in apart. Until that's settled, neither the sensors' scales nor the wheels' sizes are written. | [Measure the field](#37-check-the-fields-config-against-your-field) between its walls. If it's what the report says, correct its `size_in` and fit again: no need to run the tests again. If it's what the config says, the lane was off: tape it again and push again, both ways. The fit goes by the last push each way. |
| *The distance sensors read 1.3% short between them, or the field is 1.9 in smaller* | The push couldn't tell which (its lane was at an angle to the walls, say). | Measure the field, and correct its `size_in` if that's it. If it's right, the sensors do read short: type each one's scale from the report into its form (*Scale*, under *Sensors*). |
| A sweep *looks to have begun 2.1 in from its spot* | The robot wasn't put where the map says, or the field isn't the size its config says. | Check the walls' names and [the field's size](#37-check-the-fields-config-against-your-field). If the robot was off its spot, run that sweep again. |
| A wheel's size more than 3% from what it's sold as | Most likely the gear ratio or the wheel size in the config. | Check them. |

**Where the robot was.** The notes under *Distance sweeps* say how far the robot's middle moved as it turned, and how well the fit knows that: here up to 0.4 in, to about 0.2 in (on a robot without middle wheels it can be 5 in or more). The fit works it out from the readings themselves, together with each sensor's own scale and delay, so it doesn't need the driving tests for it. A robot with one distance sensor tells it less: its place may be known only to an inch or two, and then less is pinned down. Here each sensor read within about 0.2% of what it should near square. The fit estimated that 84% of glancing beams missed past 45° and 1500 mm, and that the sensors see out to 2300 mm. The simulated sensors were set to miss 90% there, and to that range.

*In the app:* the report is under step 5: the held-out run, what *Apply* writes, the drive model, and each test's values and plots. *report.md* and *changes.yaml*, above it, download the files. A session fitted with the command in section 6.2 shows there too, once you pick it.

### 7.1 Apply it
```
vexsim calibrate examples/robots/1239e_six_bar_cad.yaml calibration/2026-11-07 --field examples/fields/v5rc_empty.yaml --apply
```
It fits again (the same result) and writes the values into the robot's config, every comment kept, with a line at the top naming the session:
```yaml
# Calibrated from session 2026-11-07 on 2026-11-07 (vexsim calibrate --apply)
```
The fit writes wheel sizes to the wheels, where the robot balances and its inertia to the body, IMU error to the IMU, tracking wheel size and position to the tracking wheel, and each distance sensor's scale and latency to that sensor. The shared values go into `overrides:`. VS Code's *Source Control* shows what changed.

*In the app:* under the report, click *Apply them to 1239e_six_bar_cad.yaml*. It opens the robot's config with the values written in, for you to look over; save it with Ctrl+S (⌘S on a Mac). It works on a session fitted with the command too.

### 7.2 For routes made in vexsim's maker
The fit also measures how the real drive answers voltage, for the motions vexsim's autonomous maker drives (arcs and paths). If you make routes there, add the printed line to each route's file:
```yaml
drive: {kS: 1.261, kV: 0.1407, kA: 0.0182, kT: 0.747}
```
The line doesn't say how hard a route may turn at speed, and the report's *The arc test turned it at 123 in/s², sliding* is no number to copy: a route planned that hard slides off its path. Routes keep to the robot's own limit: `max_lateral_accel` under `drivetrain:` in its config or, without one, an estimate from its wheels' grip (about 13 in/s² for a robot on six omni wheels like the six-bar). To try a faster one, give a single step of a route its own (`max_lateral_accel: 15`), raise it a little at a time, and check on the robot that the step still ends where it should. In simulation, 30 in/s² is the most that has held its accuracy without costing more energy, on one robot.

*In the app:* the report under step 5 has the line, under its drive model, with *Copy*.

---

## 8. The autonomous check
Does the calibrated simulator drive your autonomous like the real robot? Run a routine on the real robot, measure where it stops, and let vexsim run the same routine and compare.

### 8.1 Your competition code logs its autonomous (once)
vexsim's logger goes into your competition code: two files, and a few lines in its `src/main.cpp`. 1239E's program has none yet. You add it to your own project where it is; this repository keeps 1239E's as the team's branch has it, so here it goes into a copy, in `calibration`:

**Windows (PowerShell)**
```powershell
Copy-Item -Recurse examples/pros_projects/1239e_six_bar_fblib calibration/1239e_six_bar_fblib
```
**macOS (Terminal)**
```bash
cp -R examples/pros_projects/1239e_six_bar_fblib calibration/1239e_six_bar_fblib
```
Then, on both:
```
vexsim logger add calibration/1239e_six_bar_fblib
```
It copies two files into the project and prints what to add to `src/main.cpp`: a log started in `autonomous()`, named for the routine, and the code's own pose, which the check follows through the run. In 1239E's program, the routine is the one its selector picked, and the pose is FBLib's:
```cpp
#include "main.h"
#include "vexsim_log.hpp"

void initialize() {
    // ... the team's code, then: FBLib's pose, logged with everything else
    vexsim_log::pose("fblib", [] {
        FBLIB::Pose p = chassis.getPose();
        return vexsim_log::Pose{p.x, p.y, FBLIB::stdRadToVexDeg(p.theta)};
    });
}

void autonomous() {
    if (FBLIB::simulator::runBenchmark(chassis)) return;

    // a log of the routine picked, named as the selector lists it
    vexsim_log::start(selector.isSkills() ? "skills" : selector.getSelected().name.c_str());
    // ... the team's code, then:
    runAuton();
    vexsim_log::stop();  // saves the routine's log
}
```
- Keep `runAuton()` active in the copy you log so the routine matches the selector's name. Calling a routine directly bypasses that choice. The guide generator and tests enable the selector in a separate copy.
- The log's name is the routine's. vexsim finds the routine by its selector name or function name (`L_5P` is `left5pin()`).
- `vexsim_log::Pose` is a pose as LemLib has them: inches, and degrees clockwise from +y. FBLib keeps its angle in radians counter-clockwise from +x; `FBLIB::stdRadToVexDeg` turns it into degrees clockwise from +y. In a LemLib project, the pose is LemLib's as it is, and the routine's log starts in `autonomous()` before it:
  ```cpp
  vexsim_log::pose("lemlib", [] {
      lemlib::Pose p = chassis.getPose();
      return vexsim_log::Pose{p.x, p.y, p.theta};
  });
  ```
  ```cpp
  vexsim_log::start("Left 40");  // the routine's name: vexsim runs left40()
  left40();
  vexsim_log::stop();
  ```
- End the routine's log with `vexsim_log::stop()`, as above, so it ends with the routine on the robot as in vexsim. Without it, the log saves itself when autonomous ends: on the robot when the period does, and in vexsim's simulated runs as the run does (they end as `autonomous()` returns).
- The log goes to the card as `vexsim_0001_l_5p.csv`, the number going up each run.
- Then build and upload the competition program to its usual slot, as you always do.

*In the app:* on the *Autonomous check* tab, pick the competition code's project under *The code the robot ran*. Below it, the page says whether vexsim's logger is in the project and whether its code starts a log, and lists the logger's two files (new, already there, or replacing what's there). *Add vexsim's logger* copies them in, as the command does. *What src/main.cpp adds, to log* shows LemLib's lines for a LemLib project, and a shorter start for another, such as 1239E's (its pose and its log's name are above), with *Copy*. Until the code calls `vexsim_log::start`, the page warns that the robot logs nothing. It reads the project again when you come back to the app's window: edit `src/main.cpp` in VS Code, save it, then come back.

### 8.2 Run it and measure where it stopped
1. The card in the brain. Put the robot at the routine's start, exactly where its code's `setPose` says it is: vexsim starts its runs there. 1239E's left routines set (57, 6.75), facing the +x wall. (At a match the team puts it a few inches nearer the wall and lets RCL's front reset find it: for the check, put it where the code says, or the real run starts inches from the simulated ones.) Pick the routine on the brain's screen as at a match (on 1239E's selector, L_5P).
2. Run the autonomous as at a match: with a competition switch or field control.
3. When the robot stops, **don't touch it.** Put a small piece of tape on the floor at two of its corners, front-left and back-right (they're furthest apart), each with the tape's corner exactly at the robot's corner.
4. Now move the robot away, and measure each tape corner from two walls: from the -x or +x wall, whichever is nearer, and from the -y or +y wall. Measure square to the wall (along a tile seam), to the quarter inch. Write each down like this:
   ```
   front-left: 30.25 from +x, 60.75 from -y; back-right: 16.25 from +x, 47.75 from -y
   ```
5. Run it again, and measure again: two or three runs show how much the real robot varies.

### 8.3 Check it
Make a folder `auton` in `calibration`, and copy the new logs from the card into it (with File Explorer or Finder). 1239E has set its own pass marks, 2 in and 4 degrees, in `.vexsim/calibration.yaml` ([section 8.4](#84-your-teams-pass-marks)), and has the check simulate L_5P 12 times (`--seeds 12`), for the reason below. Then, one `--end` for each log, in the same order:
```
vexsim calibration check-auton examples/robots/1239e_six_bar_cad.yaml calibration/auton/vexsim_0001_l_5p.csv calibration/auton/vexsim_0002_l_5p.csv --program calibration/1239e_six_bar_fblib --field examples/fields/v5rc_override.yaml --end "front-left: 30.25 from +x, 60.75 from -y; back-right: 16.25 from +x, 47.75 from -y" --end "front-left: 30.25 from +x, 60.75 from -y; back-right: 16.25 from +x, 47.75 from -y" --seeds 12
```
It builds your code for the laptop, runs the routine in vexsim 12 times from where your code set the robot's pose (by its name: L_5P is `left5pin()`), and compares:
```
Pass marks: 2 in, 4 degrees (.../vexsim/.vexsim/calibration.yaml)
  left5pin, from 57, 6.75, 0 deg; 12 seeds
  seed 0: ended at 46.92, -15.62, 92.3 deg
  seed 1: ended at 46.84, -15.60, 92.9 deg
  seed 2: ended at 46.96, -15.62, 92.0 deg
  seed 3: ended at 46.97, -15.61, 92.4 deg
  seed 4: ended at 47.04, -15.63, 91.7 deg
  seed 5: ended at 46.91, -15.61, 92.6 deg
  seed 6: ended at 47.00, -15.62, 92.0 deg
  seed 7: ended at 47.04, -15.66, 90.6 deg
  seed 8: ended at 46.80, -15.59, 93.5 deg
  seed 9: ended at 47.01, -15.64, 91.6 deg
  seed 10: ended at 47.14, -15.68, 90.0 deg
  seed 11: ended at 46.93, -15.62, 92.4 deg

vexsim_0001_l_5p.csv: ended at 46.99, -15.62, 91.4 deg (measured); 0.02 in and -0.6 deg from the simulated end
  through the run: 1.23 in from the simulated runs (RMS); first over the mark at 7.2 s
vexsim_0002_l_5p.csv: ended at 46.99, -15.62, 91.4 deg (measured); 0.02 in and -0.6 deg from the simulated end
  through the run: 1.71 in from the simulated runs (RMS); first over the mark at 3.4 s
simulated: ended at 46.97, -15.63, 92.0 deg (the seeds' mean)

wrote calibration/auton/vexsim_0001_l_5p_check/report.md (with its plots)
kept with the app's checks, as left5pin against 2 real runs (Calibrate, Autonomous check)
PASSED: the simulated left5pin matches the real one, within the marks.
```
**It passes** when both are true:
- the real robot stopped within the pass marks of where the simulated ones did (the real runs' end against the simulated runs', each on average): 2 in and 2 degrees, unless your team sets its own (below), as 1239E does;
- and through the routine, the code's pose (FBLib's, on 1239E's) stayed on average within the distance mark of the simulated runs'.

**Why 12 runs and 4 degrees.** L_5P doesn't go the same way every time. On about one run in eight it takes a shorter way to its second pin, up to 8 in from the others' for two seconds: here seeds 10 and 11 did, and the second real run. The check compares with the simulated runs' average, so how many of those there are matters. One among three simulated runs would pull the average a third of the way over, and one among 12 hardly does. It doesn't always end turned the same way either. It backs into its last goal, and comes to rest against it at 90 to 93.5°, by how squarely it came in. Tape marks measured to the quarter inch tell the heading to about a degree, so a single good run can be more than 2° from the simulated ones' average. The team's 4° mark allows for that.

Its report is in `calibration/auton/vexsim_0001_l_5p_check/`: `report.md`, and these plots. The check is kept with the app's checks too (in the vexsim folder's `.vexsim/checks/`), so the app's *Autonomous check* tab lists it.

![L_5P on the game's field: the real run's path (black) and the simulated ones (blue)](img/guide/check_paths.png)

![How far apart the real and simulated runs were through the routine, against the 2 in mark](img/guide/check_apart.png)

The first run was over the 2 in mark for 4% of the time, first at 7.2 s, and 2.9 in from the simulated ones at the furthest. The second, which went the shorter way, was over it for 13% of the time, from 3.4 s on, and 5.1 in away at the furthest. Their overall RMS distances were 1.23 and 1.71 in.

Both end within a few hundredths of an inch of the simulated end: L_5P ends backed into a goal, which puts the robot in the same place each run. Here it's the run that shows what the calibration is worth. With the six-bar's config as it was before the session, the same two runs fail the check. They still end 0.65 in and 1.4° from the simulated end, well within the marks. But through the run their code's pose is 3.1 in from the simulated runs' (RMS), and up to 8. They're 2 in apart from about 1.6 s on. That's when L_5P's opening pivot ends, an open-loop `drive(-25, -127)`, which the uncalibrated config drives on the wrong wheels, grip and motors.

*In the app:* on the *Autonomous check* tab, pick the competition code's project under *The code the robot ran*, and the robot and the field under *The real runs*. To bring the logs in, put the card in the laptop and open *Import from the card*: it lists the card's logs, each with what it is. Tick the new ones and click *Copy them in*: they're copied into `calibration/auton` and ticked for the check. A log that isn't a routine's (a calibration test's, say) isn't ticked, and the page names it. Under each log, type where it ended, as you wrote it down; the app shows where that puts the robot. Then click *Check it*. *Its routine* is `--routine`: it lists the routines in the project's `include/custom/auton.hpp`, as it is now. *Environment for the program* is `--env` (`KEY=VALUE`, one a line, for a switch the code reads, such as 1239E's `FBLIB_TRACKING`), *Simulated runs* is `--seeds` and *Workers* is `--workers`. The result shows the verdict, each real run against the simulated ones, each simulated run's end and where they started, how far the real and the simulated ends spread, and the plots; *report.md* downloads the report. *Play* plays a log on the field beside the simulated routine.

### 8.4 Your team's pass marks
Set them in a file `calibration.yaml` in a folder `.vexsim` in the vexsim folder (make the folder if it isn't there). 1239E's, for a routine that ends a few degrees differently from run to run:
```yaml
# L_5P ends against a goal, at 90 to 93.5 degrees by how squarely it came in:
# our heading mark is 4
max_distance_in: 2
max_heading_deg: 4
```
Or for one check, add `--max-distance 2 --max-heading 4` to the command. Marks finer than a tape measure can tell (0.5 in, 1 degree) get a warning. Without them, the check uses vexsim's own, 2 in and 2 degrees. They suit a routine that ends the same way each run, which L_5P doesn't quite ([section 8.3](#83-check-it)). The first line of the check's output says which marks it used, and where they came from. *In the app:* type the marks at the top of the *Autonomous check* tab and click *Save as the team's*. Marks typed there and not saved are used for the checks you run, as `--max-distance` and `--max-heading` are.

### 8.5 If it fails
Read the report: when do the real and the simulated runs part?
- **At the first fast move:** the drive isn't calibrated well. Did the held-out run match? Run the driving tests again.
- **At a turn:** the IMU's turns (run *IMU, 10 turns by hand each way* again, lining up carefully), or how the wheels slide in a turn.
- **When a mechanism moves, or the robot pushes a game element or a wall:** vexsim doesn't calibrate mechanisms, and its contacts are simpler than the real ones. That part of the routine may never match closely.
- **The end is off, but the run is close all the way:** check the measurements: the tape corners, and the walls' names. A wall named wrong puts the end feet away, not inches.
- **A warning says the simulated runs alone end further apart than the marks:** the marks are tighter than the routine itself repeats. If they all spread, loosen them. If they fall into two kinds, simulate more runs (`--seeds 12`) and leave room for either in the marks.
- **A warning says the real runs end further apart than the simulated ones:** something varies on the real robot that the simulation doesn't have: how it was placed at the start, the battery, the field. Place it carefully, with a charged battery, and run it again.

---

## 9. When to calibrate again
Run a whole new session, in a new folder named by its date, when:
- you play on new tiles, or at another venue: the grip is the tiles';
- the wheels change: new ones, another kind or another size;
- the robot gains or loses more than about 0.5 kg, or its weight moves (a new mechanism);
- the drive changes: motors, cartridges or gear ratio;
- a sensor moves, or is replaced (a new IMU reads differently);
- the autonomous check fails where it used to pass.

`--apply` writes the new values over the old ones.

## 10. A new robot
For a robot like 1239E's next one (about the same outline, with a second tracking wheel, sideways):
1. In the app, click *New…* beside *Robots*, give it a name, and start it from **a copy of** *1239E six-bar (CAD)*. The outline comes across: change what's different.
2. If the drive is different, *Start over with a preset drive*, then fix the wheels and motor groups ([section 3.3](#33-the-wheels-and-the-motors)).
3. Add its sideways tracking wheel: under *Sensors*, *Add*, then *Tracking wheel*; then its port, place, direction (90: it tracks sideways) and diameter ([section 3.5](#35-the-sensors)). Move, add or delete distance sensors to match the robot.
4. Weigh it, find its CG and check the config ([sections 3.1 to 3.6](#3-describe-the-robot)).
5. Then sections 4 to 8, as for any robot. With tracking wheels, the device check also pushes the robot forward and to its left, to check they count the right way; the push measures the forward one's size; and a *slow spin* (five turns on a spot) finds where each one is.

## 11. Troubleshooting
| Problem | What to do |
|---|---|
| `vexsim` or `python` isn't found | Activate vexsim's environment ([section 2](#every-time-you-open-a-terminal)): the prompt must start with `(.venv)`. |
| `pros` isn't found | Use the PROS extension's *Integrated Terminal* in VS Code ([section 2](#pros)). |
| `vexsim doctor` says the compiler is missing | Install it ([section 2](#a-c-compiler)). On macOS, check the `VEXSIM_CXX` line, and open a new terminal. In the app, check *Compiler* under *Toolchain* on the *Build* page, and click *Check the compiler*. |
| `vexsim calibration program` says the folder has code of its own | It goes in a project of its own: make a new one with `pros c n`. |
| `vexsim calibration program` says `src/main.cpp` isn't the calibration program's | The folder is another program's: make a new project with `pros c n`. To write over that `main.cpp` anyway, add `--force`. In the app, tick *Write over its src/main.cpp*, click *Plan and write the program* again, then *Write over it*. |
| The brain's status line says *no card* | Put the card in, or check it's FAT32. The logs can come over USB instead ([section 6.1](#61-collect-the-logs)). |
| The status line's count of saved logs doesn't go up | The card is full, locked or missing: copy the logs off and delete them from the card. |
| The robot ends a driving test far from where the map shows | Check the spot's measurements, and the walls' names. |
| `collect` says *not the calibration program's log; left out* | A log from your competition code: that's fine, it's left out. |
| `collect` says a log is another robot's, and leaves it out | A session holds one robot's logs: collect each robot's into a session of its own. |
| `collect --usb` (or *Over USB…*) says it couldn't run `pros terminal` | Run it in the PROS terminal ([section 2](#pros)), or name the PROS CLI: `VEXSIM_PROS` set to its full path, or the whole command with `--command`. In the app, *PROS CLI* under *Toolchain* on the *Build* page. |
| `calibrate` says the session has no device check, free spin, push or driving runs | Run that test and collect its logs: the fit needs each of them. |
| `calibrate` says the session is one robot's and the config another's | Give the config of the robot the session ran on. |
| `calibrate` says the session's logs are from an older calibration program | It didn't tell the brain about blue and red cartridges, as programs from before December 26, 2026 didn't, so those motors' speeds are wrong in the logs. [Write it again](#41-make-it), put it on the robot, and run the session again, into a new folder. |
| `calibrate` says the session has logs of two programs | The logs it names are an older program's, and can't be fitted with the others. Leave them out ([section 6.1](#61-collect-the-logs)), or collect the newer ones into a session of their own. |
| `calibrate` says motors turned so many times what the lane's length takes in the push | The drive's gear ratio, wheel size or cartridges in the config aren't the robot's ([section 3.3](#33-the-wheels-and-the-motors)), or the robot wasn't pushed the whole lane. With the gear ratio or the wheel size put right, fit the same logs again. With another cartridge, make the program again, and run the session again. |
| `calibrate` stops at the device check | Fix what it says ([section 5.1](#51-device-check)), run the device check again, and collect. |
| `calibrate` can't find the field | Add `--field` and the field's config. |
| The held-out run doesn't match | See [section 7](#7-read-the-report-and-apply-it). |
| `check-auton` warns that the two tape marks are further from each other, or nearer, than those corners are | They're more than an inch off the robot's corners' spacing: measure again, and check which corners you marked ([section 3.2](#32-its-outline)). |
| `check-auton` warns that a log has no pose of its code's | Add `vexsim_log::pose` to the code ([section 8.1](#81-your-competition-code-logs-its-autonomous-once)): without it, only the end is compared. |
| `check-auton` can't find the routine | Name it: `--routine L_5P` (in the app, pick it under *Its routine*). |
| The check fails | See [section 8.5](#85-if-it-fails). |

---

## 12. The checklist
Print this section for the session (select it in your browser and print the selection, or copy it into a document).

**At home**
- [ ] The config: weight, outline, wheels, motors, CG and sensors; `vexsim validate-config` shows no errors
- [ ] The field's config checked against the field: walls named, size, elements
- [ ] The program made, built and uploaded to slot 8; the maps printed
- [ ] Old logs moved off the SD card, and the card in the brain

**At the field, before the first test**
- [ ] The elements in place, every game piece off the field
- [ ] Each wall labelled: -x, +x, -y, +y
- [ ] The push lane taped from map 5: the start line ____ in from the ____ wall, the end line ____ in past the start line
- [ ] A straight tape line for the IMU turns
- [ ] A charged battery in (80% or more), a second one charged
- [ ] The controller connected; the brain's status line says *SD card*

**The tests** (the menu says *done* after each)
- [ ] 1. Device check: *passed* (on its side, then flat)
- [ ] 2. Free spin (on its side)
- [ ] 3. IMU, still for 60 s (hands off)
- [ ] 4. IMU, 10 turns each way (count them; line it up exactly)
- [ ] 5. Push, each way (slowly, straight, front edge on the lines)
- [ ] Straight, spin, arc: 3 runs each (each run: measure the spot, then stand clear)
- [ ] Distance sweeps (and the slow spin, with tracking wheels)
- [ ] Only if you want them: the optional tests after *Drive mode* ([section 5.9](#59-the-optional-tests) first; write down the room's temperature for the heat log)

**After**
- [ ] `vexsim calibration collect calibration/DATE --from-card`
- [ ] `vexsim calibrate ROBOT.yaml calibration/DATE --field FIELD.yaml`: does the held-out run match?
- [ ] Read the report, then `--apply`
- [ ] The autonomous check: run it, tape two corners, measure them, `vexsim calibration check-auton ...`: passed?
