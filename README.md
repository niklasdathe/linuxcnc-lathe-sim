# linuxcnc-lathe-sim

Standalone virtual LinuxCNC 2.10 (`uspace`) CNC lathe simulation repository. Designed for headless CI verification, GUI/IPC integration testing (such as [IntuiCAM](https://github.com/niklasdathe/IntuiCAM) and `IntuiGUI`), and desktop visualization across **AXIS**, **QtDragon**, **Gmoccapy**, and **Vismach 3D**.

![ModuLathe v2 in AXIS (left) and Vismach (right) after running nc_files/01_facing_and_od_turn.ngc](docs/images/modulathe-v2-axis-vismach.png)

*`configs/modulathe_v2/modulathe_v2_axis.ini` under Xvfb, LinuxCNC 2.10 `uspace` at the pinned commit, after
`nc_files/01_facing_and_od_turn.ngc` ran to the end. Vismach shows the full ModuLathe v2 assembly
(`VISMACH_SIZE=450`, default angle), tool trace in red.*

## Machine Profiles

`machines.json` is the machine index: it maps the IntuiCAM `MachineProfile` ids to the
headless ini of each machine (plus the GUI inis, tool table, tool-change style).

| IntuiCAM profile id | Config dir | Headless ini | X (radius) mm | Z mm | Max feed/rapid mm/s | Spindle rpm | Tool change | Vismach |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `bench-linuxcnc` | `configs/bench_linuxcnc/` | `bench_linuxcnc_headless.ini` | -5 .. 100 | -300 .. 30 | 50 | 2500 | manual QCTP | no |
| `modulathe-v2` | `configs/modulathe_v2/` | `modulathe_v2_headless.ini` | -5 .. 67 | -120 .. 280 | 50 | 2000 | manual QCTP | yes |
| `haas-desktop-lathe` | `configs/desktop_turret/` | `desktop_turret_headless.ini` | -5 .. 63.58 | -54.85 .. 15 | 41.667 | 3000 | 6-station turret | yes |
| `intui-lathe` | `configs/intui_lathe/` | `intui_lathe_headless.ini` | -35 .. 65 | -97.5 .. 160.5 | 166.667 | 3500 | 8-station turret | yes |
| `generic-fanuc` | `configs/generic_fanuc/` | `generic_fanuc_headless.ini` | -5 .. 160 | -500 .. 30 | 333.333 | 4000 | manual QCTP | no |

All five use `trivkins coordinates=XZ`, metric units, 500 mm/s^2 acceleration (Intui lathe: 2000), and ISO 841
axes (Z along the spindle, X radial). The limits, velocities, accelerations and spindle
speeds equal IntuiCAM's built-in machine profiles key by key (IntuiCAM's `linuxcnc_sim.rs` checks them against `generate_sim_ini`) (checked by
`tests/test_inis.py::test_profile_matches_intuicam_values`). `bench_linuxcnc` and
`generic_fanuc` have headless, AXIS, QtDragon and Gmoccapy inis but no Vismach model
(a ModuLathe model would be misleading for them); `modulathe_v2`, `desktop_turret` and `intui_lathe`
show the 3D Vismach model. The ModuLathe v2 model is the full ModuLathe assembly (exact solids in
`models/step/modulathe_v2/`, from the MIT ModuLathe FreeCAD files; see `models/step/SOURCE.md`), with the tool tip at machine zero on the stock's front face.

![The full ModuLathe v2 assembly in Vismach](docs/images/modulathe_v2_vismach_overview.png)

*The same run with `VISMACH_SIZE=800`: headstock with the Ø125 chuck, carriage and cross slide with the tool block and their stepper motors, tailstock with quill, live centre and handwheel.*

### Geometry: STEP only

Machines, chucks, tools and bars are STEP files (exact surfaces); there are no STL files. A small program,
`vismach/step_surfaces`, reads them with [solidcore](https://github.com/tangency-labs/solidcore), the kernel of SolidCraft, and
keeps the exact solids while a scene runs. OpenGL can only draw triangles, so the scene asks the program for them as finely as the
picture needs: at most a quarter of a pixel off the true surface, with the exact normal at every corner and the edges of the solid as
lines. A part seen larger is asked for again, finer. The triangles are never stored.

![The turret drawn from STL and from STEP](docs/images/step-closeup.png)

Build the program once ([Rust](https://rustup.rs), about 15 minutes for the kernel the first time):

```sh
cd vismach/step_surfaces && cargo build --release
```

The first start reads the STEP files (the Intui lathe 4 s, the ModuLathe 10 s on four cores). The solids are then kept in solidcore's own
format in the user's cache folder (`INTUI_CACHE`, by default `~/.cache/intui/breps`), and later starts take under a second. A changed STEP
file or a newer kernel is read again by itself; the folder can be deleted at any time.

`STEP_SURFACES` names the program when it stands elsewhere. `VISMACH_PART=part.step` shows a finished part in the chuck instead of
the bar: its axis on Z, its finished front face at z = 0.

### Intui lathe

`intui-lathe` is the owner's own machine ([IntuiLATHE](https://github.com/niklasdathe/IntuiLATHE)): StepperOnline A6
servo (1500 W, 4.78 Nm at 3000 rpm) on a 1.5:1 belt, less 10 % for its oil seal (maker's manual), so 6.13 Nm at the spindle up to 2000 rpm and 1.28 kW from there to
the chuck's 3500 rpm (5 % belt loss assumed). LinuxCNC itself limits only the speed; the load on the motor is estimated
here (see *Spindle load* below). Travel, rapids (10 m/min), accelerations
(2 m/s²) and the spindle ramp (2000 rpm/s) come from IntuiLATHE `mechanics/design/motion.json`, where they are calculated
against the chosen motors and screws. Nothing is measured.

The tool table is the lathe's own standard set (IntuiLATHE `mechanics/params/tools.yaml`, 0.3.0): seven tools, T2 for the free station and nineteen swap parts.
`P` is the station. A swap part has its own number and the station of the tool it replaces, so `T6 M6`, `T11 M6` does not turn the
disc: the drill is changed by hand, and the program has to stop for it (IntuiCAM posts that stop).

![Spindle torque and power limits](docs/images/intui-lathe-spindle.png)

![Four tools of the lathe's own set in AXIS](docs/images/issues/43/axis-own-tools.png)

#### 3D model

![AXIS and the Intui lathe in Vismach after T3 M6](docs/images/intui-lathe-axis-vismach.png)

The GUI inis open the machine in Vismach: 71 parts exported from the lathe's own CAD (`vismach/models/intui_lathe/`, see its
`SOURCE.md` for how to export it again). Slides, spindle and turret follow LinuxCNC; the disc lifts and turns with the simulated
turret. The bar is fixed, the tailstock stands where its position input says, and the lid is hidden (`VISMACH_LID=1` shows it). `manifest.json` lists the
moving groups for other programs, such as IntuiCAM. `machines.json` names the folder under `exported`. Tried with AXIS; the
QtDragon and Gmoccapy inis load the same model but were not started.

#### Turret

`M6` runs the sequence of the designed turret (IntuiLATHE `mechanics/turret`, one stepper motor): lift 2.8 mm, turn in one
direction, reverse, clamp. It takes 7.3 s to the next station; the design calculation says 7.0 s without the motor's ramps, and
9.9 s for seven stations. The station is the tool's pocket (`P`) in the tool table.

![Power-up and tool change of the turret](docs/images/intui-turret-sequence.png)

- **Power-up.** The sensors see that the disc is seated, not that it is clamped. So after every start the motor tightens once, 13.6
  turns in 2.7 s, before motion is allowed. If power failed while the disc was being clamped, this finishes it
  (try it with `[TURRET_SIM]START_RELAXED = 0.265`). The headless runners wait for it before they start the program.
- **Safe X.** The disc turns only at machine X ≥ 52 mm (`[TURRET]SAFE_X`). The headless ini has no tool-change position, so the
  program has to move there itself (`G53 G0 X60` with `G8`); the GUI inis move to X 60 Z 120 on every `M6`.
- **Faults** end the program with an operator message: X not safe, no such station, disc did not lift, wrong station, disc not
  seated, change interrupted. While the disc is loose, G-code motion is held (`motion.feed-inhibit`); jogging still works.
- **Homing** after such a fault, or after a power loss with the disc lifted: move X clear and press *Home turret* in AXIS, or set
  `turret.home` with `halcmd`. An `M6` without a tool-change position homes by itself first.
- **Try the faults** with `halcmd setp turret-sim.jam 1`, `turret-sim.slip 1` (stations) or `turret-sim.chip 0.4` (mm), and
  a power loss with `[TURRET_SIM]START_LIFTED = 1`.

`hal/intui_turret.py` is the sequence and sees only what the real machine will offer (station, seated, motor position).
`hal/intui_turret_sim.py` is the simulated mechanism. Nothing is measured: the turret is not built.

![A chip in the seat: AXIS shows the fault, motion is held](docs/images/issues/40/axis-chip-fault.png)

Notes:
- `*_headless.ini` carries no `[EMCIO] TOOL_CHANGE_POSITION` (IntuiCAM profiles have none, and
  LinuxCNC rapids to it on every `M6`). The GUI inis add it through `toolchange_gui.inc`.
- AXIS inis load `nc_files/01_facing_and_od_turn.ngc` on start (`OPEN_FILE`), the Intui lathe
  `nc_files/intui_lathe/turret_demo.ngc`, which uses its own tools.
- Vismach camera: `VISMACH_SIZE`, `VISMACH_LAT`, `VISMACH_LON` environment variables override the
  defaults (ModuLathe v2: 600, 30, 20, a view from above; Intui lathe: 560, 20, 0); the spindle is drawn horizontally with the chuck on the left.

Each machine provides 4 composable `.ini` targets built with LinuxCNC `#INCLUDE`:
- `*_axis.ini` - stock LinuxCNC AXIS GUI (+ Vismach 3D model where available)
- `*_qtdragon.ini` - QtVCP `qtdragon_lathe` GUI
- `*_gmoccapy.ini` - Gmoccapy lathe touchscreen UI
- `*_headless.ini` - X11/OpenGL-free CI profile (`DISPLAY = dummy`)

#### Bar stop

`T9` in station 5 is a stop to pull the bar out against (IntuiLATHE #199, a design). `nc_files/intui_lathe/bar_stop_demo.ngc` is
started twice, because on the real lathe an open lid switches the drives off, and that ends a program:

1. The first start brings the stop to the bar's front and ends. Unlock and open the lid, pull the bar, clamp it, shut the lid,
   switch on again if the lathe is off.
2. The second start finds the stop at the bar, backs it off and turns.

A hard pull can push the slide of the real lathe, its motor has no brake. The position is read back from the drive, so the second
start sees it: above 0.05 mm (our choice) it refuses and says how far.

IntuiCAM's programs for this lathe end in the same way wherever the lid has to be opened: for the bar stop
(`nc_files/intuicam/collar_shaft_intui_bar_stop.ngc`), a tool changed by hand and the tailstock. They write down the step they have
reached and go on from it. `runner/run_sim.py --starts 3` runs three starts of one and moves the tailstock between them as the
program says.

![A shaft made in three starts](docs/images/issues/intuicam-lid-steps/three-starts.png)

![Z at the second start: refused after a push of 0.5 mm, goes on at 0.02 mm](docs/images/issues/bar-stop-second-start.png)

#### Spindle load

`hal/spindle_load.py` keeps a turned profile of the bar in the chuck, takes away what the tool passes over and works out the
torque with Kienzle's law. The motor holds its speed up to the rated torque for ever, trips the drive after a while above it, and
loses speed above three times the rated torque. A tripped drive switches the machine off (`spindle.0.amp-fault-in`).

![1.5 mm deep at 0.25 mm per turn: 233 % of what the motor holds](docs/images/issues/37/axis-overload.png)

- **Give it a bar first**, otherwise the load stays 0: stock diameter and length in the AXIS panel, `[STOCK]` in the ini, or
  `run_sim.py --stock-diameter 40 --stock-length 60`, whose JSON then has `spindle_load_peak_percent`. Every program start
  puts in a new bar. X 0 of the program must be the spindle axis.
- **Try it:** `nc_files/intui_lathe/overload_demo.ngc` on a D40 bar.
- **Pins** for other screens: `spindle-load.percent`, `.torque`, `.rated`, `.overload` (trip counter, %), `.slip` (rpm lost), `.fault`.
- **Other bars and blades:** the default is steel C45 with the blade T3 (`KC11`, `MC`, `GROOVE_TOOLS` in `[SPINDLE_LOAD]`). For another
  bar give `run_sim.py` its cutting force values, for another tool table its blades: brass (ISCAR, VDI 3323 group 27) is
  `--stock-kc11 700 --stock-mc 0.27`, a 3 mm blade in T7 `--blades 7:3`. IntuiCAM knows both for every job.

  ![The same cuts in steel and brass, and parting with and without a blade](docs/images/issues/49/load-by-material.png)

- **Edges:** the tool table gives them, counted from Z+: `I` the edge that leads along Z, `J` the one that trails. A 93° tool with
  a 55° insert is `I87 J32`, a blade `I90 J0`; a tool without them carries no load. `D` of a drill (`Q0`) is its diameter, and
  its hole is taken out of the bar. IntuiCAM writes all of them.

  ![Load of the collar shaft before and after the edges count](docs/images/issues/sloping-cuts/collar-shaft-load.png)

- **Not estimated:** threads, drills and wear. The bar's own inertia is that of steel; it counts only while the speed drops.
  The time to trip is **assumed** (2 s at peak torque); the maker's curve for this motor is not known here. After a trip, wait a second and switch the machine on again.

### Tailstock of the Intui lathe

It is slid along its rail by hand and has no sensor, so its place is an input: `tailstock.position`, the front of its head on the
scale of the rail in mm from the spindle nose (190 to 440, parked at 440), and `tailstock.quill`, how far the quill stands out
(4 to 32). In AXIS both are fields of the side panel. `hal/tailstock.py` works out the room left to the turret and switches the
machine off when the turret disc meets the quill or the head, or the X slide the column. The tools and the work are not checked.
The runners do what the operator does: at each `M0` they put it where the program's comments say
(`SLIDE THE TAILSTOCK TO 244. ON ITS SCALE`, as IntuiCAM posts them) and report the least room as `tailstock_room_mm`.

![A shaft in the tailstock: parked, at 244, and 15 mm too near](docs/images/tailstock-place.png)

### Lid of the Intui lathe

The lid has a cheap electric latch with a contact and a magnet sensor (IntuiLATHE `mechanics/docs/safety.md`). `hal/lid_lock.py` is
the control's side, `hal/lid_sim.py` plays latch, sensors and hinge. In AXIS: `Unlock`, then `Lift lid`.

- **The latch opens only when the chuck stands:** encoder and drive must both say so, the slides stand and no program runs.
- **Lid not shut: nothing moves.** Whatever is started then is ended, so shutting the lid never starts anything. The
  lathe stays switched on and homed. At an `M0` the lid may be opened and shut, and the program goes on with cycle start.
- **Both sensors must change each time the lid opens.** One that does not has been tricked or is broken: emergency stop until a
  later opening shows both change. Both tricked at once are found only at the next opening.
- **Torn open or stop button in:** emergency stop.
- **Tricks to try** (`halcmd setp`): `lid-sim.taped-magnet`, `.bridge`, `.force`, `.encoder-dead`, `.drive-lies`.
- **After switching on**, `[LID] TEST_AT_START = 1` asks to unlock and shut the lid once, which tries both sensors. The real lathe
  must have 1; the simulator has 0 so that programs run unattended.
- **Pins** for other screens: `lid.ask`, `lid.stop`, `lid.shut`, `lid.state` (0 shut, 1 waits for the chuck, 2 latch open, 3 open,
  4 sensors to be tried, 5 sensor fault, 6 stop button, 7 came open by itself).

![Asked at 3500 rpm, it opens once the chuck stands](docs/images/issues/lid/lid-opens-when-the-chuck-stands.png)

### Manual machining with the hand wheel of the Intui lathe

A switch beside the wheel picks X, off or Z. `hal/hand_wheel.py` stands between the wheel and LinuxCNC's wheel jogging and hands on only
way that is safe, so nothing has to be stopped in time; if it dies, nothing moves. In AXIS it is the page *Hand wheel* beside the picture:
switch on *Manual machining*, enter the bar, press *New bar*. **Every limit is chosen, none was tried on metal.**

- **Known to the safe mode:** ends of the travel, chuck with jaws, tailstock with quill and centre, turret disc and slide, the shape of
  each tool (`hal/intui_tools.json`, written from IntuiLATHE's list by `runner/hand_tools.py`) and of all that can stand beside it, the
  bar as the wheel has turned it, and the spindle motor.
- **It refuses** to touch the bar with the spindle stopped or backwards, with the holder, or with a tool or direction that cannot cut; a
  cut deeper than `[WHEEL] DEPTH`; a spindle too fast for the tool; a cut that needs more torque than the motor holds or bends the bar.
- **In the cut** the slide goes no faster than the feed allows. Way that the wheel is ahead is dropped. Backing out is always free.
- **Meanwhile** programs, typed moves and keyboard jogs are held; spindle and tool changes work.
- **After the lid was open** the bar must be entered again, or confirmed with *Same bar*, which keeps its turned shape.
- **Programs in between**, typed moves and keyboard jogs are followed: what they turned off the bar is known afterwards. If a part was
  cut off, a standing bar was run into, or a tool of unknown shape came near the bar, the bar must be entered again.
- **After a restart** of LinuxCNC the turned shape is still there (`hand_wheel_bar.json` beside `sim.var`). *Same bar* takes it back.
- **Not seen:** a wrong bar or tailstock entry, how firmly the chuck holds, wear, another tool in the station than the table says.

`wheel.state` says what holds the wheel, `wheel.limit` the value to it:

| | | | |
| --- | --- | --- | --- |
| 0 free | 5 end of travel | 10 too deep (mm) | 15 measured load too high (%) |
| 1 manual machining off | 6 chuck | 11 spindle too fast (rpm) | 16 feed kept down (mm per turn) |
| 2 not ready: machine off, not homed, lid open, program | 7 tailstock | 12 holder or turret at the bar | 17 at the centre |
| 3 no bar entered | 8 a tool beside this one | 13 this tool cannot cut so | 18 cut too heavy |
| 4 tool unknown or not measured | 9 spindle stopped or backwards | 14 bar too long for its diameter (mm) | |

![Stops before bar, jaws and tailstock; load of a cut](docs/images/issues/hand-wheel/stops.png)

## The real lathe: Mesa 7C81 on a Raspberry Pi 5 (`configs/intui_lathe_7c81/`)

The real Intui lathe is controlled by a Raspberry Pi 5 with a Mesa 7C81 on its pin header (choice, wiring list and cost: IntuiLATHE
`mechanics/docs/control-board.md`). An interface board between them and the lathe is not designed yet. **Nothing is built yet.** Every
value is read in a manual, calculated or chosen.

| ini | What it runs |
| --- | --- |
| `intui_lathe_7c81_axis.ini` | the real lathe with LinuxCNC AXIS: needs the Pi with its board |
| `intui_lathe_7c81_bench_axis.ini` | the same HAL file against a stand-in for the board: `python3 runner/bench.py` |
| `intui_lathe_7c81_bench.ini` | the stand-in without a window, for tests |

- **LinuxCNC's own driver** `hm2_spix` runs unchanged. On the bench its SPI port (`hal/spidev_bench.c`) leads to `hal/mesa_7c81_sim.py`,
  which answers like the board, with servo drives, contactors, lid and turret behind it (`hal/a6_drive_sim.py`).
- **The bench keeps LinuxCNC's time:** its slides, spindle and drives go on with LinuxCNC's servo cycles, so a computer that is busy
  for a moment causes no following error. The board's watchdog and the RS485 bus run on the real clock.
- **The board** needs Mesa's configuration 5ABOBX3. On the Pi 5 the kernel's own SPI driver must be off: hm2_spix(9), notes.
- **RS485** goes through a USB adapter (`[BUS] PORT`), read by `hal/drive_bus.py`. Mesa's supplied configurations have no plain serial port.
- **No homing switches.** The drives keep their position with a battery. After switching on and after every opening of the lid,
  `hal/drive_power.py` closes the contactors, waits until the drives answer (about 6 s), reads both positions over RS485 and hands them
  to LinuxCNC. *Home All* then moves nothing.
- **Lost steps** at standstill, a silent drive, a dead spindle encoder, a welded contactor or a stuck stop contact switch the lathe off
  with a message.
- **Hand wheel:** as in the simulator, with four counts per click. A tool whose offset does not fit its shape is refused.
- **What the bench cannot show:** timing on a real Raspberry Pi, noise, and whether the real drives do what their manual says.

Putting the lathe into service: set the station number of each drive (`C0A.00`: X 1, Z 2, spindle 3), absolute mode (`C00.07`
= 1) and the values named in `machine.inc`. Then bring each slide to a known place, read `X encoder` and `Z encoder` in the side
panel, and add the shown value less the true one to `[DRIVES] X_ZERO` and `Z_ZERO`. Homing stays locked while a position lies
outside the travel.

![Drives starting, then a program on the bench](docs/images/issues/board/axis-on-the-bench.png)

## HAL Architecture (`hal/`)

| File | Responsibility |
| --- | --- |
| `core_xz_lathe.hal` | `trivkins coordinates=XZ`, `motmod`, X/Z position feedback, E-stop loopback, coolant pins |
| `sim_spindle_encoder.hal` | `limit2` inertia ramp, `sim_spindle` encoder (`revs`, `index-enable` for `G33`/`G76`), `near` at-speed (`rps` via `scale`) |
| `manual_toolchange.hal` | Non-blocking QCTP handshake & `conv_sint_real` station float for Vismach |
| `intui_turret.hal` | Intui lathe's turret: sequence (`intui_turret.py`), motor (`simple_tp`) and simulated mechanism (`intui_turret_sim.py`) |
| `tailstock.hal` | Intui lathe's tailstock (`tailstock.py`): its position as an input, off when the turret meets it |
| `lid_lock.hal` | Intui lathe's lid: latch, sensors and stop button (`lid_lock.py`), simulated latch and hinge (`lid_sim.py`), inhibits and emergency stop |
| `intui_7c81.hal` | The real Intui lathe on its Mesa 7C81: axes, spindle, turret, lid, RS485 (`drive_bus.py`), mains of the drives (`drive_power.py`) |
| `bench_7c81.hal` | Stand-in for that board and what is wired to it (`mesa_7c81_sim.py`, `a6_drive_sim.py`) |
| `spindle_load.hal` | Intui lathe's motor load from the cut (`spindle_load.py`), drop of speed and drive fault |
| `turret_6station.hal` | 6-station turret handshake & `conv_sint_real` station float |
| `probe_sim.hal` | `motion.probe-input` signal hook for `G38.2` datum probing |
| `touch_cup_sim.py` | Simulated touch switch in the chuck with a turned cup, for setting tools with `G38.2`: tools are flat shapes with their true offsets; loaded by `run_sim.py --touch-cup cup.json` only |
| `trace.hal` | Servo-rate run trace (`sampler` + `halsampler`): X, Z, spindle revs, commanded rpm, speed, tool, program line, motion type, in-position; loaded by `run_sim.py --trace` only |

## Quick Start

All commands need a built LinuxCNC 2.10 `uspace` tree (`LINUXCNC_DIR`, run-in-place) and
`LD_LIBRARY_PATH=$LINUXCNC_DIR/lib`. Containers that run as root also need
`RTAPI_UID=<uid>` (the runners set `65534` by default): `rtapi_app` refuses to run as root.
The Python used must be the one LinuxCNC was built against (`import linuxcnc`).

### Runners (`runner/`)

```sh
# Validate every ini (inivar), rs274 on the samples, live runs on all five headless inis
python3 runner/validate_configs.py --linuxcnc-dir $LINUXCNC_DIR

# Simple headless run: JSON {ok, errors, messages, tools_seen, bounds}
python3 runner/run_headless.py --ini configs/desktop_turret/desktop_turret_headless.ini \
  --ngc nc_files/02_g76_threading.ngc --linuxcnc-dir $LINUXCNC_DIR

# IntuiCAM-compatible runner (CLI and JSON are what IntuiCAM's linuxcnc_sim.rs consumes)
python3 runner/run_sim.py --linuxcnc-dir $LINUXCNC_DIR \
  --ini configs/bench_linuxcnc/bench_linuxcnc_headless.ini --ngc part.ngc --tool-table tool.tbl \
  --g54-x 20 --g54-z -100 [--g55-x 20 --g55-z -80] --feed-override 1.0 --timeout 120 \
  [--probe-z-le -60 | --probe-x-le 20 | --probe-always 0|1 | --touch-cup cup.json]

# ini values through LinuxCNC's own inivar (JSON)
python3 runner/read_ini.py --linuxcnc-dir $LINUXCNC_DIR --ini configs/modulathe_v2/modulathe_v2_headless.ini
```

`run_sim.py` prints one JSON object: `ok, timed_out, soft_limit_error, errors, messages, m00_pauses,
tools_seen, g54_offset_mm, g55_offset_mm, observed_{x,z}_{min,max}_mm, motion_elapsed_s, program_elapsed_s,
peak_vel_mm_s, probe_tripped, probed_position_mm, linuxcnc_returncode` (X is machine radius in mm).
An unknown flag is an error (exit code 2, usage on stderr, no JSON), so a mistyped offset or probe flag
cannot run a different setup unnoticed.
Both runners flatten `#INCLUDE`s with `run_headless.stage_headless_ini`, which also swaps the
display for the driver and (for `--probe-*` and `--touch-cup`) replaces `hal/probe_sim.hal`. Use them from IntuiCAM
by pointing its tests at `runner/run_sim.py` / `runner/read_ini.py` and `machines.json`.

### Run traces (`--trace`)

`run_sim.py --trace run.csv` records the program at the servo rate (`[EMCMOT]SERVO_PERIOD`,
1 ms) with LinuxCNC's own `sampler`/`halsampler` (`hal/trace.hal`). The sampler is enabled
only while the program runs. The CSV columns are `sample, t_s, x_mm, z_mm, spindle_revs,
spindle_deg, spindle_rpm, vel_mm_s, tool, line, motion_type, in_position` (machine
coordinates, X radius; `line` is `motion.program-line`; `t_s` is machine time). The JSON gains
`trace_path, trace_rows, trace_dropped, trace_overruns, servo_period_s`. Feed override shortens
wall time without thinning the trace.

```sh
# canonical path of the same program from LinuxCNC's own interpreter, then the comparison
python3 runner/trace_check.py --canon prog.canon --trace run.csv     # JSON: deviations, corner misses
python3 runner/trace_plot.py  --canon prog.canon --trace run.csv --out run.png   # needs matplotlib
```

`trace_check.run_rs274()` writes `prog.canon` (it numbers the program's lines with N words so the
canon names its program line). `trace_check.py` reports the largest distance of any sample from
the canonical path, per move kind, and how far the trace misses each corner of the path.
Measured on the sample programs at 100 % feed: without a `G64 P` tolerance LinuxCNC's blending
cuts 90° corners by about 25 µm; with `G64 P0.001` every sample stays within 2 µm
(`tests/test_trace.py`).

**Vismach pose read-back** (closed-loop phase C1). `runner/vismach_poses.py` runs LinuxCNC's own
`vismach.py` scene classes on the ModuLathe v2 scene, or with `--machine intui-lathe` on the Intui lathe (no GUI; a hidden OpenGL window through
GLFW or GLUT) and writes, for a 5 × 4 grid over the soft limits and for sampled rows of a trace,
where the tool tip and three corners of one part per group end up in the machine frame.
IntuiCAM drives its machine twin from the same rows and must agree within 0.01 mm.

```sh
Xvfb :99 & DISPLAY=:99 python3 runner/vismach_poses.py --vismach $LINUXCNC_DIR/lib/python/vismach.py \
    --trace run.csv --rows 25 --out poses.json       # needs PyOpenGL (+ glfw or freeglut), libGLU
```

### Interactive GUI (AXIS + Vismach)

```sh
source $LINUXCNC_DIR/scripts/rip-environment
linuxcnc configs/modulathe_v2/modulathe_v2_axis.ini      # or desktop_turret/desktop_turret_axis.ini
```

Needs `python3-numpy python3-cairo python3-gi-cairo python3-opengl python3-tk xfonts-base`
and a LinuxCNC built with the GUI. Under Xvfb: `Xvfb :99 -screen 0 1600x1000x24 &`, `DISPLAY=:99`.

### IntuiCAM CLI

```sh
intuicam plan part.step --machine modulathe-v2 --machine-ini configs/modulathe_v2/modulathe_v2_headless.ini
```

## Tests (`tests/`, pytest)

```sh
LINUXCNC_DIR=/path/to/linuxcnc LD_LIBRARY_PATH=$LINUXCNC_DIR/lib python3 -m pytest tests -v
```

Without `LINUXCNC_DIR` the live tests skip with that reason; the static ones still run.
Each test names its outside authority in a comment (project rule: tests are anchored to a
standard, a closed form, the LinuxCNC documentation, or a known implementation).

| File | What it verifies | Reference |
| --- | --- | --- |
| `test_inis.py` | 5 machines in `machines.json`; 23 inis expand; `bin/inivar` returns the `machine.inc` limits/velocities/accels/spindle on raw and flattened inis; values equal IntuiCAM's profile inis; headless inis have no park move | LinuxCNC INI docs (`#INCLUDE`, `[AXIS_n]`, `[JOINT_n]`), IntuiCAM profile inis |
| `test_motion.py` | final position = end point + G54 offset (G8 radius and G7 diameter); G2/G3 arc envelope = closed-form arc bounding box (5 arcs); a move 0.01 mm outside each soft limit is rejected and 0.01 mm inside passes; rest-to-rest time = `d/v+v/a` or `2*sqrt(d/a)` within 3 % + 15 ms | ISO 6983 / LinuxCNC G-code docs (G10 L2, G7, G2/G3, G18), closed forms |
| `test_toolchange.py` | `T n M6` sequences: tool in spindle and `tool-station-real` follow the commanded order on manual QCTP and the 6-station turret | LinuxCNC G-code (T/M6) and iocontrol docs |
| `test_intui_turret.py` | Intui turret: change times for 1 to 7 stations, order of the phases, one direction of turning, homing after power loss, every fault, pocket = station; the logic without LinuxCNC and the same live | IntuiLATHE `turret/calc.py` closed form and README; LinuxCNC iocontrol, motion and tool table docs; behaviour after a fault: regression only |
| `test_tailstock.py` | Tailstock: sizes, room to turret and slide, orders at the stops; live: off when the turret meets it, the stops move it | the lathe's solids (`vismach/models/intui_lathe`), closed form, LinuxCNC motion docs |
| `test_lid.py` | Lid: locked until encoder and drive say the chuck stands, nothing starts while it is open or by shutting it, taped magnet, bridged wires, try after switching on, torn open, stop button; the logic alone and live | ISO 14119, ISO 12100 (clauses unverified), IntuiLATHE `docs/safety.md`, LinuxCNC motion and iocontrol docs; times: regression only |
| `test_hand_wheel.py` | Hand wheel and its safe mode: no tool in no place reaches chuck, tailstock, turret or bar, cuts within depth, feed, torque and bend, nothing else moves meanwhile; the logic alone and live | IntuiLATHE's sizes and closed form, Kienzle, beam formulas, LinuxCNC motion(9); the limits: regression only |
| `test_board.py` | The real lathe's configuration with LinuxCNC's board driver on the bench: positions read back after switching on and after the lid was open, speeds, G33 pitch and start, tool change, stop button, welded contactor, lost steps, hand wheel, slow start, busy computer, late answer on the bus; the stand-in and the logic alone | hostmot2, hm2_eth and hm2_modbus man pages, Mesa's register map, A6-RS manual, Modbus V1.02, ISO 13849-1 and IEC 60204-1 (from memory, unverified); waiting times: regression only |
| `test_spindle_load.py` | Torque of turning, facing, boring and parting; energy of a pass; depths the motor holds; rated curve; live: steady pass, trip, drop of speed, no load for threads or without stock, `run_sim.py` key and its options for bar and blades | Kienzle's law, Sandvik power formula, Pappus, IntuiLATHE `design/README.md`, IntuiCAM profile; trip time: regression only |
| `test_threading.py` | G33: dZ/drev = pitch within 1 % and total revs = travel/pitch; G76: pass count from the documented depth law `J*n^(1/R)` (+H spring passes), pitch within 2 % | LinuxCNC G33/G76 docs, ISO 68-1/261 |
| `test_touch_cup.py` | The simulated cup closes where flat tools of known shape touch it (closed form), and `G38.2` stops there in LinuxCNC | plane geometry; LinuxCNC G38.x docs |
| `test_probe.py` | G38.2 contact: #5070=1, #5061/#5063 = trip point in work coordinates (runner HAL probe and repo `probe_sim.hal`); G7 radial result; G38.2 miss = error, G38.3 miss = no error and #5070=0, already tripped = error | LinuxCNC G38.x docs |
| `test_runner_contract.py` | `run_sim.py`/`read_ini.py` JSON keys IntuiCAM deserialises, soft-limit flag, `run_headless.py` still works | IntuiCAM `linuxcnc_sim.rs` structs |
| `test_trace.py` | trace format and gap counting; canonical arcs, corners and tool offsets against closed forms; recorded traces replayed against recorded rs274 canon (no LinuxCNC needed); live: rs274 output equals the recorded canon, every sample of the six programs with `G64 P0.001` within 2 µm of the canonical path and every corner passed within 2 µm, no dropped samples, rows = machine time; plain `G64` (no P) misses corners by > 20 µm, measured live | rs274 canonical path (NIST IR 6556 canonical functions), LinuxCNC `G64 P` docs, closed forms |
| `test_vismach_poses.py` | The Vismach scenes of the ModuLathe and the Intui lathe put tool tip, slides, spindle and turret where the axis positions say | closed-form transforms, LinuxCNC's own `vismach.py` |
| `test_intui_model.py` | Intui lathe's meshes: every file listed and triangle counts right, chuck and jaws on the spindle axis, tool tip at the reference, disc size, machine width | sizes in IntuiLATHE's `mechanics/params/` and requirement R20 |
| `test_intuicam_programs.py` | three IntuiCAM-posted programs (`nc_files/intuicam/`) run clean, no soft-limit error, tool order = program `T` words, X/Z envelope within stock/part bounds | IntuiCAM output; bounds in `nc_files/intuicam/SOURCE.md` |

## Share of the product vision

The [product vision](https://github.com/niklasdathe/IntuiDATHE/blob/main/docs/vision.md) wants a lathe that measures, corrects and goes on after a stop. That
can only be tested here if the virtual lathe is not perfect: tools that cut beside the mark, wear,
bending, heat, a power cut in the middle ([#103](https://github.com/niklasdathe/linuxcnc-lathe-sim/issues/103)). Switched off by default, so that the
recorded runs of IntuiCAM and IntuiGUI stay as they are.

![Measure while there is still material to cut](https://raw.githubusercontent.com/niklasdathe/IntuiDATHE/main/docs/images/vision/correct.png)

## License

Proprietary, all rights reserved: see [`LICENSE`](LICENSE). No permission is given to use, copy,
modify or distribute this repository without the copyright holder's written permission.
Versions published before 12 December 2026 under MIT OR Apache-2.0 stay available under those
terms. Third-party material (the ModuLathe v2 geometry, MIT) keeps its own licence: see
[`THIRD_PARTY_NOTICES.md`](THIRD_PARTY_NOTICES.md).
