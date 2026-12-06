# linuxcnc-lathe-sim

Standalone, permissive (`MIT OR Apache-2.0`) virtual LinuxCNC 2.10 (`uspace`) CNC lathe simulation repository. Designed for headless CI verification, GUI/IPC integration testing (such as [IntuiCAM](https://github.com/niklasdathe/IntuiCAM) and `IntuiGUI`), and desktop visualization across **AXIS**, **QtDragon**, **Gmoccapy**, and **Vismach 3D**.

## Machine Profiles

1. **ModuLathe v2 (`configs/modulathe_v2/`)**
   - Metric 2-axis (`X Z`, `G21 G18 G7`) bench lathe with a manual quick-change toolpost (QCTP), 2000 rpm spindle, `X ∈ [-5, 131] mm`, `Z ∈ [-385, 15] mm`.
   - Kinematic bounds follow Maxim Kachurovskiy's open-hardware ModuLathe v2 spec (MIT); Vismach 3D model renders the 3-jaw chuck with clamped bar stock inside the jaws.
2. **6-Station Desktop Turret Lathe (`configs/desktop_turret/`)**
   - Compact parametric 6-station indexing disc turret lathe, 3000 rpm spindle, `X ∈ [-5, 63.58] mm`, `Z ∈ [-54.85, 15] mm`.
   - Uses `conv_sint_real` in `hal/turret_6station.hal` to drive the 6-station rotating Vismach 3D turret head (`-60° × station`) alongside clamped bar stock in the chuck jaws.

Each machine provides 4 composable `.ini` targets built with LinuxCNC `#INCLUDE`:
- `*_axis.ini` — Stock LinuxCNC AXIS GUI + Vismach 3D model
- `*_qtdragon.ini` — QtVCP `qtdragon_lathe` GUI + Vismach 3D model
- `*_gmoccapy.ini` — Gmoccapy lathe touchscreen UI + Vismach 3D model
- `*_headless.ini` — X11/OpenGL-free CI profile (`DISPLAY = dummy`)

## HAL Architecture (`hal/`)

| File | Responsibility |
| --- | --- |
| `core_xz_lathe.hal` | `trivkins coordinates=XZ`, `motmod`, X/Z position feedback, E-stop loopback, coolant pins |
| `sim_spindle_encoder.hal` | `limit2` inertia ramp, `sim_spindle` encoder (`revs`, `index-enable` for `G33`/`G76`), `near` at-speed (`rps` via `scale`) |
| `manual_toolchange.hal` | Non-blocking QCTP handshake & `conv_sint_real` station float for Vismach |
| `turret_6station.hal` | 6-station turret handshake & `conv_sint_real` station float |
| `probe_sim.hal` | `motion.probe-input` signal hook for `G38.2` datum probing |

## Quick Start

Run headless validation against a LinuxCNC 2.10 `uspace` tree (or inside `runner/Dockerfile`):

```sh
python3 runner/validate_configs.py --linuxcnc-dir /path/to/linuxcnc
```

Execute a single program via the headless runner (handles `#INCLUDE` expansion into a clean temp workspace):

```sh
python3 runner/run_headless.py \
  --ini configs/desktop_turret/desktop_turret_headless.ini \
  --ngc nc_files/02_g76_threading.ngc \
  --linuxcnc-dir /path/to/linuxcnc
```

Launch interactively with Vismach 3D (requires X11 / Wayland):

```sh
source /path/to/linuxcnc/scripts/rip-environment
linuxcnc configs/modulathe_v2/modulathe_v2_axis.ini
```

Feed directly into IntuiCAM CLI (resolves `#INCLUDE` directives automatically):

```sh
intuicam plan part.step --machine-ini configs/modulathe_v2/modulathe_v2_axis.ini
```

## License

Dual-licensed under **MIT OR Apache-2.0**. See `LICENSE-MIT`, `LICENSE-APACHE`, and `THIRD_PARTY_NOTICES.md`.
