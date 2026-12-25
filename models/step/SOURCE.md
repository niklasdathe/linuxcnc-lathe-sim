# B-rep machine models (STEP)

Exact B-rep solids of the virtual machines, for front ends that draw or check the machine from
its real geometry: the Vismach scene of the ModuLathe (`vismach/modulathe_v2_gui.py`) and IntuiCAM
(3D check and machining playback, from a checkout of this repo via `machines.json` → `step`).

| Files | Source | Licence |
| --- | --- | --- |
| `modulathe_v2/parts/*.step` (75 files, one solid each) | The ModuLathe v2 FreeCAD parts (github.com/kachurovskiy/modulathe, `v2/freecad/*.FCStd` at 12fb197), each body written as STEP by Open CASCADE (OCP 8.0.1.1) offline, plus the parts added by IntuiCAM's `missing_parts_occt.py` (2026-12-12) | Upstream parts: ModuLathe by Maxim Kachurovskiy, MIT (see `THIRD_PARTY_NOTICES.md`). Parts built from standards by IntuiCAM: proprietary, see `LICENSE`. Each instance's `origin` in `manifest.json` names its source and licence. |
| `modulathe_v2/manifest.json` | IntuiCAM `tests/reference/machines/modulathe_v2/full_assembly_occt.json` (identical copy): every instance with its part, kinematic group, placement matrix (part frame to the ISO 841 machine-part frame) and Open CASCADE's volume and box | as above |
| `modulathe_v2/chuck/*.step` | The chuck the Vismach scene shows: body and three jaws on a 30 mm bar, IntuiCAM's own model built from measured numbers (`intuicam_io::machine_model`, 2026-12-25), in the machine's frame | Proprietary, see `LICENSE` |
| `chuck125_vevor/chuck125_vevor.step` | The owner's VEVOR 125 mm three-jaw chuck (`klauw 125 vevor v4.step`, supplied by the repository owner 2026-12-11): body, three jaws, three jaw screws | Third-party model supplied by the owner; the repository is private. Do not publish it. |

Frame of the machine (`manifest.json`): ISO 841 / DIN 66217 lathe axes, +Z along the spindle
towards the tailstock, +X towards the cross slide, -Y up, z = 0 on the chuck jaw face. The
chuck file keeps its own frame: the axis along its z, the body's back at z = 0 and the jaw
tops at z = 83.3 (IntuiCAM `tests/reference/machines/modulathe_v2/chuck125_vevor_occt.json`).

Pose zero: the slides moved so that the tool-tip reference is at x = 0, z = 0: 20 mm outside `Toolpost60`'s -X face, in
its chuck-side -Z face (IntuiCAM issue #234). The X screw `SFU1204_X`, its supports `BF10` and `HM10_57` and the X
motor `NEMA23_X` ride in `cross_slide_x`; the X nut `BallNut1204` and its housing `BallNutMount2M5` stand in
`carriage_z`. `Toolpost60` is bolted 40 mm further along +X on the TopPlate's M8 grid than upstream, so the tool
reaches the chuck (IntuiCAM issue #260).

The Vismach scene and the 3D check leave out `ToolParting20` (a parting blade reaching 32.5 mm past the tip reference)
and `TurningToolSDJCR2020K11` (beside it on the toolpost): they draw the program's tool.
