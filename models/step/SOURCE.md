# B-rep machine models (STEP)

Exact B-rep solids of the virtual machines, for front ends that draw or check the machine from
its real geometry (IntuiCAM's machining playback reads them from a checkout of this repo, via
`machines.json` → `step`). The Vismach meshes in `vismach/models/` are tessellations of the
same parts.

| Files | Source | Licence |
| --- | --- | --- |
| `modulathe_v2/parts/*.step` (75 files, one solid each) | The ModuLathe v2 FreeCAD parts (github.com/kachurovskiy/modulathe, `v2/freecad/*.FCStd` at 12fb197), each body written as STEP by Open CASCADE (OCP 8.0.1.1) offline, plus the parts added by IntuiCAM's `missing_parts_occt.py` (2026-12-12) | Upstream parts: ModuLathe by Maxim Kachurovskiy, MIT (see `THIRD_PARTY_NOTICES.md`). Parts built from standards by IntuiCAM: proprietary, see `LICENSE`. Each instance's `origin` in `manifest.json` names its source and licence. |
| `modulathe_v2/manifest.json` | IntuiCAM `tests/reference/machines/modulathe_v2/full_assembly_occt.json` (identical copy): every instance with its part, kinematic group, placement matrix (part frame to the ISO 841 machine-part frame) and Open CASCADE's volume and box | as above |
| `chuck125_vevor/chuck125_vevor.step` | The owner's VEVOR 125 mm three-jaw chuck (`klauw 125 vevor v4.step`, supplied by the repository owner 2026-12-11): body, three jaws, three jaw screws | Third-party model supplied by the owner; the repository is private. Do not publish it. |

Frame of the machine (`manifest.json`): ISO 841 / DIN 66217 lathe axes, +Z along the spindle
towards the tailstock, +X towards the cross slide, -Y up, z = 0 on the chuck jaw face. The
chuck file keeps its own frame: the axis along its z, the body's back at z = 0 and the jaw
tops at z = 83.3 (IntuiCAM `tests/reference/machines/modulathe_v2/chuck125_vevor_occt.json`).
