# ModuLathe v2 machine meshes

| Files | Source | Licence |
| --- | --- | --- |
| `bed.stl`, `head.stl`, `spindle.stl`, `chuck_body.stl`, `chuck_jaw_1..3.stl`, `carriage.stl`, `cross_slide.stl`, `toolpost.stl`, `tailstock_body.stl`, `tailstock_plate.stl` | Exported by IntuiCAM's native ModuLathe v2 machine model (`intuicam machine-model --machine modulathe-v2 --stl-dir D`, IntuiCAM branch `claude/project-thread-6bywhp`, exported 2026-12-11 14:01 UTC), binary STL in mm | MIT OR Apache-2.0 (IntuiCAM). The geometry follows Maxim Kachurovskiy's ModuLathe design (github.com/kachurovskiy/modulathe, MIT); see `THIRD_PARTY_NOTICES.md`. The 125 mm chuck is built from measured numbers in IntuiCAM, not from a third-party chuck model. |

Frame: ISO 841 / DIN 66217 lathe axes, +Z along the spindle towards the tailstock, +X
radial towards the cross slide, -Y up, z = 0 on the jaw face. Every part sits at the
upstream assembly's as-exported pose. `vismach/modulathe_v2_gui.py` moves the carriage
group so the tool tip is at machine zero (see its docstring). Bed, carriage, cross
slide, toolpost and tailstock are still simple boxes in this export.
