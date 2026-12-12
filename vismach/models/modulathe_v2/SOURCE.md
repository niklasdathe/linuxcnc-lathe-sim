# ModuLathe v2 machine meshes

| Files | Source | Licence |
| --- | --- | --- |
| `<group>/*.stl` (77 upstream parts + 31 added) and `manifest.json` | IntuiCAM's export of the ModuLathe v2 FreeCAD assembly (kachurovskiy/modulathe at 12fb197, read with Open CASCADE OCP 8.0.1.1 offline; IntuiCAM branch `claude/project-thread-6bywhp` at f3adca1, 2026-12-11), binary STL in mm | Geometry: ModuLathe by Maxim Kachurovskiy, MIT License (github.com/kachurovskiy/modulathe); see `THIRD_PARTY_NOTICES.md`. Export tooling and the 125 mm chuck model (`spindle/chuck_*.stl`, built from measured numbers in IntuiCAM): proprietary, see `LICENSE`. |

Frame: ISO 841 / DIN 66217 lathe axes, +Z along the spindle towards the tailstock, +X
radial towards the cross slide, -Y up, z = 0 on the jaw face, at pose zero (tool-tip
reference at x = 0, z = 0: 20 mm outside `Toolpost60`'s -X face, in its chuck-side -Z
face; IntuiCAM issue #234 moved it there from the toolpost's Z centre line, so the
`carriage_z` and `cross_slide_x` STLs were moved 30 mm towards +Z, same tessellation;
their bounds match a fresh `intuicam machine-model --full --pose zero` export within 3 µm). `manifest.json` lists every instance with its group,
placement matrix and bounding box.

Groups: `static`, `spindle` (turns about Z), `carriage_z`, `cross_slide_x`, `tailstock`.

Added parts (32 instances, IntuiCAM `tests/reference/machines/modulathe_v2/
missing_parts_occt.py`, branch `feature/modulathe-missing-parts`, 2026-12-12; exported with
`intuicam machine-model --full --pose zero --chord 0.05`, the same tessellation as the
files above): parts the upstream assembly does not link. Each one's `origin` in
`manifest.json` gives its source, licence and placement. Upstream bodies and parts (MIT):
`cross_slide_x/NEMA23_X` (X stepper on HM10-57), `carriage_z/BallNut1204` (now mounted in
its housing), `static/Display_NX8048P050`, `ESP32_WROOM_1`, `HandwheelEncoder1/2`,
`PowerSupply48V`, `PowerSupply5V`, `CabinetLid`, `SpindleStopHolder`, `M12Nut_*` and
`M12Washer_*`. Built from standards (proprietary, see LICENSE): `static/M12Rod1..4` (DIN 976-1
M12), `static/SpindleBeltGT3_9` (Gates GT3 section), `tailstock/TailstockQuill`,
`LiveCentreMT2` (ISO 296 MT2, ISO 298 60° point) and `TailstockHandwheel` (estimated).

Kinematic groups and toolpost (IntuiCAM issue #260, 2026-12-12): the X screw `SFU1204_X`,
its supports `BF10` and `HM10_57` and the X motor `NEMA23_X` sit on the TopPlate's tapped
holes and ride in `cross_slide_x`; the X nut `BallNut1204` and its housing
`BallNutMount2M5` (bolted to the MiddlePlate) stand in `carriage_z`. `Toolpost60` (with its
blade) is bolted 40 mm further along +X on the TopPlate's M8 grid than upstream, so the
tool reaches the chuck. Pose zero follows the toolpost, so the toolpost's STL stays put and
the other `cross_slide_x` files moved 40 mm towards -X, the regrouped screw parts 10 mm and
the nut and its housing 30 mm towards -X: the same tessellation translated; their bounds
match a fresh `intuicam machine-model --full --pose zero --chord 0.05` export exactly.

Left out on purpose (listed in `manifest.json`): `cross_slide_x/ToolParting20` (a parting
blade reaching 32.5 mm past the tip reference) and `TurningToolSDJCR2020K11` (beside it on
the toolpost); the Vismach scene draws its own turning tool.
