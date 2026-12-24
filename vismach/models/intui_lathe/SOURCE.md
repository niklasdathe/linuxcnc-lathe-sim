# Intui lathe machine meshes

| Files | Source | Licence |
| --- | --- | --- |
| `<group>/*.stl` (68 parts) and `manifest.json` | The machine's own CAD: IntuiLATHE at 3048983 (2026-12-24), `cd mechanics && python3 -m design.sim_model <this folder>`, SolidCraft 0.69, binary STL in mm | Proprietary, see `LICENSE`. No third-party CAD: bought parts are drawn by us from the sizes their makers state. |

Frame: ISO 841 lathe axes, +Z along the spindle towards the tailstock, +X away from the spindle axis to the
turret, +Y out of the 45 degree bed, z = 0 on the front of the chuck jaws, slides at pose zero (tool tip at
x = 0, z = 0), turret with station 1 at the work.

Groups: `static`, `lid`, `spindle` (turns about Z), `tailstock` (parked, quill in), `carriage_z`, `cross_slide_x`,
`turret_disc` and `turret_tools` (on the cross slide, turn about the index axis), `bellows` (length 1 mm on their
own axis, stretched between two groups). `manifest.json` has the colours, travel, the turret's index axis, the
radius the jaws are drawn at, the ends of the bellows and the pairs of parts that touch on purpose.

Left out: bearings, drives and electronics in the closed bays, cables inside the machine and the scanner's
light plane. Chord tolerance 0.1 mm in the machine room, 0.3 mm outside. The lathe is a design: nothing is built or measured.
Do not edit the files; change the CAD and export again.
