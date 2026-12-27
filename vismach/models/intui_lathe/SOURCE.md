# Intui lathe, STEP model

| Files | Source | Licence |
| --- | --- | --- |
| `<group>/*.step` (72 parts and 3 bellows) and `manifest.json` | The machine's own CAD: IntuiLATHE at 5e1d093 with pull request 282 (2026-12-27), `cd mechanics && python3 -m design.sim_model <this folder>`, SolidCraft 0.72, STEP AP242 (ISO 10303-242), exact surfaces, mm | Proprietary, see `LICENSE`. No third-party CAD: bought parts are drawn by us from the sizes their makers state. |

Frame: ISO 841 lathe axes, +Z along the spindle towards the tailstock, +X away from the spindle axis to the
turret, +Y out of the 45 degree bed, z = 0 on the front of the chuck jaws, slides at pose zero (tool tip at
x = 0, z = 0), turret with station 1 at the work.

Groups: `static`, `lid`, `spindle` (turns about Z), `tailstock` (parked, quill in), `carriage_z`, `cross_slide_x`,
`turret_disc` and `turret_tools` (on the cross slide, turn about the index axis), `bellows` (as long as drawn, the far
end at 0 on their own axis, stretched between two groups). `manifest.json` has the colours, travel, the turret's index axis, the
radius the jaws are drawn at, the volume of each part, the length and the ends of the bellows and the pairs of parts that touch on purpose.

Left out: bearings, drives and electronics in the closed bays, cables inside the machine and the scanner's
light plane. The lathe is a design: nothing is built or measured.
Do not edit the files; change the CAD and export again.
