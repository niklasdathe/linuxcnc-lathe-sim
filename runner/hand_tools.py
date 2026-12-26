#!/usr/bin/env python3
"""Writes hal/intui_tools.json, the shapes the hand wheel's safe mode checks with (hal/hand_wheel.py), from IntuiLATHE's tool list.

    python3 runner/hand_tools.py ../IntuiLATHE/mechanics/params/tools.yaml

Original code (proprietary, see LICENSE). Every size is that file's, where each carries its source. Lengths in mm.
"""

from __future__ import annotations

import json
import os
import sys

OUT = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "hal", "intui_tools.json")
EPSR = {"DC": 55.0, "CC": 80.0}  # corner angle of an insert by the first letter of its code (ISO 1832), here with the second

# The bar stop (IntuiLATHE #199, a design; sizes as IntuiCAM's `intui_bar_stop`): an M8 screw, head 13 mm, in a 12 x 12 bar. It is not in
# the tool list. Its tip is the middle of the head, 6.5 mm inside the circle of the outside tools (radius 90; the bores stand on 58).
STOP = {"name": "Bar stop", "station": 5, "kind": "stop", "d": 13.0, "front": 46.0, "ahead": 46.0, "shank": 12.0, "f": 58.0 - 90.0 + 6.5}


def shape(q: dict, hold: dict, stations: list) -> dict:
    """What one row of the list is to the hand wheel. `front` is how far it stands in front of the tool plane (the turret's
    disc starts 8 mm behind it), `body` its cylinders from the tip: [from, to, radius]."""
    kind, disc = q["kind"], 8.0
    out = {"name": q["name"], "station": stations.index(q["t"] if q["t"] in stations else None) + 1, "kind": kind}
    if kind == "turning":
        out |= {"kapr": q["kapr"], "epsr": EPSR[q["insert"][:2]], "back": q["f"]}
    elif kind == "parting":
        out |= {"width": q["width"], "reach": q["reach"], "back": q["f"]}
    elif kind == "threading":
        out |= {"back": q["f"], "edge_x": q["edge_x"]}
    elif kind == "drill":
        c = hold["chuck"]
        point = q["d"] / 2.0  # the point does not count as hole; a 90 degree point is half the diameter long, others are shorter
        depth = q.get("hole", q["flute_l"] - point)
        out |= {"d": q["d"], "depth": depth, "body": [[0, q["out"], q["d"] / 2], [q["out"], q["out"] + c["nose_l"], c["body_d"] / 2]]}
    elif kind == "centre":
        s = hold["sleeve"]
        out |= {"d": q["hole"][0], "depth": q["hole"][1],
                "body": [[0, q["out"], q["d_shank"] / 2], [q["out"], q["out"] + s["collar_l"], s["collar_d"] / 2]]}
    else:  # bars for the inside
        s = hold["sleeve16" if q["d"] > 8 else "sleeve"]
        out |= {"f": q["f"], "d": q["d"], "out": q["out"], "min_bore": q["min_bore"], "collar": s["collar_d"] / 2}
        if "kapr" in q:
            out |= {"kapr": q["kapr"], "epsr": EPSR[q["insert"][:2]]}
        out["body"] = [[0, q["out"], q["d"] / 2], [q["out"], q["out"] + s["collar_l"], s["collar_d"] / 2]]
    if "body" in out:
        out["front"] = out["body"][-1][1] - disc
    return out


def main() -> int:
    import yaml  # noqa: PLC0415

    with open(sys.argv[1], encoding="utf-8") as fh:
        spec = yaml.safe_load(fh)
    rows = {q.get("num", q["t"]): shape(q, spec["holding"], spec["stations"]) for q in [*spec["tools"], *spec["swaps"]]} | {9: STOP}
    text = ",\n".join(f'  "{n}": {json.dumps(rows[n])}' for n in sorted(rows))
    with open(OUT, "w", encoding="utf-8") as fh:
        fh.write(f'{{"source": "IntuiLATHE mechanics/params/tools.yaml {spec["version"]}, written by runner/hand_tools.py",\n "tools": {{\n{text}\n }}}}\n')
    print(f"{len(rows)} tools in {os.path.relpath(OUT)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
