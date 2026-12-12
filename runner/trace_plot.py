#!/usr/bin/env python3
"""Render a recorded trace against LinuxCNC's canonical path (needs matplotlib).

Original code (proprietary, see LICENSE). Left: the whole program in the (Z, X-radius) plane,
canonical path in grey, trace coloured by its deviation. Right: a zoom on the corner
the trace misses most, with the miss distance marked.

    trace_plot.py --canon prog.canon --trace prog.csv --out prog.png [--title ...] [--zoom 0.1]
"""

from __future__ import annotations

import argparse
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from run_trace import read_trace  # noqa: E402
from trace_check import compare, match_samples, parse_canon  # noqa: E402


def seg_points(seg, n=64):
    if seg.kind != "arc":
        return [seg.p0, seg.p1]
    a0 = math.atan2(seg.p0[1] - seg.center[1], seg.p0[0] - seg.center[0])
    return [(seg.center[0] + seg.radius * math.cos(a0 + seg.sweep * i / n),
             seg.center[1] + seg.radius * math.sin(a0 + seg.sweep * i / n)) for i in range(n + 1)]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--canon", required=True)
    ap.add_argument("--trace", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--title", default="")
    ap.add_argument("--zoom", type=float, default=0.08, help="half width of the corner zoom, mm")
    ap.add_argument("--corner", help="zoom on the canonical corner nearest to Z,X (mm); default: worst corner")
    args = ap.parse_args()

    import matplotlib  # noqa: PLC0415

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt  # noqa: PLC0415
    from matplotlib.collections import LineCollection  # noqa: PLC0415

    with open(args.canon, "r", encoding="utf-8") as fh:
        path = parse_canon(fh.read())
    trace = read_trace(args.trace)
    res = compare(path, trace)
    pts = [(r.z_mm, r.x_mm) for r in trace]

    devs = [d * 1000.0 for d in match_samples(path, pts, [r.line for r in trace])[0]]

    fig, (ax, az) = plt.subplots(1, 2, figsize=(13, 5.2), gridspec_kw={"width_ratios": [1.5, 1]})
    for seg in path.segments:
        q = seg_points(seg)
        ax.plot([a[0] for a in q], [a[1] for a in q], color="#9aa0a6",
                lw=0.8 if seg.kind == "traverse" else 1.6, ls="--" if seg.kind == "traverse" else "-", zorder=1)
    lines = [[pts[i], pts[i + 1]] for i in range(len(pts) - 1)]
    lc = LineCollection(lines, array=devs[:-1], cmap="viridis", lw=1.4, zorder=2)
    ax.add_collection(lc)
    cb = fig.colorbar(lc, ax=ax, pad=0.01)
    cb.set_label("distance to canonical path (µm)")
    ax.set_aspect("equal")
    ax.set_xlabel("Z (mm)")
    ax.set_ylabel("X radius (mm)")
    ax.set_title(args.title or os.path.basename(args.trace))
    wc = res["worst_corner"]
    if args.corner and res["corner_misses"]:
        want = tuple(float(v) for v in args.corner.split(","))
        wc = min(res["corner_misses"], key=lambda c: math.dist((c["z_mm"], c["x_mm"]), want))
    if wc:
        ax.plot([wc["z_mm"]], [wc["x_mm"]], "o", mfc="none", mec="#d93025", ms=12, zorder=3)

        cz, cx, h = wc["z_mm"], wc["x_mm"], args.zoom
        for seg in path.segments:
            q = seg_points(seg)
            az.plot([a[0] for a in q], [a[1] for a in q], color="#5f6368", lw=1.5, zorder=1,
                    label="canonical path (rs274)" if seg is path.segments[0] else None)
        near = [(p, d) for p, d in zip(pts, devs) if abs(p[0] - cz) < 2 * h and abs(p[1] - cx) < 2 * h]
        az.plot([p[0] for p, _ in near], [p[1] for p, _ in near], ".-", color="#1a73e8", ms=3, lw=0.8,
                label="trace, 1 kHz samples", zorder=2)
        # nearest trace point to the corner
        best = min(pts, key=lambda p: math.dist(p, (cz, cx)))
        az.annotate("", xy=best, xytext=(cz, cx), arrowprops=dict(arrowstyle="<->", color="#d93025"))
        az.text((cz + best[0]) / 2, (cx + best[1]) / 2, f"  {wc['miss_mm'] * 1000:.1f} µm",
                color="#d93025", fontsize=11, va="center")
        az.set_xlim(cz - h, cz + h)
        az.set_ylim(cx - h, cx + h)
        az.set_aspect("equal")
        az.set_xlabel("Z (mm)")
        az.set_ylabel("X radius (mm)")
        az.set_title(f"corner Z{cz:g} X(r){cx:g}, {wc['angle_deg']:.0f}°, rs274 call {wc['canon_index']}")
        az.legend(loc="best", fontsize=8)
        az.grid(True, lw=0.3)
    fig.tight_layout()
    fig.savefig(args.out, dpi=150)
    print(args.out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
