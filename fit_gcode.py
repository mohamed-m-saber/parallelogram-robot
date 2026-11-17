#!/usr/bin/env python3
"""
Makes G-code from other tools (svg2gcode, image-to-G-code websites, …) ready for this arm:
  - scaled to fit a square of SIZE mm (shape kept), (0,0) = lower-left
  - pen up (Z5) before every travel move, pen down (Z0 F300) before every stroke
  - strokes simplified (points closer than TOL mm to the line dropped)
  - drawing feed F400 (or --feed)
Reads G0/G1/G2/G3 in X/Y (absolute, mm or inch); Z and other codes in the input are ignored
(a G0 = travel = pen up). Writes <name>_<size>mm.gcode next to this script and a preview PNG in plots/.
Usage: python3 fit_gcode.py input.gcode [--size 100] [--feed 400] [--tol 0.05] [--min-stroke 0.3]
"""
import sys, os, re, math, argparse
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt

ap = argparse.ArgumentParser()
ap.add_argument("input")
ap.add_argument("--size", type=float, default=100.0, help="fit into a square of this many mm")
ap.add_argument("--feed", type=float, default=400.0, help="drawing feed, mm/min")
ap.add_argument("--tol", type=float, default=0.05, help="simplification tolerance, mm (after scaling)")
ap.add_argument("--min-stroke", type=float, default=0.3, help="drop strokes shorter than this, mm")
a = ap.parse_args()

# ── read strokes (pen-down polylines) ──
strokes, cur = [], None
x = y = 0.0
unit, absolute, motion = 1.0, True, 0
for ln in open(a.input, errors="replace"):
    code = re.sub(r"\(.*?\)", "", ln.split(";")[0]).upper()
    words = re.findall(r"([GXYIJRF])\s*(-?[\d.]+)", code)
    if not words:
        continue
    for w, v in words:
        if w == "G":
            g = int(float(v))
            if g in (0, 1, 2, 3): motion = g
            elif g == 20: unit = 25.4
            elif g == 21: unit = 1.0
            elif g == 90: absolute = True
            elif g == 91: absolute = False
    d = {w: float(v) * (unit if w in "XYIJR" else 1) for w, v in words if w != "G"}
    if "X" not in d and "Y" not in d:
        continue
    nx = (d.get("X", x if absolute else 0) + (0 if absolute else x))
    ny = (d.get("Y", y if absolute else 0) + (0 if absolute else y))
    if motion == 0:
        cur = None
    else:
        if cur is None:
            cur = [(x, y)]
            strokes.append(cur)
        if motion == 1:
            cur.append((nx, ny))
        else:                                    # arcs → short lines (I/J centre offsets)
            cx, cy = x + d.get("I", 0.0), y + d.get("J", 0.0)
            r = math.hypot(x - cx, y - cy)
            a0 = math.atan2(y - cy, x - cx); sw = math.atan2(ny - cy, nx - cx) - a0
            if motion == 2 and sw >= -1e-9: sw -= 2 * math.pi
            if motion == 3 and sw <= 1e-9: sw += 2 * math.pi
            n = max(2, int(abs(sw) * r / 0.5) + 1)
            cur += [(cx + r * math.cos(a0 + sw * k / n), cy + r * math.sin(a0 + sw * k / n)) for k in range(1, n + 1)]
    x, y = nx, ny
strokes = [s for s in strokes if len(s) > 1]
if not strokes:
    sys.exit("No drawing moves (G1/G2/G3 with X/Y) found")

# ── scale into SIZE × SIZE, lower-left at (0,0) ──
xs = [p[0] for s in strokes for p in s]; ys = [p[1] for s in strokes for p in s]
x0, y0 = min(xs), min(ys)
k = a.size / max(max(xs) - x0, max(ys) - y0)
strokes = [[((px - x0) * k, (py - y0) * k) for px, py in s] for s in strokes]
W, H = (max(xs) - x0) * k, (max(ys) - y0) * k


def rdp(pts, tol):
    """Ramer–Douglas–Peucker: keep only points that matter at this tolerance."""
    if len(pts) < 3:
        return pts
    (ax, ay), (bx, by) = pts[0], pts[-1]
    L = math.hypot(bx - ax, by - ay)
    best, idx = -1.0, 0
    for i in range(1, len(pts) - 1):
        px, py = pts[i]
        dist = (abs((bx - ax) * (ay - py) - (ax - px) * (by - ay)) / L) if L > 1e-12 else math.hypot(px - ax, py - ay)
        if dist > best:
            best, idx = dist, i
    if best <= tol:
        return [pts[0], pts[-1]]
    return rdp(pts[:idx + 1], tol)[:-1] + rdp(pts[idx:], tol)


sys.setrecursionlimit(100000)
n_in = sum(len(s) for s in strokes)
strokes = [rdp(s, a.tol) for s in strokes]
length = lambda s: sum(math.dist(p, q) for p, q in zip(s, s[1:]))
dropped = sum(1 for s in strokes if length(s) < a.min_stroke)
strokes = [s for s in strokes if length(s) >= a.min_stroke]
n_out = sum(len(s) for s in strokes)

# ── write ──
f = lambda v: f"{v:.3f}".rstrip("0").rstrip(".")
name = os.path.splitext(os.path.basename(a.input))[0]
here = os.path.dirname(os.path.abspath(__file__))
out_path = os.path.join(here, f"{name}_{a.size:g}mm.gcode")
draw_mm = sum(length(s) for s in strokes)
out = [f"; {name} — fitted for the parallelogram arm by fit_gcode.py from {os.path.basename(a.input)}",
       f"; Size {f(W)} x {f(H)} mm, (0,0) = lower-left, {len(strokes)} strokes, {n_out} points, "
       f"{draw_mm / 10:.0f} cm of line",
       "G21         ; Use millimeters", "G90         ; Absolute positioning", "G0 Z5       ; Lift pen", ""]
for s in strokes:
    out += [f"G0 X{f(s[0][0])} Y{f(s[0][1])}", "G1 Z0 F300"]
    out += [f"G1 X{f(px)} Y{f(py)}" + (f" F{a.feed:g}" if j == 0 else "") for j, (px, py) in enumerate(s[1:])]
    out.append("G0 Z5")
out += ["", "G0 X0 Y-10   ; Move clear of the drawing", "M30         ; End program"]
open(out_path, "w").write("\n".join(out) + "\n")

os.makedirs(os.path.join(here, "plots"), exist_ok=True)
png = os.path.join(here, "plots", f"{name}_{a.size:g}mm_preview.png")
fig, ax = plt.subplots(figsize=(7, 7 * max(H, 1) / max(W, 1)))
for s in strokes:
    ax.plot([p[0] for p in s], [p[1] for p in s], "k-", lw=0.6)
ax.set_aspect("equal"); ax.grid(alpha=0.3)
ax.set_title(f"{os.path.basename(out_path)} — {W:.0f} x {H:.0f} mm, {len(strokes)} strokes")
fig.savefig(png, dpi=110, bbox_inches="tight")

# rough time: drawing at the feed + ~2.5 s per stroke (pen down 1 s, settle, lift, travel)
t = draw_mm / a.feed * 60 + 2.5 * len(strokes)
print(f"{out_path}\n  {W:.1f} x {H:.1f} mm, {len(strokes)} strokes ({dropped} tiny ones dropped), "
      f"points {n_in} → {n_out}, {draw_mm / 10:.0f} cm of line, about {t / 60:.0f} min at F{a.feed:g}\n  preview: {png}")
