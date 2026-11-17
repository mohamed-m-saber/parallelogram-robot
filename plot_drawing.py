#!/usr/bin/env python3
"""Plots the last drawing: actual (motor encoders) vs the estimated pen path, over the G-code.
Usage: python3 plot_drawing.py <file.gcode> [track.csv] [output.png] [--pen | --motor]   (--pen: estimated pen and G-code only, --motor: motor encoders and G-code only)
Reads only files (no board access), so it is safe to run while app.py is connected.
The pen is estimated by passing the encoder path through the play set below (towards/away
and sideways, in mm at the pen) — use the same values as the dashboard's drawing corrections."""
import sys, os, csv, math, time
import numpy as np
import app as A
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from scipy.spatial import cKDTree

PLAY_MM, SIDE_MM = A.RADIAL_BACKLASH_MM, A.SIDE_PLAY_MM

PEN_ONLY, MOTOR_ONLY = "--pen" in sys.argv, "--motor" in sys.argv
sys.argv = [a for a in sys.argv if a not in ("--pen", "--motor")]
gcode = sys.argv[1]
track = sys.argv[2] if len(sys.argv) > 2 else "track.csv"
name = os.path.splitext(os.path.basename(gcode))[0]
out = sys.argv[3] if len(sys.argv) > 3 else os.path.join(
    "plots", f"{name}_{time.strftime('%m%d_%H%M', time.localtime(os.path.getmtime(track)))}{'_pen' if PEN_ONLY else '_motor' if MOTOR_ONLY else ''}.png")
os.makedirs(os.path.dirname(out) or ".", exist_ok=True)

R = np.array([list(map(float, r)) for r in list(csv.reader(open(track)))[1:]])
fk = lambda q: np.array([A.fk_xyz(*r) for r in q])
cmd, act = fk(R[:, 1:4]), fk(R[:, 4:7])
zr = np.round(cmd[:, 2], 2)
paper = np.bincount(np.round((zr - zr.min()) * 100).astype(int)).argmax() / 100 + zr.min()   # most common height
down = np.abs(cmd[:, 2] - paper) < 0.2               # pen on the paper (pen up is 0.5 cm higher)

# estimated pen: the encoder path through the play (dead zone towards/away and sideways)
pen = np.zeros((len(act), 2)); pr = ps = None
for i, (x, y) in enumerate(act[:, :2]):
    rr, ss = math.hypot(x, y), math.atan2(y, x) * 30.0
    if pr is None: pr, ps = rr, ss
    pr = min(max(pr, rr - PLAY_MM / 20), rr + PLAY_MM / 20)
    ps = min(max(ps, ss - SIDE_MM / 20), ss + SIDE_MM / 20)
    pen[i] = pr * math.cos(ps / 30.0), pr * math.sin(ps / 30.0)

# the G-code drawing (pen-down strokes), sampled every 0.1 mm, in cm
pts = []; px = py = 0.0; pen_down = False
for ln in open(gcode):
    t = ln.split(";")[0].split()
    if not t or t[0] not in ("G0", "G1", "G2", "G3"): continue
    d = {w[0]: float(w[1:]) for w in t[1:]}
    if "Z" in d: pen_down = d["Z"] <= 0; continue
    nx, ny = d.get("X", px), d.get("Y", py)
    if t[0] in ("G0", "G1"):
        n = max(2, int(math.hypot(nx - px, ny - py) / 0.1) + 1)
        seg = [(px + (nx - px) * k / (n - 1), py + (ny - py) * k / (n - 1)) for k in range(n)]
    else:
        cx, cy = px + d["I"], py + d["J"]; r = math.hypot(d["I"], d["J"])
        a0 = math.atan2(py - cy, px - cx); sw = math.atan2(ny - cy, nx - cx) - a0
        if t[0] == "G2":
            if sw >= -1e-9: sw -= 2 * math.pi
        elif sw <= 1e-9: sw += 2 * math.pi
        n = max(2, int(abs(sw) * r / 0.1) + 1)
        seg = [(cx + r * math.cos(a0 + sw * k / (n - 1)), cy + r * math.sin(a0 + sw * k / (n - 1))) for k in range(n)]
    if pen_down: pts += seg
    px, py = nx, ny
I = np.array(pts) / 10.0

# place the G-code on the recording: best of the four 90° rotations, then rotation + shift fit.
# Fitted to the line being judged (motors with --motor, else the pen): a uniform shift does not
# change how the drawing looks, so only the shape is measured.
P = act[down, :2] if MOTOR_ONLY else pen[down]; best = None
for r0 in (0, 90, 180, 270):
    a = math.radians(r0); Rm = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
    T = P.mean(0) - (I @ Rm.T).mean(0)
    for _ in range(40):
        k = cKDTree(I @ Rm.T + T).query(P)[1]
        ca, cb = I[k].mean(0), P.mean(0)
        U, S, Vt = np.linalg.svd((I[k] - ca).T @ (P - cb)); Rm = (U @ Vt).T
        if np.linalg.det(Rm) < 0: Vt[-1] *= -1; Rm = (U @ Vt).T
        T = cb - ca @ Rm.T
    e = cKDTree(I @ Rm.T + T).query(P)[0].mean()
    if best is None or e < best[0]: best = (e, Rm, T)
Q = I @ best[1].T + best[2]
tree = cKDTree(Q)
da = tree.query(act[down, :2])[0] * 10; dp = tree.query(pen[down])[0] * 10
print(f"{track}: {len(R)} rows, {down.sum()} with the pen down")
print(f"distance from the G-code — actual (encoders): mean {da.mean():.2f} mm, 95% within {np.percentile(da, 95):.2f} mm")
print(f"                           pen (estimated):   mean {dp.mean():.2f} mm, 95% within {np.percentile(dp, 95):.2f} mm")

fig, ax = plt.subplots(figsize=(14, 7))
idx = np.flatnonzero(down)
for k, s in enumerate(np.split(idx, np.where(np.diff(idx) > 1)[0] + 1)):
    if not PEN_ONLY:
        ax.plot(act[s, 0], act[s, 1], "r-", lw=1.1, label="actual (motor encoders)" if k == 0 else None)
    if not MOTOR_ONLY:
        ax.plot(pen[s, 0], pen[s, 1], "g-", lw=1.1, label=f"pen (estimated through {PLAY_MM:g} / {SIDE_MM:g} mm play)" if k == 0 else None)
ax.plot(Q[:, 0], Q[:, 1], ".", color="0.25" if PEN_ONLY or MOTOR_ONLY else "0.5", ms=1.2 if PEN_ONLY or MOTOR_ONLY else 0.8, label="G-code")
ax.set_aspect("equal"); ax.grid(alpha=0.3); ax.legend(loc="best", fontsize=9); ax.set_xlabel("cm"); ax.set_ylabel("cm")
ax.set_title(f"{name} — {time.strftime('%d %b %H:%M', time.localtime(os.path.getmtime(track)))}: "
             + (f"motors {da.mean():.2f} mm" if MOTOR_ONLY else f"pen {dp.mean():.2f} mm" + ("" if PEN_ONLY else f", encoders {da.mean():.2f} mm"))
             + " mean distance from the G-code")
plt.tight_layout(); plt.savefig(out, dpi=100)
print("saved", out)
