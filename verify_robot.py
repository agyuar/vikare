#!/usr/bin/env python3
"""Verify robot detectability in depth + rough room geometry from one D415 frame."""
import numpy as np

base = "/tmp/roommap_a"
dm = np.load(base + ".depth.npy")          # HxW meters (resized to color grid)
# intrinsics (color stream)
fx = fy = px = py = None
for line in open(base + ".intrinsic.txt"):
    if line.startswith("color "):
        d = dict(kv.split("=") for kv in line.strip().split()[1:])
        fx, fy, px, py = float(d["fx"]), float(d["fy"]), float(d["px"]), float(d["py"])
        print("intr: fx=%.1f fy=%.1f px=%.1f py=%.1f" % (fx, fy, px, py))
h, w = dm.shape

# --- robot region search: dark disc on floor. Scan lower-center for a compact
#     depth blob distinct from floor. Floor is planar/far; robot is a raised disc.
#     Heuristic: in the lower band, find pixels whose depth deviates from the local
#     floor trend and cluster.
floor_band = dm[int(0.62*h):, :]           # lower ~38% of frame
# per-column median (floor) then anomaly = robot
colmed = np.nanmedian(np.where(np.isfinite(floor_band), floor_band, np.nan), axis=0)
finite = np.isfinite(colmed)
print("floor columns (valid):", int(finite.sum()), "of", w)
# robot = local min of depth (closer than floor) in a contiguous run
colmed_f = np.where(finite, colmed, 99)
# find contiguous runs where depth is notably less than neighbors (closer object)
from numpy.lib.stride_tricks import sliding_window_view
# robot candidate = columns where depth < 1.4 (close) in lower band
close_cols = np.where((colmed_f < 1.4) & (colmed_f > 0.3))[0]
if close_cols.size:
    # group into runs
    runs, start = [], close_cols[0]
    prev = close_cols[0]
    for c in close_cols[1:]:
        if c - prev > 12:
            runs.append((start, prev)); start = c
        prev = c
    runs.append((start, prev))
    print("close-depth runs (x-pixel ranges) in lower band:")
    for (a, b) in runs:
        if b - a > 15:
            seg = dm[int(0.62*h):, a:b+1]
            sv = seg[np.isfinite(seg)]
            print("  x=%d..%d (w=%d px) median_depth=%.2f m  min=%.2f max=%.2f" %
                  (a, b, b-a+1, float(np.median(sv)), float(sv.min()), float(sv.max())))
    # pixel -> world at robot center
    xc = (runs[0][0] + runs[0][1]) // 2 if runs else w//2
else:
    xc = w//2
# world X,Z at a representative robot depth (use depth at that column lower band)
rc = dm[int(0.75*h), int(xc*0.98) if close_cols.size else w//2]
if not (np.isfinite(rc) and rc > 0.1):
    rc = float(np.median(dm[int(0.70*h):int(0.9*h), max(0,int(xc-20)):int(xc+20)]))
X = (xc - px) * rc / fx
Z = rc
print("ROBOT estimate: depth Z=%.2f m, lateral X=%.2f m (right+), approx px=%d" % (rc, X, xc))

# --- room geometry: wall = far plane. Use upper region (ceiling+wall) for height,
#     and overall far distances for width.
def wdist(x, y):
    d = dm[int(y*h), int(x*w)]
    return d
print("\n--- sample depths (m) ---")
for (lbl, x, y) in [("center-wall",.5,.35),("left-mid",.12,.45),("right-mid",.88,.45),
                    ("far-left",.05,.4),("far-right",.95,.4),("center-low",.5,.8)]:
    print("  %-12s %.2f" % (lbl, wdist(x, y)))
valid = dm[np.isfinite(dm) & (dm>0.3) & (dm<20)]
print("\ndist percentiles: p50=%.2f p90=%.2f p95=%.2f p99=%.2f" %
      tuple(float(np.percentile(valid,q)) for q in (50,90,95,99)))
hs,_ = np.histogram(valid, bins=[0.5,1,1.5,2,2.5,3,3.5,4,5,6,8,10,20])
print("hist:", {b:int(c) for b,c in zip([0.5,1,1.5,2,2.5,3,3.5,4,5,6,8,10], hs)})
