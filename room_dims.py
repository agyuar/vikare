#!/usr/bin/env python3
"""Room dimensioning v3 (clean): floor = dominant plane; up = its normal toward camera.
Derive camera height, room height (max height-above-floor), and wall distances.
"""
import numpy as np

base = "/tmp/roommap_a"
dm = np.load(base + ".depth.npy")
h, w = dm.shape
for line in open(base + ".intrinsic.txt"):
    if line.startswith("color "):
        d = dict(kv.split("=") for kv in line.strip().split()[1:])
        fx, fy, px, py = (float(d[k]) for k in ("fx", "fy", "px", "py"))

u, v = np.meshgrid(np.arange(w), np.arange(h))
valid = np.isfinite(dm) & (dm > 0.25) & (dm < 20.0)
Z = dm[valid]
P = np.stack([(u[valid]-px)*Z/fx, (v[valid]-py)*Z/fy, Z], axis=1)
N = len(P)
print("cloud: %d pts" % N)

def ransac(pts, iters=800, tol=0.05, seed=0):
    rng = np.random.default_rng(seed)
    n = len(pts); best = None
    for _ in range(iters):
        i, j, k = rng.integers(0, n, 3)
        a, b, c = pts[i], pts[j], pts[k]
        nm = np.cross(b-a, c-a); nn = np.linalg.norm(nm)
        if nn < 1e-9: continue
        nm /= nn; dd = nm @ a
        nl = int((np.abs(pts @ nm - dd) < tol).sum())
        if best is None or nl > best[2]: best = (nm, dd, nl)
    if not best: return None
    nm, dd, nl = best
    inl = pts[np.abs(pts @ nm - dd) < tol]; ctr = inl.mean(axis=0)
    ev, evec = np.linalg.eigh(np.cov((inl-ctr).T)); nm2 = evec[:,0]; dd2 = nm2 @ ctr
    if nm2 @ nm < 0: nm2, dd2 = -nm2, -dd2
    return nm2, dd2, int((np.abs(pts @ nm2 - dd2) < tol).sum())

# dominant plane = floor
fn, fd, fnl = ransac(P, seed=1)
up = -fn if fd > 0 else fn          # normal side facing the camera (origin)
cam_h = abs(fd)                    # perpendicular distance camera -> floor
print("FLOOR normal=(%+.2f,%+.2f,%+.2f) d=%+.2f inliers=%d" % (fn[0],fn[1],fn[2],fd,fnl))
print("world_up=(%+.2f,%+.2f,%+.2f)" % (up[0],up[1],up[2]))
print("CAMERA height above floor ≈ %.2f m" % cam_h)

# height-above-floor for every point
H = P @ up - (up @ (fd*fn))     # p_ref = fd*fn = floor point below the camera
print("height-above-floor: min=%.2f med=%.2f p90=%.2f max=%.2f" %
      (H.min(), np.median(H), np.percentile(H,90), H.max()))
hs,_ = np.histogram(H, bins=np.arange(-0.5, 3.6, 0.2))
print("hist(H,0.2):", [int(x) for x in hs])

# ROOM HEIGHT ≈ highest well-supported surface = ceiling / wall-top
# use the 98th percentile of H among inliers of a top plane
top_mask = H > np.percentile(H, 97)
if top_mask.sum() > 150:
    r = ransac(P[top_mask], seed=7)
    if r:
        tn, td, tnl = r
        p_ref = fd*fn                      # floor point below camera
        top_pt = (td*tn)                   # closest point on top plane to origin
        room_h = abs((top_pt - p_ref) @ up)
        print("ROOM HEIGHT (floor->top surface) ≈ %.2f m  (top-plane inliers %d)" % (room_h, tnl))

# WALLS: fit planes in a mid-height band; keep near-vertical ones
band = (H > 0.3) & (H < (np.percentile(H,97)))
wpts = P[band]; print("\nwall band pts: %d" % len(wpts))
rem = wpts; k = 0; walls = []
while rem.shape[0] > 400 and k < 4:
    r = ransac(rem, seed=50+k)
    if not r: break
    wn, wd, wnl = r
    if wnl < 400: break
    tilt = abs(wn @ up)           # 0 = perfectly vertical
    dist = abs(wd)
    print("W%d: normal=(%+.2f,%+.2f,%+.2f) dist=%.2f m tilt=%.2f inliers=%d" %
          (k, wn[0],wn[1],wn[2], dist, tilt, wnl))
    if tilt < 0.4:
        walls.append((wn, wd, wnl))
    rem = rem[np.abs(rem @ wn - wd) >= 0.05]; k += 1

print("\n== SUMMARY ==")
print("camera height above floor ≈ %.2f m" % cam_h)
print("near-vertical walls found:", len(walls))
