#!/usr/bin/env python3
"""Analyze a wall_follow trace (mode 'wall'): convex hull + min-area bounding
rectangle (rotating calipers) => the room rectangle even when the trace
includes furniture inner loops. Usage: analyze_wallmap.py roommap_X.json"""
import json, sys, math

def hull(points):
    pts = sorted(set((round(p[0], 3), round(p[1], 3)) for p in points))
    if len(pts) < 3:
        return pts
    def cross(o, a, b):
        return (a[0]-o[0])*(b[1]-o[1]) - (a[1]-o[1])*(b[0]-o[0])
    lower = []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    upper = []
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]

def min_area_rect(h):
    """Rotating calipers: min-area bounding rectangle. Returns (w, l, angle_deg)."""
    n = len(h)
    best = None
    for i in range(n):
        j = (i + 1) % n
        ex, ey = h[j][0]-h[i][0], h[j][1]-h[i][1]
        L = math.hypot(ex, ey)
        if L == 0:
            continue
        ux, uy = ex/L, ey/L          # along edge
        vx, vy = -uy, ux             # perpendicular
        umin = vmin = math.inf
        umax = vmax = -math.inf
        for (px, py) in h:
            u = px*ux + py*uy
            v = px*vx + py*vy
            umin = min(umin, u); umax = max(umax, u)
            vmin = min(vmin, v); vmax = max(vmax, v)
        w, l = umax-umin, vmax-vmin
        area = w*l
        if best is None or area < best[0]:
            best = (area, w, l, math.degrees(math.atan2(ey, ex)))
    return best

def main(path):
    data = json.load(open(path))
    if data.get('mode') != 'wall':
        print("not a wall trace (mode={})".format(data.get('mode')))
        sys.exit(1)
    trace = data['trace']
    h = hull(trace)
    print("trace points: {}  hull vertices: {}".format(len(trace), len(h)))
    print("events:", data.get('events'), "closed:", data.get('closed'), "dur:", data.get('duration_s'), "s")
    if len(h) < 3:
        print("degenerate hull")
        return
    area, w, l, ang = min_area_rect(h)
    print("MIN-AREA RECT: {:.3f} x {:.3f} m (area {:.3f} m2, angle {:.1f} deg)".format(w, l, area, ang))
    # hull perimeter & side lengths for sanity
    per = 0.0
    sides = []
    for i in range(len(h)):
        a, b = h[i], h[(i+1) % len(h)]
        s = math.hypot(b[0]-a[0], b[1]-a[1])
        sides.append(round(s, 3))
        per += s
    print("hull perimeter: {:.2f} m; sides: {}".format(per, sides))
    out = {'src': path, 'hull': h, 'rect': {'w': round(w, 3), 'l': round(l, 3),
           'area': round(area, 3), 'angle_deg': round(ang, 1)},
           'perimeter': round(per, 2)}
    fn = path.replace('.json', '.wallfit.json')
    json.dump(out, open(fn, 'w'), indent=1)
    print("saved", fn)

if __name__ == '__main__':
    main(sys.argv[1])
