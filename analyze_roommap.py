#!/usr/bin/env python3
"""Analyze room_map data from the ESP32 (vikare) and fit the room polygon.

Input: JSON with hits[] (cx, cy = robot center at impact; h_drive = heading).
Model: each hit gives a wall line  N·X = N·C + R  (interior: N·X <= N·C + R),
where N = unit travel heading, C = robot center at impact, R = robot radius.
The room (assumed convex) = intersection of the half-planes.
"""
import json
import math
import sys

EPS = 0.005  # half-plane tolerance (m)
DEDUP = 0.02  # m


def load(path):
    with open(path) as f:
        return json.load(f)


def intersect(l1, l2):
    (n1, n2, c1), (n3, n4, c2) = l1, l2
    det = n1 * n4 - n3 * n2
    if abs(det) < 1e-9:
        return None
    x = (c1 * n4 - c2 * n2) / det
    y = (n1 * c2 - n3 * c1) / det
    return (x, y)


def inside(p, lines):
    x, y = p
    for (nx, ny, c) in lines:
        if nx * x + ny * y > c + EPS:
            return False
    return True


def fit(data):
    R = data.get('radius_mm', 178) / 1000.0
    hits = [h for h in data['hits'] if h.get('hit')]
    lines = []
    for h in hits:
        a = math.radians(h['h_drive'])
        nx, ny = math.cos(a), math.sin(a)
        c = nx * h['cx'] + ny * h['cy'] + R
        lines.append((nx, ny, c))
    if len(lines) < 3:
        return None, "pocos impactos ({})".format(len(lines))

    verts = []
    for i in range(len(lines)):
        for j in range(i + 1, len(lines)):
            p = intersect(lines[i], lines[j])
            if p is None:
                continue
            if inside(p, lines):
                if all(math.hypot(p[0] - q[0], p[1] - q[1]) > DEDUP for q in verts):
                    verts.append(p)
    if len(verts) < 3:
        return None, "no se pudo formar poligono (verts={})".format(len(verts))

    cx = sum(v[0] for v in verts) / len(verts)
    cy = sum(v[1] for v in verts) / len(verts)
    verts.sort(key=lambda v: math.atan2(v[1] - cy, v[0] - cx))

    area = 0.0
    sides = []
    for k in range(len(verts)):
        x1, y1 = verts[k]
        x2, y2 = verts[(k + 1) % len(verts)]
        area += x1 * y2 - x2 * y1
        sides.append(math.hypot(x2 - x1, y2 - y1))
    area = abs(area) / 2.0

    xs = [v[0] for v in verts]
    ys = [v[1] for v in verts]
    bbox = (max(xs) - min(xs), max(ys) - min(ys))

    return {
        'R_m': R,
        'n_hits': len(lines),
        'vertices': [(round(x, 3), round(y, 3)) for (x, y) in verts],
        'sides_m': [round(s, 3) for s in sides],
        'area_m2': round(area, 2),
        'bbox_m': (round(bbox[0], 2), round(bbox[1], 2)),
    }, None


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else None
    if not path:
        import glob
        files = sorted(glob.glob('/home/agent/.openclaw/workspace/vikare/server/data/roommap_*.json'))
        if not files:
            print("no roommap files found")
            sys.exit(1)
        path = files[-1]
    data = load(path)
    res, err = fit(data)
    if err:
        print("ERROR:", err)
        sys.exit(1)
    print("=== ANALISIS room_map ===")
    print("fw:", data.get('fw'), " time:", data.get('time'), " radius:", res['R_m'], "m")
    print("impactos:", res['n_hits'])
    for h in data['hits']:
        print("  #{} hit={} d={}m({}) h_drive={} h_after={} slip={}deg".format(
            h['i'], h.get('hit'), h.get('d_m'), h.get('d_src'),
            h.get('h_drive'), h.get('h_after'), h.get('slip_deg')))
    print("lados (m):", res['sides_m'])
    print("vertice count:", len(res['vertices']))
    print("vertices:", res['vertices'])
    print("area: {} m2".format(res['area_m2']))
    print("bbox: {} x {} m".format(res['bbox_m'][0], res['bbox_m'][1]))
    # rectangle hypothesis
    if len(res['vertices']) == 4:
        angles = []
        n = len(res['vertices'])
        for k in range(n):
            p0 = res['vertices'][(k + n - 1) % n]
            p1 = res['vertices'][k]
            p2 = res['vertices'][(k + 1) % n]
            v1 = (p1[0] - p0[0], p1[1] - p0[1])
            v2 = (p2[0] - p1[0], p2[1] - p1[1])
            dot = v1[0] * v2[0] + v1[1] * v2[1]
            m1 = math.hypot(*v1)
            m2 = math.hypot(*v2)
            if m1 > 1e-9 and m2 > 1e-9:
                angles.append(round(math.degrees(math.acos(max(-1, min(1, dot / (m1 * m2))))), 1))
        print("angulos (deg):", angles)
        if all(85 <= a <= 95 for a in angles):
            s = res['sides_m']
            if len(s) == 4:
                # lados opuestos del trazado: s[0]~s[2], s[1]~s[3]
                w = (s[0] + s[2]) / 2.0
                l = (s[1] + s[3]) / 2.0
                print("=> RECTANGULO {:.2f}m x {:.2f}m (area {} m2)".format(w, l, res['area_m2']))
            else:
                print("=> lados:", s)
    json.dump(res, open(path + '.fit.json', 'w'), indent=1)
    print("fit saved:", path + '.fit.json')


if __name__ == '__main__':
    main()
