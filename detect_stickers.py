#!/usr/bin/env python3
"""Robot orientation from rim stickers, with perspective correction.
Fits an ellipse to the Roomba rim (a=semi-major, b=semi-minor), locates the
white (front) + red (back) stickers on the rim, measures the white->red
bearing beta relative to the ellipse major axis, and reports the true
in-plane rotation t = atan((a/b)*tan(beta))  [0..360, deg].
Usage: python3 detect_stickers.py <img.jpg> [out_annotated.jpg]
"""
import sys
import math
import cv2
import numpy as np

img_path = sys.argv[1] if len(sys.argv) > 1 else "/tmp/cal_test.jpg"
out_path = sys.argv[2] if len(sys.argv) > 2 else img_path + ".annot.jpg"

img = cv2.imread(img_path)
if img is None:
    print("ERROR: no pude leer", img_path); sys.exit(1)
h, w = img.shape[:2]
hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
H, S, V = cv2.split(hsv)
B, G, R = cv2.split(img)
ann = img.copy()

# ---------- 1) ROBOT BODY: largest dark, compact blob in lower 2/3 ----------
dark = ((V < 75)).astype(np.uint8) * 255
dark[:int(h*0.25), :] = 0
dark = cv2.morphologyEx(dark, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
dark = cv2.morphologyEx(dark, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
contours, _ = cv2.findContours(dark, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
best = None
for c in contours:
    a = cv2.contourArea(c)
    if a < 2500:
        continue
    x, y, bw, bh = cv2.boundingRect(c)
    cy = y + bh/2
    if cy < h*0.4:
        continue
    aspect = max(bw, bh)/(min(bw, bh)+1e-6)
    if aspect > 1.9:
        continue
    if len(c) < 5:
        continue
    score = a/(1+aspect)
    if best is None or score > best[0]:
        best = (score, c)
if best is None:
    print("ERROR: no detecto el cuerpo del robot"); sys.exit(2)
_, robot_contour = best

# ---------- 2) FIT ELLIPSE ----------
ellipse = cv2.fitEllipse(robot_contour)  # ((cx,cy),(MA,ma),angle)
(ecx, ecy), (d1, d2), ang = ellipse  # d1 along ang, d2 perpendicular
if d1 >= d2:
    a = d1/2.0; b = d2/2.0; major_angle = ang % 180
else:
    a = d2/2.0; b = d1/2.0; major_angle = (ang + 90) % 180
print(f"ROBOT ellipse center=({ecx:.0f},{ecy:.0f}) axes={d1:.0f}x{d2:.0f} (major a={a:.1f}, minor b={b:.1f}) major_angle={major_angle:.1f}deg")
cv2.ellipse(ann, ellipse, (0, 255, 0), 2)
cv2.circle(ann, (int(ecx), int(ecy)), 3, (0, 255, 0), -1)

# rim band for sticker search (in image coords, generous)
rmax = max(a, b) * 1.6
x0, x1 = max(0, int(ecx - rmax)), min(w, int(ecx + rmax))
y0, y1 = max(0, int(ecy - rmax)), min(h, int(ecy + rmax))

def on_ellipse_band(px, py):
    dx, dy = px - ecx, py - ecy
    # rotate into ellipse frame
    th = math.radians(major_angle)
    rx = dx*math.cos(th) + dy*math.sin(th)
    ry = -dx*math.sin(th) + dy*math.cos(th)
    rr = math.sqrt((rx/a)**2 + (ry/b)**2)
    return 0.55 < rr < 1.6   # on/near the rim

def find_sticker(mask, name, color):
    m = mask.copy()
    m[:y0, :] = 0; m[:, :x0] = 0; m[y1:, :] = 0; m[:, x1:] = 0
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((2, 2), np.uint8))
    n2, l2, s2, c2 = cv2.connectedComponentsWithStats(m, connectivity=8)
    cands = []
    for i in range(1, n2):
        ar = s2[i, cv2.CC_STAT_AREA]
        if ar < 5:
            continue
        px, py = c2[i]
        bw, bh = s2[i, cv2.CC_STAT_WIDTH], s2[i, cv2.CC_STAT_HEIGHT]
        asp = max(bw, bh)/(min(bw, bh)+1e-6)
        if asp > 4.0:
            continue
        if not on_ellipse_band(px, py):
            continue
        cands.append((ar, px, py))
    cands.sort(reverse=True)
    if not cands:
        print(f"  {name}: sin candidatos en el rim"); return None
    ar, px, py = cands[0]
    print(f"  {name}: {len(cands)} cand; best=({px:.0f},{py:.0f}) area={ar}")
    cv2.circle(ann, (int(px), int(py)), 9, color, 2)
    return (px, py)

white_mask = ((V > 150) & (S < 80)).astype(np.uint8) * 255
red_mask = ((R > 140) & (S > 90) & ((R.astype(int) - G.astype(int)) > 70) & ((R.astype(int) - B.astype(int)) > 70)).astype(np.uint8) * 255

print("STICKERS:")
ws = find_sticker(white_mask, "WHITE", (255, 255, 0))
rs = find_sticker(red_mask, "RED", (0, 0, 255))

if ws and rs:
    wx, wy = ws; rx, ry = rs
    # bearing of white->red line in image (deg, CCW+, 0=right)
    beta_img = math.degrees(math.atan2(-(ry - wy), rx - wx)) % 360
    # bearing relative to ellipse major axis
    beta = (beta_img - major_angle) % 360
    if beta > 180:
        beta -= 360
    # perspective-corrected in-plane rotation t
    t = math.degrees(math.atan((a/b) * math.tan(math.radians(beta)))) % 360
    # also report the "from-major-axis" angle on the 0..360 sense for the white sticker
    print(f"\nbearing white->red (image) = {beta_img:.1f} deg")
    print(f"major_angle = {major_angle:.1f} deg  -> beta (vs major) = {beta:.1f} deg")
    print(f"PERSPECTIVE-CORRECTED rotation t = {t:.1f} deg  (a={a:.1f}, b={b:.1f}, a/b={a/b:.3f})")
    cv2.line(ann, (int(wx), int(wy)), (int(rx), int(ry)), (0, 200, 255), 2)
    # draw major axis reference
    mx = math.cos(math.radians(major_angle)); my = math.sin(math.radians(major_angle))
    cv2.line(ann, (int(ecx - a*mx), int(ecy - a*my)), (int(ecx + a*mx), int(ecy + a*my)), (255, 128, 0), 1)
else:
    print("\nNo se detectaron ambas pegatinas.")

cv2.imwrite(out_path, ann)
print("annotated ->", out_path)
