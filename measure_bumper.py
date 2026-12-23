#!/usr/bin/env python3
"""Measure the Roomba front-bumper angular position in a top-down image.
Finds the robot (bright near-circular blob), then finds the dark bumper arc
in the rim annulus and reports its centroid angle (degrees, 0 = right,
90 = down in image coords). Usage: measure_bumper.py <img.jpg>
"""
import sys
import cv2
import numpy as np

img = cv2.imread(sys.argv[1])
if img is None:
    print("ERROR: cannot read image")
    sys.exit(1)
h, w = img.shape[:2]
gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)

# 1) find the robot: brightest, most circular blob
blur = cv2.GaussianBlur(gray, (9, 9), 0)
_, thresh = cv2.threshold(blur, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
contours, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
best = None
for c in contours:
    a = cv2.contourArea(c)
    if a < 1500 or a > w * h * 0.35:
        continue
    peri = cv2.arcLength(c, True)
    circ = 4 * np.pi * a / (peri * peri) if peri > 0 else 0
    if circ < 0.45:
        continue
    M = cv2.moments(c)
    if M["m00"] == 0:
        continue
    cx, cy = M["m10"] / M["m00"], M["m01"] / M["m00"]
    # radius estimate
    r = np.sqrt(a / np.pi)
    if best is None or a > best[4]:
        best = (cx, cy, r, circ, a)

if best is None:
    print("ERROR: robot not found")
    sys.exit(1)

cx, cy, r, circ, a = best
print("robot: center=(%.0f,%.0f) r=%.0f circ=%.2f" % (cx, cy, r, circ))

# 2) dark bumper arc in annulus [0.55r, 1.08r]
Y, X = np.mgrid[0:h, 0:w]
dx, dy = X - cx, Y - cy
dist = np.sqrt(dx * dx + dy * dy)
annulus = (dist > 0.55 * r) & (dist < 1.08 * r)
dark = annulus & (gray < 95)
if dark.sum() < 30:
    print("ERROR: bumper arc not found (dark px=%d)" % dark.sum())
    sys.exit(1)
ys, xs = np.where(dark)
# weighted centroid angle
ax, ay = xs.mean() - cx, ys.mean() - cy
angle = (np.degrees(np.arctan2(ay, ax)) + 360) % 360
print("bumper_px=%d angle=%.1f deg (0=right, 90=down)" % (dark.sum(), angle))
