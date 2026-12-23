#!/usr/bin/env python3
"""Roomba orientation from white (front) + red (back) stickers.
Strict thresholds (button ~110 vs white ~244 vs red ~215) + argmax detection.
Usage: measure_markers.py <img> [hx hy win]
"""
import sys
import cv2
import numpy as np

img = cv2.imread(sys.argv[1])
hx = int(sys.argv[2]) if len(sys.argv) > 2 else 270
hy = int(sys.argv[3]) if len(sys.argv) > 3 else 355
win = int(sys.argv[4]) if len(sys.argv) > 4 else 110

h, w = img.shape[:2]
xa, ya = max(0, hx - win), max(0, hy - win)
xb, yb = min(w, hx + win), min(h, hy + win)
roi = img[ya:yb, xa:xb]
B = roi[:, :, 0].astype(int)
G = roi[:, :, 1].astype(int)
R = roi[:, :, 2].astype(int)
V = np.maximum(np.maximum(R, G), B)

# white sticker: bright and near-neutral
white = (V > 160) & (V - np.minimum(np.minimum(R, G), B) < 70)
# red sticker: strong red dominance (excludes brown floor, ~r-g 40)
red = (R > 150) & (R - G > 80) & (R - B > 80)

def argmax_center(mask):
    if mask.sum() < 4:
        return None
    ys, xs = np.where(mask)
    # median is robust to a few outlier pixels
    cx = np.median(xs)
    cy = np.median(ys)
    return (cx + xa, cy + ya, mask.sum())

cw = argmax_center(white)
cr = argmax_center(red)
if not cw or not cr:
    print("ERROR: markers not found (white_px=%d red_px=%d)" % (white.sum(), red.sum()))
    sys.exit(1)

wx, wy = cw[0], cw[1]
rx, ry = cr[0], cr[1]
dist = np.hypot(wx - rx, wy - ry)
cx = (wx + rx) / 2
cy = (wy + ry) / 2
ang = (np.degrees(np.arctan2(wy - cy, wx - cx)) + 360) % 360
clock = ang / 30 % 12
clock_str = "%d:%s" % (int(clock) % 12, "30" if clock % 1 >= 0.5 else "00")
print("white=(%.0f,%.0f) red=(%.0f,%.0f) sep=%.0fpx" % (wx, wy, rx, ry, dist))
print("ORIENT(white)=%.1f deg  (~%s reloj)" % (ang, clock_str))
