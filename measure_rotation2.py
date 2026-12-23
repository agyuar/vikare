#!/usr/bin/env python3
"""Rotation measurement between two photos where the Roomba is at the SAME
location (spin-in-place tests). Fixed crop box, rotation search with proper
normalized cross-correlation.
Usage: measure_rotation2.py <before.jpg> <after.jpg> [cx cy size]
"""
import sys
import cv2
import numpy as np

before = cv2.imread(sys.argv[1])
after = cv2.imread(sys.argv[2])
cx = int(sys.argv[3]) if len(sys.argv) > 3 else 420
cy = int(sys.argv[4]) if len(sys.argv) > 4 else 320
size = int(sys.argv[5]) if len(sys.argv) > 5 else 120

half = size // 2
def crop(img):
    return img[cy - half:cy + half, cx - half:cx + half].astype(np.float64)

a = crop(before)
b = crop(after)

def ncc_rot(deg):
    M = cv2.getRotationMatrix2D((half, half), deg, 1.0)
    ar = cv2.warpAffine(a, M, (size, size), flags=cv2.INTER_LINEAR,
                        borderMode=cv2.BORDER_REPLICATE)
    ar = ar - ar.mean()
    bb = b - b.mean()
    num = np.sum(ar * bb)
    den = np.sqrt(np.sum(ar * ar)) * np.sqrt(np.sum(bb * bb))
    return num / den if den > 0 else -2.0

best = max(((deg, ncc_rot(deg)) for deg in range(0, 360, 3)), key=lambda t: t[1])
d0 = best[0]
for deg in list(range(max(0, d0 - 3), d0)) + list(range(d0 + 1, d0 + 4)):
    n = ncc_rot(deg % 360)
    if n > best[1]:
        best = (deg % 360, n)
print("rotation: %.1f deg (NCC=%.4f)" % (best[0], best[1]))
