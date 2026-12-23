#!/usr/bin/env python3
"""Objective rotation measurement between two top-down photos of the Roomba.
Method: find the dark center button (rotation-symmetric, always at disc
center) in each image via local search, crop a square patch, then search
the rotation angle theta that maximizes normalized cross-correlation
between the two patches. The bumper arc breaks rotational symmetry, so
the peak locks onto the true rotation.
Usage: measure_rotation.py <before.jpg> <after.jpg>
"""
import sys
import cv2
import numpy as np

def find_button_center(img, hint, win=90, radius=(12, 30)):
    """Find the darkest compact blob near the hint point (center button)."""
    h, w = img.shape[:2]
    x0, y0 = hint
    xa, ya = max(0, x0 - win), max(0, y0 - win)
    xb, yb = min(w, x0 + win), min(h, y0 + win)
    roi = img[ya:yb, xa:xb]
    gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
    # dark blob = button
    _, th = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
    th = cv2.morphologyEx(th, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    cs, _ = cv2.findContours(th, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best, best_a = None, 0
    for c in cs:
        a = cv2.contourArea(c)
        r2 = a / np.pi
        if a < 150 or a > 4000:
            continue
        M = cv2.moments(c)
        if M["m00"] == 0:
            continue
        cx, cy = M["m10"] / M["m00"] + xa, M["m01"] / M["m00"] + ya
        # prefer blobs near the hint and roughly circular
        dist = np.hypot(cx - x0, cy - y0)
        if dist > win * 0.8:
            continue
        score = a - dist * 5
        if score > best_a:
            best_a = score
            best = (cx, cy)
    return best

def crop(img, c, size=96):
    h, w = img.shape[:2]
    x, y = int(c[0]), int(c[1])
    half = size // 2
    xa, ya = max(0, x - half), max(0, y - half)
    patch = img[ya:ya + size, xa:xa + size].copy()
    # pad if edge
    if patch.shape[0] < size or patch.shape[1] < size:
        full = np.zeros((size, size, 3), np.uint8)
        full[:patch.shape[0], :patch.shape[1]] = patch
        patch = full
    return patch

def ncc_rotated(a, b, center_frac=0.5):
    a32 = a.astype(np.float64)
    b32 = b.astype(np.float64)
    best = (-2, 0)
    h = a32.shape[0]
    cx = cy = h * center_frac
    for deg in range(0, 360, 3):
        M = cv2.getRotationMatrix2D((cx, cy), deg, 1.0)
        ar = cv2.warpAffine(a32, M, (h, h), flags=cv2.INTER_LINEAR,
                            borderMode=cv2.BORDER_REPLICATE)
        num = np.sum((ar - ar.mean()) * (b32 - b32.mean()))
        den = np.hypot(np.sqrt(np.sum((ar - ar.mean()) ** 2)),
                       np.sqrt(np.sum((b32 - b32.mean()) ** 2)))
        ncc = num / den if den > 0 else -2
        if ncc > best[0]:
            best = (ncc, deg)
    # refine +/- 3
    d0 = best[1]
    for deg in range(max(0, d0 - 3), 360 if d0 + 3 <= 360 else 361, 1):
        deg = deg % 360
        M = cv2.getRotationMatrix2D((cx, cy), deg, 1.0)
        ar = cv2.warpAffine(a32, M, (h, h), flags=cv2.INTER_LINEAR,
                            borderMode=cv2.BORDER_REPLICATE)
        num = np.sum((ar - ar.mean()) * (b32 - b32.mean()))
        den = np.hypot(np.sqrt(np.sum((ar - ar.mean()) ** 2)),
                       np.sqrt(np.sum((b32 - b32.mean()) ** 2)))
        ncc = num / den if den > 0 else -2
        if ncc > best[0]:
            best = (ncc, deg)
    return best

def main():
    before = cv2.imread(sys.argv[1])
    after = cv2.imread(sys.argv[2])
    # robot hint: search whole image for the white disc near lower half
    # simpler: use a coarse scan with the button finder over a grid in lower half
    h, w = before.shape[:2]
    cands = []
    for gx in range(120, w - 60, 60):
        for gy in range(h // 2, h - 40, 40):
            cb = find_button_center(before, (gx, gy), win=70)
            if cb:
                cands.append(cb)
    if not cands:
        print("ERROR: button not found in before")
        sys.exit(1)
    # cluster roughly (take the one with most dark pixels nearby -> true center)
    def darkscore(img, c):
        x, y = int(c[0]), int(c[1])
        p = img[max(0, y - 45):y + 45, max(0, x - 45):x + 45]
        g = cv2.cvtColor(p, cv2.COLOR_BGR2GRAY)
        return (g < 100).sum()
    c_before = max(set(cands), key=lambda c: darkscore(before, c))
    cands_a = []
    for gx in range(120, w - 60, 60):
        for gy in range(h // 2, h - 40, 40):
            ca = find_button_center(after, (gx, gy), win=70)
            if ca:
                cands_a.append(ca)
    if not cands_a:
        print("ERROR: button not found in after")
        sys.exit(1)
    c_after = max(set(cands_a), key=lambda c: darkscore(after, c))
    print("centers: before=(%.0f,%.0f) after=(%.0f,%.0f) shift=(%.0f,%.0f)px"
          % (c_before[0], c_before[1], c_after[0], c_after[1],
             c_after[0] - c_before[0], c_after[1] - c_before[1]))
    a = crop(before, c_before)
    b = crop(after, c_after)
    ncc, deg = ncc_rotated(a, b)
    print("rotation A->B: %.1f deg (NCC=%.3f)" % (deg, ncc))

main()
