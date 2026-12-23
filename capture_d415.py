#!/usr/bin/env python3
"""RealSense D415 still capture: RGB jpg + center depth distance.
Usage: python3 capture_d415.py <output.jpg>
"""
import sys
import pyrealsense2 as rs
import numpy as np

out = sys.argv[1] if len(sys.argv) > 1 else "/tmp/d415.jpg"

try:
    import cv2
    HAVE_CV2 = True
except ImportError:
    HAVE_CV2 = False

pipeline = rs.pipeline()
pipeline.start(rs.config())
try:
    # warmup: let auto-exposure settle
    for _ in range(30):
        pipeline.wait_for_frames()
    frames = pipeline.wait_for_frames()
    depth_frame = frames.get_depth_frame()
    color_frame = frames.get_color_frame()
    if not color_frame:
        print("ERROR: no color frame")
        sys.exit(1)
    data = np.asanyarray(color_frame.get_data())  # RGB
    w = color_frame.width if isinstance(color_frame.width, int) else color_frame.width()
    h = color_frame.height if isinstance(color_frame.height, int) else color_frame.height()
    if HAVE_CV2:
        cv2.imwrite(out, cv2.cvtColor(data, cv2.COLOR_RGB2BGR))
    else:
        from PIL import Image
        Image.fromarray(data).save(out)
    center = -1.0
    if depth_frame:
        try:
            d = depth_frame.get_distance
            center = d(w // 2, h // 2) if callable(d) else float(d[w // 2, h // 2]) / 1000.0
        except Exception:
            try:
                dm = np.asanyarray(depth_frame.get_data())
                center = float(dm[h // 2, w // 2]) / 1000.0
            except Exception:
                center = -1.0
    print("OK {} color={}x{} center_depth={}m".format(out, w, h, round(center, 2)))
finally:
    pipeline.stop()
