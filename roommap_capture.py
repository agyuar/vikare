#!/usr/bin/env python3
"""RealSense D415: aligned depth+color capture for room mapping.
Saves: <base>.jpg (color), <base>.depth.npy (float32 meters), <base>.intrinsic.txt
Prints a compact depth report (histogram + per-region medians).
"""
import sys
import os
import pyrealsense2 as rs
import numpy as np

base = sys.argv[1] if len(sys.argv) > 1 else "/tmp/roommap"
base = base.rstrip(".jpg")

cfg = rs.config()
cfg.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
cfg.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)

pipeline = rs.pipeline()
pipeline.start(cfg)
try:
    for _ in range(40):
        pipeline.wait_for_frames()
    prof = pipeline.get_active_profile()
    frames = pipeline.wait_for_frames()
    align = rs.align(rs.stream.color)
    af = align.process(frames)
    depth = af.get_depth_frame()
    color = af.get_color_frame()
    if not color:
        print("ERROR: no color frame"); sys.exit(1)

    cdata = np.asanyarray(color.get_data())  # HxWx3 BGR
    h, w = cdata.shape[:2]
    try:
        import cv2
        cv2.imwrite(base + ".jpg", cdata)
    except Exception:
        from PIL import Image
        Image.fromarray(cdata[:, :, ::-1]).save(base + ".jpg")

    ddata = np.asanyarray(depth.get_data())  # HxW uint16 mm
    dm = ddata.astype(np.float32) / 1000.0   # meters
    # D415 depth image is 848x480; color is 1280x720 -> resize depth to color grid
    if dm.shape != (h, w):
        try:
            import cv2
            dm = cv2.resize(dm, (w, h), interpolation=cv2.INTER_NEAREST)
        except Exception:
            pass
    np.save(base + ".depth.npy", dm)

    # intrinsics for reference
    try:
        di = depth.get_profile().as_video_stream_profile().get_intrinsics()
        ci = color.get_profile().as_video_stream_profile().get_intrinsics()
        with open(base + ".intrinsic.txt", "w") as f:
            f.write("color fx={:.3f} fy={:.3f} px={:.3f} py={:.3f} w={} h={}\n".format(
                ci.fx, ci.fy, ci.ppx, ci.ppy, w, h))
            f.write("depth fx={:.3f} fy={:.3f} px={:.3f} py={:.3f}\n".format(
                di.fx, di.fy, di.ppx, di.ppy))
    except Exception as e:
        pass

    # ---- depth report ----
    valid = dm[np.isfinite(dm) & (dm > 0.05) & (dm < 25.0)]
    print("OK {} color={}x{} valid_depth_px={} ({:.1f}%)".format(
        base, w, h, int(valid.size), 100.0 * valid.size / (h * w)))
    if valid.size:
        hs, _ = np.histogram(valid, bins=[0.5,1,1.5,2,2.5,3,4,5,6,8,10,15,25])
        print("hist(m):", dict(zip([0.5,1,1.5,2,2.5,3,4,5,6,8,10,15], [int(x) for x in hs])))
        print("overall median depth = {:.2f} m, p25={:.2f} p75={:.2f}".format(
            float(np.median(valid)), float(np.percentile(valid,25)), float(np.percentile(valid,75))))
        # regions (color grid fractions)
        def reg(y0,y1,x0,x1,label):
            r = dm[int(y0*h):int(y1*h), int(x0*w):int(x1*w)]
            rv = r[np.isfinite(r) & (r>0.05) & (r<25)]
            if rv.size > 50:
                print("  {:8s} median={:.2f}m  (n={})".format(label, float(np.median(rv)), int(rv.size)))
        reg(0.0,0.5,0.30,0.70,"center")
        reg(0.1,0.6,0.02,0.20,"left")
        reg(0.1,0.6,0.80,0.98,"right")
        reg(0.55,0.95,0.30,0.70,"floor")
        reg(0.0,0.25,0.30,0.70,"ceiling")
    print("saved:", base + ".jpg", base + ".depth.npy")
finally:
    pipeline.stop()
