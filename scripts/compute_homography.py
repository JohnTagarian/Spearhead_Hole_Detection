#!/usr/bin/env python3

import numpy as np
import cv2

# --- camera intrinsics (from `rostopic echo /usb_cam/camera_info`) ---
# These are the values from the 2026-06-06 calibration (RMS 0.33 px). Update if
# you recalibrate.
K = np.array([[358.08109565,   0.0,         304.34395772],
              [  0.0,         359.23350929, 232.93875582],
              [  0.0,           0.0,          1.0]])
D = np.array([0.00790250, -0.00017421, 0.00405623, 0.00210120, 0.0])

# --- correspondences: (u_px, v_px) in FULL image  ->  (X_m, Y_m) on the plane ---
# >= 4 points, NOT collinear. REPLACE these with your real measurements.
CORR = [
    # ((u,   v),    (X,    Y)),
    ((150, 180),   (-0.15, 0.60)),
    ((490, 180),   ( 0.15, 0.60)),
    ((490, 360),   ( 0.15, 0.30)),
    ((150, 360),   (-0.15, 0.30)),
]

# ---------------------------------------------------------------------------
px = np.array([[c[0]] for c in CORR], dtype=np.float64)          # (N,1,2)
world = np.array([c[1] for c in CORR], dtype=np.float64)         # (N,2)

und = cv2.undistortPoints(px, K, D, P=K).reshape(-1, 2)          # undistort the pixels
H, mask = cv2.findHomography(und, world)                        # undistorted px -> world

print("=== homography (3x3, row-major) ===")
for row in np.round(H, 8):
    print("  ", row.tolist())

flat = ", ".join("%.10f" % v for v in H.flatten())
print("\n=== paste into spearhead_cam.launch ===")
print('  <rosparam param="homography">[%s]</rosparam>' % flat)

# sanity: reproject the undistorted pixels through H and compare to measured world
proj = cv2.perspectiveTransform(und.reshape(-1, 1, 2), H).reshape(-1, 2)
err = np.linalg.norm(proj - world, axis=1)
print("\n=== fit error (m) per point ===")
for (c, e) in zip(CORR, err):
    print("   pixel %-12s -> measured %-14s  err = %.4f m" % (c[0], c[1], e))
print("   max = %.4f m   mean = %.4f m" % (err.max(), err.mean()))
if err.max() > 0.02:
    print("   !! max error > 2 cm — re-check measurements / add more spread-out points")
