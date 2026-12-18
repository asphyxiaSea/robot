"""Estimate a visible surface point from a box on rectified, registered RGB-D."""
import numpy as np


def locate(depth_m, box, projection, *, limits=(0.15, 8.0)):
    """Use float metres, original RGB xyxy pixels and projection matrix (3x4).
    Return optical XYZ in metres (right, down, forward), or None if unreliable.
    Caller must verify time sync and depth registration to the RGB frame.
    """
    depth = np.asarray(depth_m)
    if depth.ndim != 2 or depth.dtype.kind != "f":
        raise ValueError("Expected a floating-point depth image in metres")
    h, w = depth.shape
    p = np.asarray(projection, dtype=float).reshape(3, 4)
    fx, fy = p[0, 0], p[1, 1]
    if not np.isfinite(p).all() or min(fx, fy) <= 0:
        raise ValueError("Invalid rectified projection")
    x1, y1, x2, y2 = box
    if not (0 <= x1 < x2 <= w and 0 <= y1 < y2 <= h):
        return None
    u, v = (x1+x2)/2, (y1+y2)/2
    dx, dy = (x2-x1)*0.2, (y2-y1)*0.2
    roi = depth[int(np.ceil(v-dy)):int(np.ceil(v+dy)),
                int(np.ceil(u-dx)):int(np.ceil(u+dx))]
    valid = roi[np.isfinite(roi) & (roi >= limits[0]) & (roi <= limits[1])]
    if valid.size < max(9, roi.size*0.5):
        return None
    z = float(np.median(valid))
    if np.count_nonzero(abs(valid-z) <= max(0.05, z*0.05)) < valid.size*0.7:
        return None
    return ((u-p[0, 2])*z/fx, (v-p[1, 2])*z/fy, z)
