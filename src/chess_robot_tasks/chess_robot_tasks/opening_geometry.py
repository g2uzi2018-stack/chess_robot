"""Project the gripper footprint and test image-space overlap."""

import cv2
import numpy as np


def projected_footprint(xy, footprint, heights, base_camera, intrinsic):
    points = np.asarray(footprint) + xy
    prism = np.vstack([np.c_[points, np.full(len(points), z)] for z in heights])
    camera = (prism - base_camera[:3, 3]) @ base_camera[:3, :3]
    if not np.isfinite(camera).all() or np.any(camera[:, 2] <= 0):
        raise ValueError("抓取包络无法投影到当前相机")
    pixel = camera @ np.asarray(intrinsic).reshape(3, 3).T
    return cv2.convexHull(np.float32(pixel[:, :2] / pixel[:, 2, None])).reshape(-1, 2)


def box_overlaps_footprint(box, polygon):
    if box is None or len(box) != 4 or not np.isfinite(box).all() or box[0] >= box[2] or box[1] >= box[3]:
        return True
    x0, y0, x1, y1 = box
    rectangle = np.array([[x0, y0], [x0, y1], [x1, y1], [x1, y0]])
    # 分离轴同时检查双方边法向。仅在整框与闭凸包严格分离时证明互不相交。
    edges = np.roll(polygon, -1, axis=0) - polygon
    axes = np.vstack([np.eye(2), np.c_[-edges[:, 1], edges[:, 0]]])
    a, b = polygon @ axes.T, rectangle @ axes.T
    return not (np.any(a.max(0) < b.min(0)) or np.any(b.max(0) < a.min(0)))
