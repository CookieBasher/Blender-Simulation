import math
from math import radians
import numpy as np

def triangulate(cam1, cam2, yaw1, yaw2):
    yaw1 += math.pi/2  # convert from camera forward to world forward
    yaw2 += math.pi/2
    p1 = np.array(cam1["location"])[:2].astype(float)
    p2 = np.array(cam2["location"])[:2].astype(float)
    d1 = np.array([math.cos(yaw1), math.sin(yaw1)], dtype=float)
    d2 = np.array([math.cos(yaw2), math.sin(yaw2)], dtype=float)

    def cross(a, b):
        return a[0] * b[1] - a[1] * b[0]

    denom = cross(d1, d2)
    eps = 1e-9
    if abs(denom) < eps:
        # nearly parallel: solve for closest points on the two lines and return midpoint
        A = np.column_stack((d1, -d2))
        b = p2 - p1
        try:
            ts, *_ = np.linalg.lstsq(A, b, rcond=None)
            t = ts[0]; s = ts[1]
            pt1 = p1 + d1 * t
            pt2 = p2 + d2 * s
            mid = 0.5 * (pt1 + pt2)
            return float(mid[0]), float(mid[1])
        except Exception:
            mid = 0.5 * (p1 + p2)
            return float(mid[0]), float(mid[1])

    t = cross((p2 - p1), d2) / denom
    intersection = p1 + d1 * t
    return float(intersection[0]), float(intersection[1])

def least_squares_triangulate(cams, yaws):
    A = []
    b = []
    for cam_name in cams:
        cam = cams[cam_name]
        p = np.array(cam["location"])[:2].astype(float)
        for yaw in yaws[cam_name]:
            if yaw is None:
                continue
            yaw_val = float(yaw) + math.pi/2
            d = np.array([math.cos(yaw_val), math.sin(yaw_val)], dtype=float)
            A.append(np.eye(2) - np.outer(d, d))
            b.append((np.eye(2) - np.outer(d, d)) @ p)
    A = np.concatenate(A, axis=0)
    b = np.concatenate(b, axis=0)
    try:
        pt, *_ = np.linalg.lstsq(A, b, rcond=None)
        return float(pt[0]), float(pt[1])
    except Exception:
        return None

def least_squares_triangulate_rays(rays):
    '''
    Given a list of rays (each with cam, pos, yaw), compute the point cloest to all by least squares.
    '''
    A = []
    b = []
    for ray in rays:
        cam_pos = np.array(ray["pos"][:2], dtype=float)
        yaw = float(ray["yaw"]) + math.pi/2
        d = np.array([math.cos(yaw), math.sin(yaw)], dtype=float)
        A.append(np.eye(2) - np.outer(d, d))
        b.append((np.eye(2) - np.outer(d, d)) @ cam_pos)
    A = np.concatenate(A, axis=0)
    b = np.concatenate(b, axis=0)
    try:
        pt, *_ = np.linalg.lstsq(A, b, rcond=None)
        return float(pt[0]), float(pt[1])
    except Exception:
        return "error"


# def least_squares_triangulate(cams, yaws):
#     A = []
#     b = []
#     for cam_name in cams:
#         cam = cams[cam_name]
#         p = np.array(cam["location"])[:2].astype(float)
#         for yaw in yaws[cam_name]:
#             if yaw is None:
#                 continue
#             yaw_val = float(yaw) + math.pi/2
#             d = np.array([math.cos(yaw_val), math.sin(yaw_val)], dtype=float)
#             A.append(np.eye(2) - np.outer(d, d))
#             b.append((np.eye(2) - np.outer(d, d)) @ p)
#     A = np.concatenate(A, axis=0)
#     b = np.concatenate(b, axis=0)
#     try:
#         pt, *_ = np.linalg.lstsq(A, b, rcond=None)
#         return float(pt[0]), float(pt[1])
#     except Exception:
#         return None

# def least_squares_triangulate_rays(rays):
#     A = []
#     b = []
#     for ray in rays:
#         cam_pos = np.array(ray["pos"][:2], dtype=float)
#         yaw = float(ray["yaw"]) + math.pi/2
#         d = np.array([math.cos(yaw), math.sin(yaw)], dtype=float)
#         A.append(np.eye(2) - np.outer(d, d))
#         b.append((np.eye(2) - np.outer(d, d)) @ cam_pos)
#     A = np.concatenate(A, axis=0)
#     b = np.concatenate(b, axis=0)
#     try:
#         pt, *_ = np.linalg.lstsq(A, b, rcond=None)
#         return float(pt[0]), float(pt[1])
#     except Exception:
#         return "error"