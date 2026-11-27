"""Shared scan-to-workcell geometry and pose fitting."""
import math

import numpy as np
from scipy.optimize import least_squares
from layout_geometry import boxes


def rotate(xy, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return xy @ np.array([[c, s], [-s, c]])


def compose(parent, child):
    return np.r_[parent[:2] + rotate(child[:2], parent[2]), parent[2] + child[2]]


def inverse(pose):
    return np.r_[rotate(-pose[:2], -pose[2]), -pose[2]]


def reference_segments(sdf, height, interior_walls=False):
    segments = []
    walls = list(boxes(sdf, {'warehouse_perimeter'})) if interior_walls else []
    center = np.mean([(box[0], box[1]) for box in walls], axis=0) if walls else None
    for name in ('warehouse_perimeter', 'fixed_island', 'west_landmark_cabinet', 'ic_tray_rack_metal'):
        for x, y, z, yaw, (sx, sy, sz), _ in boxes(sdf, {name}):
            if abs(z - height) > sz / 2:
                continue
            corners = np.array([[-sx, -sy], [sx, -sy], [sx, sy], [-sx, sy]]) / 2
            corners = np.array([x, y]) + rotate(corners, yaw)
            edges = list(zip(corners, np.roll(corners, -1, axis=0)))
            if name == 'warehouse_perimeter' and interior_walls:
                # Only the long wall face facing the room is visible from inside.
                first = 0 if sx >= sy else 1
                long_edges = [edges[first], edges[first + 2]]
                segments.append(min(long_edges, key=lambda edge: np.linalg.norm((edge[0] + edge[1]) / 2 - center)))
            else:
                segments.extend(edges)
    return np.array(segments)



class ScanMatcher:
    def __init__(self, layout, laser, interior_walls=False):
        self.laser_offset = np.array([laser[0], laser[1], laser[3]])
        segments = reference_segments(layout, laser[2], interior_walls=interior_walls)
        self.starts = segments[:, 0]
        self.vectors = segments[:, 1] - self.starts
        self.lengths_squared = np.sum(self.vectors ** 2, axis=1)

    def distances(self, base_pose, points):
        laser_pose = compose(base_pose, self.laser_offset)
        points = laser_pose[:2] + rotate(points, laser_pose[2])
        offsets = points[:, None] - self.starts
        fraction = np.sum(offsets * self.vectors, axis=2) / self.lengths_squared
        delta = offsets - np.clip(fraction, 0, 1)[:, :, None] * self.vectors
        return np.sqrt(np.min(np.sum(delta ** 2, axis=2), axis=1))

    def fit(self, scan, seed):
        ranges = np.array(scan.ranges)
        angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment
        valid = (ranges > 0.45) & (ranges < scan.range_max)
        points = ranges[valid, None] * np.column_stack((np.cos(angles[valid]), np.sin(angles[valid])))
        points = points[::2]
        points = points[self.distances(seed, points) < 0.16]
        if len(points) < 24:
            return None
        fit = least_squares(self.distances, seed, args=(points,), diff_step=1e-5,
                            loss='soft_l1', f_scale=0.008, max_nfev=18)
        residual = float(np.median(self.distances(fit.x, points)))
        if residual > 0.022 or np.linalg.svd(fit.jac, compute_uv=False)[-1] < 1.0:
            return None
        return fit.x, points, residual
