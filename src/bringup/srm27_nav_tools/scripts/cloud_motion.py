"""Planar LiDAR obstacle processing. All live coordinates are in odom."""
import math
import numpy as np
from scipy import ndimage


class FloorMap:
    """Static geometry separates known walls/ledges from objects on the floor."""

    def __init__(self, data, resolution, origin):
        self.distance = ndimage.distance_transform_edt(data == 0) * resolution
        self.resolution = resolution
        self.origin = np.array(origin)
        self.set_transform(0., 0., 0.)

    def set_transform(self, x, y, yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        self.rotation = np.array([[c, s], [-s, c]])
        self.offset = np.array([x, y]) - self.origin

    def clearance(self, xy):
        cells = np.floor((xy @ self.rotation + self.offset) / self.resolution).astype(int)
        i, j = cells[..., 0], cells[..., 1]
        h, w = self.distance.shape
        valid = (0 <= i) & (i < w) & (0 <= j) & (j < h)
        return self.distance[np.where(valid, j, 0), np.where(valid, i, 0)] * valid


def detect(xyz, position, field):
    """Group fresh above-ground returns and fit the visible face of a chassis."""
    valid = np.isfinite(xyz).all(axis=1) & (xyz[:, 2] > .065) & (xyz[:, 2] < .35)
    xy = xyz[valid, :2]
    delta = xy - position
    radius2 = np.sum(delta * delta, axis=1)
    keep = (radius2 > .29**2) & (radius2 < 5.5**2) & (field.clearance(xy) > .16)
    xy = xy[keep]
    if len(xy) < 4:
        return []
    # Raster components keep runtime bounded even at very short range.
    cells = np.floor((xy - position) / .08).astype(int) + 72
    mask = np.zeros((145, 145), dtype=bool)
    mask[cells[:, 0], cells[:, 1]] = True
    labels, _ = ndimage.label(ndimage.maximum_filter(mask, size=3))
    groups = labels[cells[:, 0], cells[:, 1]]
    centres = []
    for label in np.unique(groups):
        points = xy[groups == label]
        span = np.linalg.norm(np.ptp(points, axis=0))
        if len(points) < 4 or not .08 < span < .93:
            continue
        # Centre of a partial arc is biased towards the sensor. Fit with a
        # fixed chassis radius and a small prior for nearly edge-on returns.
        centre = points.mean(axis=0)
        view = centre - position
        centre += .22 * view / max(np.linalg.norm(view), .01)
        for _ in range(3):
            diff = centre - points
            length = np.maximum(np.linalg.norm(diff, axis=1), 1.e-4)
            jac = diff / length[:, None]
            step = np.linalg.solve(jac.T @ jac + .08 * len(points) * np.eye(2),
                                   jac.T @ (.274 - length))
            centre += step
        if field.clearance(centre) > .28:
            centres.append(centre)
    return centres


def protect(command, position, obstacles, field):
    """Choose the smallest safe change to the requested translational velocity."""
    speed = np.linalg.norm(command)
    if speed < .03 or not obstacles:
        return command
    rel = np.array(obstacles) - position
    direction = command / speed
    along = rel @ direction
    cross = np.abs(rel @ np.array([-direction[1], direction[0]]))
    if not np.any((along > -.1) & (along < 1.0 + .65 * speed) & (cross < 1.05)):
        return command
    turns = np.radians([0, 25, -25, 45, -45, 65, -65, 85, -85, 100, -100])
    axes = np.column_stack((np.cos(turns), np.sin(turns)))
    axes = axes @ np.array([[direction[0], direction[1]], [-direction[1], direction[0]]])
    candidates = axes * min(speed, 1.35)
    steps = np.arange(.05, .71, .05)
    paths = candidates[:, None, :] * steps[None, :, None]
    wall = field.clearance(position + paths).min(axis=1)
    gap = np.linalg.norm(paths[:, :, None, :] - rel, axis=-1).min(axis=(1, 2))
    end_gap = np.linalg.norm(paths[:, -1:, :] - rel, axis=-1).min(axis=1)
    score = (axes @ direction + 2.3 * np.minimum(gap, 1.15)
             + .9 * np.minimum(end_gap, 1.3) + np.minimum(wall, .65))
    score[(wall < .44) | (gap < min(.90, np.linalg.norm(rel, axis=1).min() - .002))] = -np.inf
    if np.isfinite(score).any():
        return candidates[np.argmax(score)]
    return np.zeros(2)
