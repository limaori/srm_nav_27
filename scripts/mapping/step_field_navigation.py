"""Project a single, spawn-connected driving surface from the CAD triangles."""

from collections import deque
import math

import numpy as np
from scipy.ndimage import distance_transform_edt

from step_field_mesh import triangles_and_normals


def vertical_hits(triangles, shape, origin, resolution):
    """Intersect one vertical ray per map cell, retaining the surface orientation."""
    triangles, normals = triangles_and_normals(triangles)
    hits = []
    upper = np.asarray(shape[::-1]) - 1
    origin = np.asarray(origin)
    for triangle, normal in zip(triangles, normals):
        if abs(normal[2]) < 1e-6:
            continue
        a, b, c = (triangle[:, :2] - origin) / resolution - 0.5
        vertices = np.array([a, b, c])
        x0, y0 = np.maximum(0, np.ceil(vertices.min(axis=0) - 1e-6).astype(int))
        x1, y1 = np.minimum(upper, np.floor(vertices.max(axis=0) + 1e-6).astype(int))
        if x0 > x1 or y0 > y1:
            continue
        y, x = np.mgrid[y0:y1 + 1, x0:x1 + 1]
        u, v = b - a, c - a
        determinant = u[0] * v[1] - u[1] * v[0]
        s = ((x - a[0]) * v[1] - (y - a[1]) * v[0]) / determinant
        t = (u[0] * (y - a[1]) - u[1] * (x - a[0])) / determinant
        inside = (s >= -1e-6) & (t >= -1e-6) & (s + t <= 1 + 1e-6)
        z = triangle[0, 2] + (triangle[1, 2] - triangle[0, 2]) * s + (
            triangle[2, 2] - triangle[0, 2]) * t
        if inside.any():
            hits.append(np.column_stack((y[inside] * shape[1] + x[inside],
                                         z[inside], np.full(inside.sum(), normal[2]))))
    stacked = np.concatenate(hits)
    return stacked[np.lexsort((stacked[:, 1], stacked[:, 0]))]


def supported_surface(hits, shape, vehicle_height, slope_deg, coating=0.016):
    """Select the lowest surface with a clear, signed vertical interval above it."""
    cell = hits[:, 0].astype(int)
    elevations = np.full(math.prod(shape), np.nan)
    overhead = np.full_like(elevations, np.nan)
    ends = np.r_[0, np.flatnonzero(np.diff(cell)) + 1, len(hits)]
    minimum_normal = math.cos(math.radians(slope_deg))
    for low, high in zip(ends[:-1], ends[1:]):
        _, z, nz = hits[low:high].T
        index = cell[low]
        for i in np.flatnonzero(nz >= minimum_normal):
            # Combine near-coplanar finishes, keeping the highest reachable top.
            j = np.searchsorted(z, z[i] + coating, side="right")
            ground = z[i:j][nz[i:j] >= minimum_normal].max()
            if j == len(z):
                elevations[index] = ground
                break
            following = nz[j:np.searchsorted(z, z[j] + 0.001, side="right")]
            if (following < 0).any():
                # A downward surface is the underside of a real roof. An
                # upward-only crossing is the top of a solid beneath it.
                gap = z[j] - ground
                if not np.isfinite(overhead[index]):
                    overhead[index] = gap
                if gap >= vehicle_height:
                    elevations[index] = ground
                    break
    return elevations.reshape(shape), overhead.reshape(shape)


def block_wall_cells(triangles, elevation, origin, resolution, height, step):
    """Cover near-vertical panels whose horizontal projection can miss every ray."""
    tris, normals = triangles_and_normals(triangles)
    candidates = (abs(normals[:, 2]) < 0.12) & (np.ptp(tris[:, :, 2], axis=1) > step)
    blocked = np.zeros(elevation.shape, dtype=bool)
    upper = np.asarray(elevation.shape[::-1]) - 1
    radius = resolution / math.sqrt(2)
    for triangle in tris[candidates]:
        xy = triangle[:, :2]
        z0, z1 = triangle[:, 2].min(), triangle[:, 2].max()
        lo = np.maximum(0, np.ceil((xy.min(0) - origin - radius) / resolution - 0.5).astype(int))
        hi = np.minimum(upper, np.floor((xy.max(0) - origin + radius) / resolution - 0.5).astype(int))
        if (lo > hi).any():
            continue
        x0, y0 = lo
        x1, y1 = hi
        y, x = np.mgrid[y0:y1 + 1, x0:x1 + 1]
        ground = elevation[y, x]
        intersects_height = (z1 > ground + step) & (z0 < ground + height - 0.002)
        if not intersects_height.any():
            continue
        centers = (np.stack([x, y], axis=-1) + 0.5) * resolution + origin
        for a, b in zip(triangle, np.roll(triangle, -1, axis=0)):
            edge = b[:2] - a[:2]
            length2 = edge @ edge
            delta = centers - a[:2]
            if length2 <= 1e-12:
                near = np.sum(delta**2, axis=-1) <= radius**2
                blocked[y, x] |= near & (max(a[2], b[2]) > ground + step) & (
                    min(a[2], b[2]) < ground + height - 0.002)
                continue
            projection = (delta @ edge) / length2
            perpendicular = delta - projection[..., None] * edge
            reach2 = radius**2 - np.sum(perpendicular**2, axis=-1)
            reach = np.sqrt(np.maximum(reach2, 0.0) / length2)
            lo = np.maximum(0.0, projection - reach)
            hi = np.minimum(1.0, projection + reach)
            low = a[2] + lo * (b[2] - a[2])
            high = a[2] + hi * (b[2] - a[2])
            # Ground contact uses the edge's height inside the cell, not a
            # triangle endpoint elsewhere on a long inclined seam.
            blocked[y, x] |= (reach2 >= 0) & (lo <= hi) & (
                np.maximum(low, high) > ground + step) & (
                np.minimum(low, high) < ground + height - 0.002)
    return blocked


def reachable_surface(elevation, starts, step_limit):
    free = np.zeros(elevation.shape, dtype=bool)
    for start in starts:
        if not np.isfinite(elevation[start]):
            raise ValueError(f"seed cell {start} has no supported standing surface")
        free[start] = True
    queue = deque(starts)
    ny, nx = elevation.shape
    while queue:
        y, x = queue.popleft()
        height = elevation[y, x]
        for j, i in ((y - 1, x), (y + 1, x), (y, x - 1), (y, x + 1)):
            if (0 <= j < ny and 0 <= i < nx and not free[j, i]
                    and abs(elevation[j, i] - height) <= step_limit):
                free[j, i] = True
                queue.append((j, i))
    # A 2D planner cannot distinguish two adjacent reachable tiers. Keep the
    # lip of a drop blocked even when both tiers connect by a ramp elsewhere.
    blocked = np.zeros_like(free)
    delta = elevation[1:, :] - elevation[:-1, :]
    blocked[1:, :] |= free[:-1, :] & (delta > step_limit)
    blocked[:-1, :] |= free[1:, :] & (delta < -step_limit)
    delta = elevation[:, 1:] - elevation[:, :-1]
    blocked[:, 1:] |= free[:, :-1] & (delta > step_limit)
    blocked[:, :-1] |= free[:, 1:] & (delta < -step_limit)
    return free & ~blocked


def grid_clearance(free, resolution):
    return distance_transform_edt(np.pad(free, 1))[1:-1, 1:-1] * resolution - (
        resolution / math.sqrt(2)
    )
