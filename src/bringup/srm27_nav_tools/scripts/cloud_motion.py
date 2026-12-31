"""Planar LiDAR obstacle processing. All live coordinates are in odom."""
from dataclasses import dataclass
import math
import numpy as np
from scipy import ndimage
from scipy.optimize import linear_sum_assignment
from scipy.spatial.transform import Rotation


try:
    import _srm27_guard as geometry
except ModuleNotFoundError:
    geometry = None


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


class FlatFloor:
    """Estimate the plane of a level arena from the current LiDAR pose only."""

    def __init__(self, lidar):
        self.frame = lidar['link_name']
        self.height = float(lidar['xyz'][2])
        # The mounting rotation takes LiDAR vectors to the level robot frame.
        self.up = Rotation.from_euler('xyz', lidar['rpy']).as_matrix()[2]

    def plane(self, origin, quaternion):
        origin = np.asarray(origin, dtype=float)
        if (not np.isfinite(origin).all() or abs(origin[2] - self.height) > .40 or
                not .99 < np.linalg.norm(quaternion) < 1.01):
            return None
        up = Rotation.from_quat(quaternion).apply(self.up)
        if up[2] < .998:
            return None
        return up, self.height - origin @ up


def obstacle_mask(xyz, field, plane=None, stats=None):
    """Keep absolute-height candidates except for supported, same-scan ground."""
    z = xyz[:, 2]
    finite = np.isfinite(xyz).all(axis=1)
    valid = finite & (z > .065) & (z < .39)
    if plane is None:
        return valid
    up, offset = plane
    with np.errstate(invalid='ignore'):
        height = xyz @ up + offset
    ground = finite & (np.abs(height) < .025)
    if np.count_nonzero(ground & (z > .065)) < 4:
        return valid
    # Require support in two directions. A single vehicle edge or wall
    # cannot establish a floor. Never rewrite the shared PointCloud2 data.
    xy = xyz[ground, :2]
    xy = xy[field.clearance(xy) > .20]
    if len(xy) < 50:
        return valid
    delta = xy - xy.mean(axis=0)
    if np.linalg.eigvalsh(delta.T @ delta)[0] < .012 * len(xy):
        return valid
    recovered = finite & (z >= .39) & (height > .065) & (height < .39)
    if stats is not None:
        stats.update(floor_support=len(xy), floor_removed=int(np.count_nonzero(ground & valid)),
                     floor_recovered=int(np.count_nonzero(recovered)))
    return (valid & ~ground) | recovered


def components(cells):
    """Label occupied 8 cm bins in scan order. The range filter leaves a three-cell border."""
    if geometry is not None:
        return geometry.components(cells)
    mask = np.zeros((145, 145), dtype=bool)
    mask[cells[:, 0], cells[:, 1]] = True
    labels, _ = ndimage.label(ndimage.maximum_filter(mask, size=3))
    return labels[cells[:, 0], cells[:, 1]]


def detect(xyz, position, field, *, plane=None, stats=None):
    """Group fresh above-ground returns and fit the visible face of a chassis."""
    valid = obstacle_mask(xyz, field, plane, stats)
    xy = xyz[valid, :2]
    delta = xy - position
    radius2 = np.sum(delta * delta, axis=1)
    keep = (radius2 > .29**2) & (radius2 < 5.5**2) & (field.clearance(xy) > .16)
    xy = xy[keep]
    if len(xy) < 4:
        return []
    # Raster components keep runtime bounded even at very short range.
    cells = np.floor((xy - position) / .08).astype(int) + 72
    groups = components(cells)
    precision = xy.dtype if xy.dtype.kind == 'f' else float
    if geometry is not None:
        # Accumulate the small least-squares systems in double precision.
        # Preserve the input scan precision at the tracker boundary.
        fitted = geometry.centres(xy, groups, position).astype(precision, copy=False)
        return list(fitted[field.clearance(fitted) > .28]) if len(fitted) else []
    centres = []
    # Count singletons once. Ignore sparse speckles before scanning the point
    # array for each label. Preserve acquisition order within each group.
    for label in np.flatnonzero(np.bincount(groups) >= 4):
        points = xy[groups == label].astype(float, copy=False)
        span = np.linalg.norm(np.ptp(points, axis=0))
        if not .08 < span < .93:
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
        centre = centre.astype(precision, copy=False)
        if field.clearance(centre) > .28:
            centres.append(centre)
    return centres


@dataclass
class Track:
    uid: int
    stamp: float
    centre: np.ndarray
    velocity: np.ndarray
    hits: int = 1
    # Preserve the recent direction during braking and the first frames
    # of a reversal, when a single velocity estimate is least reliable.
    axis: np.ndarray = None
    cruise: float = 0.
    innovation: np.ndarray = None

    def forecast(self, now):
        # No indefinite extrapolation through occlusions or a reversal.
        dt = min(.56, max(0., now - self.stamp))
        return self.centre + self.velocity * dt

    def update(self, stamp, measured):
        dt = stamp - self.stamp
        error = measured - self.forecast(stamp)
        if dt > .24:
            # Only trust the displacement across a blind sector when the
            # reacquired center agrees with the previous motion estimate.
            if dt < .60 and np.linalg.norm(error) <= .34:
                self.velocity = .35 * self.velocity + .65 * (measured - self.centre) / dt
            else:
                self.velocity *= .20
            self.centre = measured
            self.cruise *= .7
        else:
            # Consecutive innovations in the same direction indicate a turn
            # or acceleration. Isolated jitter gets a lower velocity gain.
            self.centre = measured - .18 * error
            if self.hits < 3:
                beta = .56
            elif np.linalg.norm(error) >= .11:
                beta = .67
            elif self.innovation is not None and self.innovation @ error >= .0015:
                beta = .58
            else:
                beta = .20
            self.velocity += beta * error / max(.04, dt)
        self.innovation = error if dt < .10 else None
        self.velocity *= min(1., 3.5 / max(.01, np.linalg.norm(self.velocity)))
        speed = np.linalg.norm(self.velocity)
        self.cruise = max(speed, self.cruise * math.exp(-dt / 1.2))
        if speed > 1.35:
            axis = self.velocity / speed
            if self.axis is not None:
                if self.axis @ axis < 0.:
                    axis = -axis
                axis = self.axis * .75 + axis * .25
            self.axis = axis / np.linalg.norm(axis)
        self.stamp = stamp
        self.hits += 1

    def confidence(self, now):
        return min(1., self.hits / 4.) * max(0., 1. - (now - self.stamp) / .55)


class Tracker:
    """Associate odom observations once per acquisition, independent of ROS time jitter."""

    def __init__(self):
        self.tracks = []
        self.uid = 0
        self.stamp = -math.inf

    def update(self, stamp, measured):
        if stamp <= self.stamp:
            return
        self.stamp = stamp
        self.tracks = [tr for tr in self.tracks
                       if stamp - tr.stamp < (1.12 if tr.hits >= 3 else .20)]
        used = set()
        if self.tracks and measured:
            predicted = np.stack([tr.forecast(stamp) for tr in self.tracks])
            dist = np.linalg.norm(predicted[:, None, :] - measured, axis=2)
            # A vehicle that braked while occluded may be closer to the
            # last observation than to the extrapolation. Prefer recent
            # matches, but avoid creating a second track at a reversal.
            last = np.stack([tr.centre for tr in self.tracks])
            age = np.array([stamp - tr.stamp for tr in self.tracks])[:, None]
            dist = np.minimum(dist, np.linalg.norm(last[:, None, :] - measured, axis=2) + .13)
            dist[dist > np.minimum(1.32, .26 + 2.7 * age)] = 1.e3
            dist += .42 * age
            for i, j in zip(*linear_sum_assignment(dist)):
                if dist[i, j] < 1.e3:
                    self.tracks[i].update(stamp, measured[j])
                    used.add(j)
        for j, centre in enumerate(measured):
            if j not in used:
                self.uid += 1
                self.tracks.append(Track(self.uid, stamp, centre, np.zeros(2)))


@dataclass(frozen=True)
class MovingFootprint:
    centre: np.ndarray
    velocity: np.ndarray
    confidence: float
    age: float
    radius: float = .275


def velocity_field(tracks, stamp, *, static_map=None):
    """Velocity sources at one odom acquisition, shared by MINCO and the guard."""
    sources = {}
    for tr in tracks:
        age = stamp - tr.stamp
        if tr.hits < 3 or not 0. <= age < .55:
            continue
        if np.linalg.norm(tr.velocity) < .40:
            # MINCO also needs a footprint at a reversal. Keep persistent
            # stationary returns only in open space, away from mapped walls.
            if static_map is None or (tr.cruise < .40 and
                                      (tr.hits < 5 or static_map.clearance(tr.centre) < .52)):
                continue
        # The fitted arc was observed roughly half a sweep before the end stamp.
        sources[tr.uid] = MovingFootprint(tr.forecast(stamp + .035), tr.velocity.copy(),
                                          tr.confidence(stamp), age)
    return sources


# Short, acceleration-limited rollouts. Steering a translational velocity is
# independent of the chassis/gimbal yaw on the omni drive.
_TIMES = np.arange(.05, .81, .05)


def turn_risk(paths, nearby, measured, now, sample_times=None):
    """Soft cost for entering a fast track's swept lane during deceleration."""
    if paths.ndim != 3 or paths.shape[2] != 2:
        raise ValueError('paths must be candidate x time x xy')
    if sample_times is None:
        sample_times = (_TIMES if paths.shape[1] == len(_TIMES)
                        else np.arange(paths.shape[1], dtype=float) * .05)
    sample_times = np.asarray(sample_times, dtype=float)
    if sample_times.shape != (paths.shape[1],) or not np.isfinite(sample_times).all():
        raise ValueError('sample_times must match paths')
    risk = np.zeros(len(paths))
    for tr, centre in zip(nearby, measured):
        if tr.axis is None or tr.cruise < 1.5 or np.linalg.norm(centre) > 4.8:
            continue
        # Measure the distance to the reachable interval along the recent
        # travel axis. A fast car cannot instantly travel at cruise speed
        # in reverse. Widen back to both directions if the estimate fades.
        if geometry is not None:
            risk = np.maximum(risk, geometry.turn_risk(
                paths, sample_times, centre, tr.axis, tr.cruise, tr.velocity @ tr.axis,
                tr.confidence(now), now - tr.stamp))
            continue
        offset = paths - centre
        along = offset @ tr.axis
        lateral = np.abs(offset @ np.array([-tr.axis[1], tr.axis[0]]))
        horizon = sample_times + np.clip(now - tr.stamp, 0., .75)
        extent = tr.cruise * horizon + .35
        axial_speed = tr.velocity @ tr.axis
        # Integrate full braking into a reversal, capped at cruise speed.
        ramp = np.minimum(horizon, (abs(axial_speed) + tr.cruise) / 12.)
        recover = ((abs(axial_speed) + tr.cruise) * ramp - 6. * ramp**2)
        clearance = recover * tr.confidence(now) * min(1., abs(axial_speed) / tr.cruise)
        outside = np.maximum(np.abs(along) - extent,
                             clearance - extent - np.sign(axial_speed) * along)
        gap = np.hypot(lateral, np.maximum(0., outside))
        penalty = np.maximum(0., 1.02 - gap)
        weight = max(.10, 1. - max(0., now - tr.stamp - .16) / .75)
        risk = np.maximum(risk, weight * (4. * penalty.max(axis=1) + 6. * penalty.mean(axis=1)))
    return risk


def crossing_cost(paths, tracks, measured, now):
    """Penalize crossing a vehicle's lane if it can reverse before we clear it."""
    cost = np.zeros(len(paths))
    # MPC may stop a diversion at the next replan. Check where we would
    # coast to rest after 250 ms, not only where a full sidestep would end.
    # The final sample allows the other car to reverse during that stop.
    replan = np.searchsorted(_TIMES, .25)
    speed_at_replan = (paths[:, replan] - paths[:, replan - 1]) / (_TIMES[replan] - _TIMES[replan - 1])
    stopped = paths[:, replan] + speed_at_replan * (
        .045 + np.linalg.norm(speed_at_replan, axis=1, keepdims=True) / (2 * 4.9))
    samples = np.concatenate((paths, stopped[:, None, :]), axis=1)
    times = np.append(_TIMES, 1.25)
    for track, centre in zip(tracks, measured):
        if track.hits < 4:
            continue
        fast = track.axis is not None and track.cruise >= 1.5
        if fast:
            axis = track.axis
        else:
            # At low speed the previous high-speed axis is stale. A short
            # reversal can still intercept a robot leaving a narrow lane.
            magnitude = np.linalg.norm(track.velocity)
            if magnitude < .55:
                continue
            axis = track.velocity / magnitude
        normal = np.array([-axis[1], axis[0]])
        lateral = -centre @ normal
        if abs(lateral) < (.50 if fast else .25):
            continue
        # A moving car can either coast or brake into a U-turn. Integrate the
        # reverse acceleration up to its observed cruising speed, then saturate.
        dt = times + max(0., now - track.stamp) + .035
        cruise = track.cruise
        if fast:
            # If the other vehicle is still braking at the far end of a
            # crossing, allow for its return before committing across its lane.
            # Include time for MPC to replan and clear the stopped position.
            dt[-1] += .40
        speed = np.clip(track.velocity @ axis, -cruise, cruise)

        def reach(v):
            ramp = np.minimum(dt, (cruise - v) / 12.)
            return v * ramp + 6. * ramp**2 + (dt - ramp) * cruise

        along = (samples - centre) @ axis
        beyond = np.maximum(0., np.maximum(along - reach(speed), -along - reach(-speed)))
        near_side = np.sign(lateral) * (samples @ normal) + abs(lateral)
        clearance = np.hypot(beyond, np.maximum(near_side, 0.))
        intrusion = np.maximum(0., (.93 if fast else .80) - clearance)
        cost = np.maximum(cost, track.confidence(now) * (
            28. * intrusion.max(axis=1) + 14. * intrusion.mean(axis=1)))
    return cost


def meeting_cost(paths, candidates, previous, tracks, measured, now, field, position):
    """Clear a fast vehicle's lane early, even while MPC is steering across it."""
    cost = np.zeros(len(paths))
    for track, centre in zip(tracks, measured):
        if track.hits < 3 or track.cruise < 1.5 or track.axis is None:
            continue
        # A correction back to the global route can be perpendicular to the
        # oncoming vehicle. Orient its axis using the observation, not the MPC.
        axis = track.axis if track.axis @ centre > 0. else -track.axis
        ahead = centre @ axis
        closing = -track.velocity @ axis
        if not .25 < ahead < 4.6 or closing < -.5:
            continue
        normal = np.array([-axis[1], axis[0]])
        lateral = -centre @ normal
        if abs(lateral) >= 1.25:
            continue
        # During braking allow a short acceleration back to cruising speed.
        # Do not let a distant vehicle at rest prevent normal progress.
        if ahead > 1.20 * track.cruise + .55 and closing < .7:
            continue
        # Prefer the near side and preserve an existing sidestep. On the
        # axis, discard a pinched side before the chassis gets trapped there.
        side = lateral
        if abs(lateral) < .36:
            side += .28 * (previous @ normal)
            encounter = position - lateral * normal + axis * min(.80, ahead * .25)
            room = field.clearance(encounter + np.array([-1., 1.])[:, None] * normal)
            if room.min() < .53 and room.max() > .70:
                side = room[1] - room[0]
        distance = lateral + paths @ normal
        gap = np.abs(distance) if abs(side) < .06 else np.sign(side) * distance
        # Leave enough speed in reserve to steer away if the car turns.
        forward = np.maximum(0., candidates @ axis - 1.65)
        deficit = np.maximum(0., 1.10 - gap[:, 5:])
        risk = 13. * deficit.mean(axis=1) + 3. * forward * max(0., 1. - abs(lateral))
        cost = np.maximum(cost, track.confidence(now) * risk)
    return cost
