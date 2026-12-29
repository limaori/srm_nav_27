"""Planar LiDAR obstacle processing. All live coordinates are in odom."""
from dataclasses import dataclass
import math
import numpy as np
from scipy import ndimage
from scipy.optimize import linear_sum_assignment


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
    valid = np.isfinite(xyz).all(axis=1) & (xyz[:, 2] > .065) & (xyz[:, 2] < .39)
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


def velocity_field(tracks, stamp):
    """Velocity sources at one odom acquisition, shared by MINCO and the guard."""
    sources = {}
    for tr in tracks:
        age = stamp - tr.stamp
        if tr.hits < 3 or not 0. <= age < .55 or np.linalg.norm(tr.velocity) < .40:
            continue
        # The fitted arc was observed roughly half a sweep before the end stamp.
        sources[tr.uid] = MovingFootprint(tr.forecast(stamp + .035), tr.velocity.copy(),
                                          tr.confidence(stamp), age)
    return sources


# Short, acceleration-limited rollouts. Steering a translational velocity is
# independent of the chassis/gimbal yaw on the omni drive.
_TIMES = np.arange(.05, .81, .05)
_ANGLES = np.radians(np.arange(0, 360, 7.5))
_AXES = np.column_stack((np.cos(_ANGLES), np.sin(_ANGLES)))


def rollout(candidates, velocity):
    """Displacement at each horizon sample, allowing for braking and command lag."""
    change = candidates - velocity
    limit = np.where(change @ velocity < 0., 4.9, 8.)
    ramp = np.maximum(.04, np.linalg.norm(change, axis=1) / limit)[:, None]
    moving = np.maximum(0., _TIMES - .045)
    accelerating = np.minimum(moving, ramp)
    integral = moving - accelerating + .5 * accelerating**2 / ramp
    return velocity * _TIMES[:, None] + change[:, None, :] * integral[:, :, None]


def turn_risk(paths, nearby, measured, now):
    """Soft cost for entering a fast track's swept lane during deceleration."""
    risk = np.zeros(len(paths))
    for tr, centre in zip(nearby, measured):
        if tr.axis is None or tr.cruise < 1.5 or np.linalg.norm(centre) > 4.8:
            continue
        # Measure the distance to the reachable interval along the recent
        # travel axis. A fast car cannot instantly travel at cruise speed
        # in reverse. Widen back to both directions if the estimate fades.
        offset = paths - centre
        along = offset @ tr.axis
        lateral = np.abs(offset @ np.array([-tr.axis[1], tr.axis[0]]))
        horizon = _TIMES + np.clip(now - tr.stamp, 0., .75)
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


def protect(command, position, tracks, field, now, velocity, previous, *,
            scan_stamp=None, sources=None, yield_on_turn=False):
    """Steer at MINCO speed. The optional detour guard can also slow or stop."""
    speed = np.linalg.norm(command)
    if speed < .03:
        return command
    if scan_stamp is None:
        scan_stamp = max((tr.stamp for tr in tracks), default=now)
    if sources is None:
        sources = velocity_field(tracks, scan_stamp)
    # A track may outlive its field source solely for later ID association.
    nearby = [tr for tr in tracks if (tr.stamp == scan_stamp or tr.uid in sources)
              and np.linalg.norm(tr.centre - position) < 4.8]
    if not nearby:
        return command
    direction = command / speed
    observed = np.array([tr.stamp == scan_stamp for tr in nearby])
    # The field is evaluated at control time + each trajectory sample. Never
    # accumulate a track's successive footprints along its route in the map.
    centres = np.array([sources[tr.uid].centre if tr.uid in sources else tr.centre
                        for tr in nearby]) - position
    velocities = np.array([sources[tr.uid].velocity if tr.uid in sources else np.zeros(2)
                           for tr in nearby])
    centres += velocities * max(0., now - scan_stamp)
    # The filtered state at loss of sight is also a possible braking point.
    # Only sources observed in this scan can impose a hard constraint.
    measured = np.array([tr.centre for tr in nearby]) - position
    confidence = np.array([tr.confidence(now) for tr in nearby])
    future = centres + velocities * _TIMES[:, None, None]
    nominal = rollout(command[None, :], velocity)[0]
    # Score blind sectors as uncertain occupancy.
    unseen = ~observed
    # A vehicle alongside or moving away should not perturb the MPC's
    # cornering line. Check the measured and predicted footprints and
    # possible reversals before asking for a diversion.
    check_radius = np.where(unseen, 1.44, 1.14)
    if (np.all(np.linalg.norm(nominal[:, None, :] - future, axis=-1) >
               np.maximum(1.28, check_radius)) and
            np.all(np.linalg.norm(nominal[:, None, :] - measured, axis=-1) > check_radius) and
            turn_risk(nominal[None, :], nearby, measured, now)[0] == 0. and
            (not yield_on_turn or (
                crossing_cost(nominal[None, :], nearby, measured, now)[0] == 0. and
                meeting_cost(nominal[None, :], command[None, :], previous, nearby,
                             measured, now, field, position)[0] == 0.))):
        return command

    # Default candidates preserve arrival ramps and the configured speed cap.
    # The UL detour adds one slower ring and a stop, never a faster command.
    candidates = _AXES @ np.array([[command[0], command[1]], [-command[1], command[0]]])
    if yield_on_turn:
        candidates = np.concatenate((candidates, .45 * candidates[::2], np.zeros((1, 2))))
    paths = rollout(candidates, velocity)
    # Limit the static check to the distance needed to stop from each
    # trial velocity. A safe lateral sidestep need not continue into a wall.
    duration = .23 + speed / (2 * 4.9)
    wall = field.clearance(position + paths)
    if yield_on_turn:
        # Check each candidate through its braking distance. A slower candidate
        # near a corner can be safe even if the original speed was too high.
        stop = .33 + np.linalg.norm(candidates, axis=1) / (2 * 4.9)
        wall = np.where(_TIMES <= stop[:, None], wall, np.inf).min(axis=1)
    else:
        wall = wall[:, _TIMES <= duration + .10].min(axis=1)
    separation = np.linalg.norm(paths[:, :, None, :] - future, axis=-1)
    margin = .96 + .25 * (1. - confidence) + .21 * _TIMES[:, None]
    # Only current returns have hard footprint constraints. Predictions
    # through a brief occlusion contribute confidence-weighted soft risk.
    weight = np.where(observed, 1., confidence)
    deficit = np.maximum(0., margin - separation) * weight
    worst = deficit.max(axis=(1, 2))
    # Use both minimum and sustained exposure: once the closest approach is
    # unavoidable, still favour opening the gap.
    cost = (16. * worst + 24. * deficit.max(axis=2).mean(axis=1)
            + 2. * np.maximum(0., .53 - wall)
            + .26 * np.linalg.norm(candidates - previous, axis=1)
            + .55 * np.linalg.norm(candidates - command, axis=1)
            - .90 * (candidates @ direction))
    # Score attainable progress, including the time spent reversing the
    # actual chassis velocity. A fast lateral pass beats a needless U-turn.
    advance = paths[:, -1] @ direction
    cost += 1.3 * np.maximum(0., -advance) + .45 * np.linalg.norm(candidates - velocity, axis=1)
    # Always check the latest measured footprint independently of velocity.
    distance = np.linalg.norm(paths[:, :, None, :] - measured, axis=-1)
    hard = np.where(observed, np.minimum(.74, np.linalg.norm(measured, axis=1) - .015), 0.)
    cost += 32. * np.maximum(0., hard - distance[:, :6]).max(axis=(1, 2))
    # A receding car may brake, turn, or pass through a blind sector. Keep
    # room to stop and prefer an offset over following in its wheel tracks.
    # Beyond the hard check, avoid treating the old centre of a confidently
    # moving car as occupied for the entire horizon.
    moving = np.minimum(1., np.linalg.norm(velocities, axis=1) / 1.5) * confidence
    fade = np.clip((_TIMES - .30) / .50, 0., 1.)
    shadow = np.maximum(0., 1.07 - distance) * weight * (1. - fade[:, None] * moving)
    cost += 5. * shadow.max(axis=(1, 2)) + 4. * shadow.max(axis=2).mean(axis=1)
    cost += 1.4 * turn_risk(paths, nearby, measured, now)
    if yield_on_turn:
        cost += crossing_cost(paths, nearby, measured, now)
        cost += meeting_cost(paths, candidates, previous, nearby, measured, now, field, position)
    if np.any(unseen):
        # A car can reverse while occluded. Bound the soft uncertainty
        # around the stopping and coasting hypotheses, then fade it with
        # the source confidence. No predicted point enters the costmap.
        gap = np.minimum(distance[:, :, unseen], separation[:, :, unseen])
        age = np.array([now - tr.stamp for tr in nearby])[unseen]
        spread = np.minimum(.42, (age + .35 * _TIMES[:, None]) *
                            np.linalg.norm(velocities[unseen], axis=1))
        exposure = np.maximum(0., 1.02 + spread - gap) * np.sqrt(weight[unseen])
        # At high speed the chassis may already be unable to turn clear by
        # the time the next sweep sees the car. Scale with stopping distance.
        urgency = min(1., (velocity @ velocity) / 2.5**2)
        cost += (12. + 20. * urgency) * exposure.max(axis=(1, 2))
    # Prefer a sidestep that creates room before closest approach.
    cost += 35. * (np.maximum(0., .90 - separation[:, :11]) * weight).max(axis=(1, 2))
    cost[wall < min(.395, field.clearance(position) - .005)] = np.inf
    if not np.isfinite(cost).any():
        # No statically feasible diversion. Leave the MPC's own swept-path
        # and stopping-distance checks in charge instead of forcing a turn.
        return command
    return candidates[cost.argmin()]
