"""Time-aligned local velocity selection. Coordinates are odom metres, ROS seconds."""
from collections import deque
from dataclasses import dataclass
import math
from time import perf_counter

import numpy as np

try:
    import _srm27_guard as geometry
except ModuleNotFoundError:  # Offline tests can run directly from the source tree.
    geometry = None

from cloud_motion import crossing_cost, meeting_cost, turn_risk, velocity_field

STEP = .05
TIMES = np.arange(31) * STEP
# Candidate zero is always the requested translation. Slow rings preserve the
# command direction. Lateral samples are only used when timing alone is costly.
_BEARINGS = np.deg2rad([8, -8, 16, -16, 25, -25, 36, -36, 52, -52, 72, -72, 90, -90])
_SIDE = np.column_stack((np.cos(_BEARINGS), np.sin(_BEARINGS)))
_RINGS = np.vstack((np.column_stack((np.arange(10, 0, -1) / 10., np.zeros(10))),
                    np.zeros((1, 2)), _SIDE, .70 * _SIDE, .4 * _SIDE))
_STOP = 10
# Reserve backwards motion for escaping a vehicle which will hit even a
# braking robot. Do not let it compete in ordinary progress scoring.
_ESCAPE = np.deg2rad([110, -110, 135, -135, 165, -165, 180])
_RINGS = np.vstack((_RINGS, np.column_stack((np.cos(_ESCAPE), np.sin(_ESCAPE)))))
_REVERSE_START = len(_RINGS) - len(_ESCAPE)
# Only after every straight speed fails, check whether a small retreat
# avoids the intrusion. A full-speed reversal needlessly carries the
# chassis past a usable opening while the next trajectory is being built.
_SUPERVISED_ESCAPE = np.vstack((_RINGS, .55*_RINGS[_REVERSE_START:],
                               .25*_RINGS[_REVERSE_START:]))
_STRAIGHT = np.arange(len(_SUPERVISED_ESCAPE)) <= _STOP
_SEGMENT = np.arange(len(TIMES)-1)[:, None]


@dataclass
class MotionFilter:
    """Shared x/y constant-velocity Kalman covariance, one state per track id."""
    stamp: float
    state: np.ndarray
    covariance: np.ndarray
    residual: float = 0.

    def observe(self, track):
        dt = track.stamp - self.stamp
        if dt <= 0:
            return
        transition = np.array([[1., dt], [0., 1.]])
        acceleration = np.array([.5 * dt * dt, dt])
        covariance = (transition @ self.covariance @ transition.T +
                      36. * np.outer(acceleration, acceleration))
        self.state = transition @ self.state
        error = track.centre - self.state[0]
        self.residual = max(np.linalg.norm(error), self.residual * math.exp(-dt / .18))
        gain = covariance[:, 0] / (covariance[0, 0] + .035**2)
        self.state += gain[:, None] * error
        self.covariance = covariance - np.outer(gain, covariance[0])
        self.stamp = track.stamp


def swept(paths, obstacles, radii, *, contact=True):
    """Minimum signed gap per segment and nominal first linear contact per object.

    paths: candidate x sample x xy, obstacles: sample x object x xy.
    Each segment uses the larger endpoint radius, including uncertainty.
    """
    # Work on planar components so the temporaries are scalar arrays.
    # Broadcasting one stationary sample also covers the blind-stop branch.
    x = paths[:, :, None, 0] - obstacles[..., 0]
    y = paths[:, :, None, 1] - obstacles[..., 1]
    dx, dy = np.diff(x, axis=1), np.diff(y, axis=1)
    x, y = x[:, :-1], y[:, :-1]
    a = dx*dx + dy*dy
    b = x*dx + y*dy
    c = x*x + y*y
    radius = np.maximum(radii[:-1], radii[1:]) if radii.ndim == 2 else radii
    u = -b / np.maximum(a, 1.e-15)
    np.clip(u, 0., 1., out=u)
    gap = c + u * (2*b + a*u)
    np.maximum(gap, 0., out=gap)
    np.sqrt(gap, out=gap)
    gap -= radius
    if not contact:
        return gap, None
    # Only nominal timing is needed for the dashboard.
    start = c[0] - radius**2
    root = (-b[0] - np.sqrt(np.maximum(0., b[0]**2 - a[0] * start))) / np.maximum(a[0], 1.e-15)
    indices = _SEGMENT[:len(root)] if len(root) <= len(_SEGMENT) else np.arange(len(root))[:, None]
    times = (indices + np.where(start <= 0., 0., np.clip(root, 0., 1.))) * STEP
    return gap, np.where(gap[0] <= 0., times, np.inf).min(axis=0)


def planned_prefix(nominal, ref, trajectory, position, steps):
    """Check a real bend beyond the immediate command, never a stale or partial plan."""
    if ref is None or len(ref) < 8 or trajectory is None:
        return None
    age, times, points = trajectory
    if not 0. <= age <= .16 or age + TIMES[steps] > times[-1]:
        return None
    samples = TIMES[:steps+1] + age
    planned = np.column_stack([np.interp(samples, times, axis) for axis in points.T])
    if np.linalg.norm(planned[0] - position) > .16:
        return None
    planned -= planned[0].copy()
    common = min(len(planned), len(ref))
    if (not np.isfinite(planned).all() or
            np.linalg.norm(planned[:common] - ref[:common], axis=1).max() > .23 or
            np.linalg.norm(planned[6] - nominal[6]) > .18):
        return None
    # Keep the first 300 ms of the drive model unchanged. Continue at
    # the planned displacement from there, including any deceleration.
    prefix = nominal.copy()
    prefix[7:steps+1] = nominal[6] + planned[7:] - planned[6]
    # Never interpolate across the discontinuity at the end of our
    # horizon. Translate the unused tail to preserve its step lengths.
    prefix[steps+1:] += prefix[steps] - nominal[steps]
    return prefix


def slowed_prefixes(paths, prefix, steps):
    """Travel the same MINCO bend more slowly after the real drive response."""
    aligned = paths[:_STOP].copy()
    aligned[0] = prefix
    # Time-scale only the measured displacement from 300 ms onwards.
    # Each candidate retains its own delay, initial velocity, acceleration
    # limit and independent missed-command brake. Never move the stop.
    rate = _RINGS[1:_STOP, 0, None]
    samples = 6. + rate * np.arange(1, steps - 5)
    for axis in range(2):
        future = np.interp(samples, np.arange(6, steps+1), prefix[6:steps+1, axis])
        aligned[1:, 7:steps+1, axis] = (aligned[1:, 6:7, axis] + future - prefix[6, axis])
    aligned[1:, steps+1:] += aligned[1:, steps:steps+1] - paths[1:_STOP, steps:steps+1]
    return aligned


def sweep_paths(paths, stopping, stopped_at, ref, future, radii, measured, blind, confidence,
                steps, end, radius, prefix=None):
    """Reduce segment distances to the constraints used by selection."""
    curve = curved_paths(paths, ref) if ref is not None else paths[:, :0]
    if prefix is not None:
        paths = paths.copy()
        paths[:len(prefix)] = prefix
    if geometry is not None:
        unseen_size = np.where(blind, .18 + radius + .275 + .25*(1.-confidence), 0.)
        return geometry.sweep(paths, curve, stopping, stopped_at, future, radii, measured,
                              unseen_size, max(.74, radius+.275+.035), steps, STEP)
    # The MPC prediction remains an independent collision check.
    gap, ttc = swept(paths, future, radii)
    if ref is not None:
        n = len(ref)
        bend, times = swept(curve, future[:n], radii[:n])
        np.minimum(gap[:, :n-1], bend, out=gap[:, :n-1])
        ttc = np.minimum(ttc, times)
    closest = gap[0].min(axis=0)
    # The first 300 ms retain a measured-footprint check even when a
    # reliable vehicle is leaving. Through occlusion it extends to the
    # whole braking horizon, with extra space for a possible reversal.
    observed_gap, _ = swept(paths[:, :7], measured, np.asarray(max(.74, radius+.275+.035)),
                            contact=False)
    short = observed_gap.min(axis=(1, 2))
    has_blind = blind.any()
    if has_blind:
        stale = measured[blind]
        size = .18 + radius + .275 + .25*(1.-confidence[blind])
        unseen, _ = swept(paths[:, :steps+1], stale, size, contact=False)
        short = np.minimum(short, unseen.min(axis=(1, 2)))
    end = max(steps, end)
    stop_gap, _ = swept(stopping[:, :end+1], future[:end+1], radii[:end+1], contact=False)
    if has_blind:
        unseen_stop, _ = swept(stopping[:, :end+1], stale, size, contact=False)
        stop_gap[:, :, blind] = np.minimum(stop_gap[:, :, blind], unseen_stop)
    # A car crossing after the robot has already stopped is evaluated
    # by the moving branch, not used to reject an otherwise safe escape.
    per_step = stop_gap.min(axis=2)
    braking = np.where(TIMES[None, :end] < stopped_at[:, None], per_step, np.inf).min(axis=1)
    exposure = np.minimum(braking, per_step[:, :steps].min(axis=1))
    risk = gap.min(axis=2)
    return risk, short, braking, exposure, closest, ttc


def safer_stops(stopping, future, radii, measured, blind, confidence, radius):
    """Prefer a strictly smaller worst overlap without moving risk to another car.

    When all candidates fail, a car may hit the stationary chassis after its
    braking rollout has ended. Compare at equal times throughout the horizon.
    """
    margin = .025
    extra = np.where(blind, .18 + radius + .275 + .25 * (1.-confidence), 0.)
    if geometry is not None:
        return geometry.safer_stops(stopping, future, radii, measured, extra, _STOP, margin)
    gaps, _ = swept(stopping, future, radii, contact=False)
    if blind.any():
        unseen, _ = swept(stopping, measured[blind], extra[blind], contact=False)
        gaps[:, :, blind] = np.minimum(gaps[:, :, blind], unseen)
    baseline = np.minimum(0., gaps[_STOP])
    no_worse = (gaps >= baseline - 1.e-6).all(axis=(1, 2))
    worst = np.minimum(0., gaps.min(axis=(1, 2)))
    return no_worse & (worst > worst[_STOP] + margin)


def drive_ramp(initial, change, time, brake, accel, split_power):
    """Velocity-gain integral for a straight transition with separate power limits."""
    # Force stays parallel to the velocity error. The sign of power changes
    # when the velocity crosses the normal of that line. Beyond that point
    # the drive accelerates even if the initial action required braking.
    length = np.linalg.norm(change, axis=-1)
    dot = change @ initial
    if split_power:
        fraction = np.clip(-dot / np.maximum(length*length, 1.e-15), 0., 1.)
    else:
        fraction = np.asarray(dot < 0., dtype=float)
    braking = np.maximum(length/brake, .04)
    driving = np.maximum(length/accel, .04)
    split = fraction * braking
    elapsed = np.maximum(0., time - split[..., None])
    first = np.minimum(time, split[..., None])
    second = np.minimum(elapsed, ((1.-fraction)*driving)[..., None])
    gain = first / braking[..., None] + second / driving[..., None]
    integral = ((time - .5*first) * first / braking[..., None]
                + (elapsed - .5*second) * second / driving[..., None])
    return integral, gain


def travel(candidates, velocity, delay, brake, reaction=.10, previous=None, accel=10.,
           *, split_power=False):
    """Roll through the command already in flight, then brake after a missed replan."""
    # Until the new command arrives the chassis may still be accelerating.
    # Both the nominal path and the missed-replan branch share this prefix.
    queued = velocity if previous is None else previous
    cut = int(math.ceil((delay + reaction) / STEP - 1.e-9))
    if geometry is not None:
        return geometry.travel(candidates, velocity, queued, delay, brake, accel, cut, TIMES, split_power)
    delta = queued - velocity
    lag = np.minimum(TIMES, delay)
    integral, gain = drive_ramp(velocity, delta, lag, brake, accel, split_power)
    prefix = lag[:, None]*velocity + integral[:, None]*delta
    initial = velocity + delta*gain[-1]
    change = candidates - initial
    elapsed = np.maximum(0., TIMES - delay)
    integral, gain = drive_ramp(initial, change, elapsed, brake, accel, split_power)
    paths = prefix + elapsed[:, None]*initial + change[:, None, :] * integral[:, :, None]
    speed = initial + change * gain[:, cut:cut+1]
    period = np.maximum(.001, np.linalg.norm(speed, axis=1) / brake)[:, None]
    moving = np.minimum(np.maximum(0., TIMES - TIMES[cut]), period)
    stopping = paths[:, cut:cut+1] + speed[:, None] * (moving - .5*moving**2 / period)[:, :, None]
    stopping[:, :cut] = paths[:, :cut]
    return paths, stopping, TIMES[cut] + period[:, 0]


def wall_clearance(field, position, paths):
    """Cover each segment with samples no further than half a cell apart."""
    if geometry is not None:
        return geometry.walls(field.distance, field.rotation, field.offset, position, paths,
                              field.resolution)
    segment = np.diff(paths, axis=1)
    stride = max(1, int(math.ceil(np.linalg.norm(segment, axis=2).max() /
                                  (.5 * field.resolution))))
    points = paths[:, :-1, None, :] + segment[:, :, None, :] * (
        np.arange(stride) / stride)[:, None]
    clearance = field.clearance(position + points).min(axis=(1, 2))
    return np.minimum(clearance, field.clearance(position + paths[:, -1]))


def curved_paths(paths, ref):
    """Apply MPC curvature to each rollout, fading it for slower candidates."""
    n = len(ref)
    correction = ref - paths[0, :n]
    # Complex multiplication rotates the bend with a sidestep. Retain the
    # acceleration-limited straight rollout as an independent hypothesis.
    x, y = _SUPERVISED_ESCAPE[:len(paths)].T
    dx, dy = correction.T
    bend = np.stack((np.outer(x, dx)-np.outer(y, dy),
                     np.outer(x, dy)+np.outer(y, dx)), axis=-1)
    return paths[:, :n] + bend


def reference(points, stamp, now, position, dt, nominal):
    """Use only a fresh, aligned odom MPC prefix. Do not extrapolate its last point."""
    age = now - stamp
    if (points is None or not -.025 <= age <= .14 or points.ndim != 2
            or points.shape[1] != 2 or len(points) < 4):
        return None
    if not np.isfinite(points).all() or np.max(np.linalg.norm(np.diff(points, axis=0), axis=1)) > 6.*dt:
        return None
    times = np.arange(len(points)) * dt
    end = np.searchsorted(TIMES + max(age, 0.), times[-1], side='right')
    if end < 3:
        return None
    curve = np.column_stack([np.interp(TIMES[:end] + max(age, 0.), times, axis) for axis in points.T])
    if np.linalg.norm(curve[0] - position) > .32:
        return None
    curve -= curve[0].copy()
    if np.linalg.norm(curve[2] - nominal[2]) > .26:
        return None
    return curve


class PredictiveGuard:
    def __init__(self, radius=.433, brake=4.949, delay=.05, dt=.02,
                 reaction=.10, clearance=.448, accel=10., *, arena=False, supervise=False):
        if not (.25 <= radius <= 1. and 1. <= brake <= 10. and 0. <= delay <= .4
                and .005 <= dt <= .1 and .04 <= reaction <= .4 and .2 <= clearance <= 1.
                and 0. < accel <= 30.):
            raise ValueError('invalid footprint, braking, delay or MPC interval')
        self.arena = arena
        # The flat-floor simulation profile only changes the vehicle model.
        # MINCO owns the passing side on slopes and hardware as well.
        self.supervise = supervise
        self.mode, self.radius, self.brake, self.delay, self.dt = 'predictive', radius, brake, delay, dt
        self.reaction, self.clearance = reaction, max(clearance, radius)
        self.accel = accel
        self.reset()

    def reset(self):
        self.filters = {}
        self.history = {}
        self.prediction = None
        self.prediction_stamp = self.last = -math.inf
        self.release()

    def release(self):
        self.side = self.target = self.until = 0
        self.previous = np.zeros(2)

    def observe(self, tracks):
        self.filters = {t.uid: self.filters[t.uid] for t in tracks if t.uid in self.filters}
        if not self.supervise:
            self.history = {t.uid: self.history[t.uid] for t in tracks if t.uid in self.history}
            for tr in tracks:
                history = self.history.setdefault(tr.uid, deque(maxlen=80))
                if not history or tr.stamp > history[-1][0]:
                    while history and tr.stamp - history[0][0] > 3.5:
                        history.popleft()
                    history.append((tr.stamp, tr.centre.copy()))
        for tr in tracks:
            filt = self.filters.get(tr.uid)
            if filt is None or tr.stamp - filt.stamp > .24:
                self.filters[tr.uid] = MotionFilter(tr.stamp, np.stack((tr.centre, tr.velocity)),
                                                    np.diag([.035**2, 1.5**2]))
            else:
                filt.observe(tr)

    def parking_gap(self, tracks, position, stopping, goal, tolerance):
        """Reserve recent fast crossings only for stops near the plan endpoint.

        A rotating bounding box of a turning vehicle can shift abruptly.
        Instead measure against the actual centreline traced in odom. A
        second pass can reach a parked robot beyond the rollout horizon.
        """
        if goal is None or np.linalg.norm(goal-position) > tolerance + 1.:
            return None
        points = position + stopping[:, -1]
        gap = np.full(len(points), np.inf)
        blocked = False
        for tr in tracks:
            history = self.history.get(tr.uid)
            if tr.axis is None or not history or len(history) < 6:
                continue
            samples = np.array([p for _, p in history])
            delta = np.diff(samples, axis=0)
            length2 = np.einsum('ij,ij->i', delta, delta)
            radius = self.radius + .275 + .14
            distances = np.linalg.norm(samples-goal, axis=1)
            nearest = distances.min()
            if (nearest > tolerance+radius+.06 or
                    np.linalg.norm(np.ptp(samples, axis=0)) < .55):
                continue
            # A single outbound pass can leave a false stop line at the
            # goal long after the vehicle has driven out of sensor range.
            # Release only this historical reservation. A shuttle or a
            # braking vehicle still reserves its lane, and all current
            # positions and forecasts remain in the collision checks.
            if (distances[-1] > tolerance + radius + max(4., 2.5*tr.cruise)
                    and history[-1][0] - history[0][0] >= 1.5
                    and np.linalg.norm(samples[-1]-samples[0]) >= .95*np.sqrt(length2).sum()
                    and tr.velocity @ (samples[-1]-goal) >= .8*tr.cruise*distances[-1]
                    and np.all(np.diff(distances[-12:]) > 0.)):
                continue
            # Even the far edge of the goal disk is inside a recent pass.
            blocked |= bool(nearest + tolerance < radius)
            offset = points[:, None, :] - samples[:-1]
            u = np.clip(np.einsum('cni,ni->cn', offset, delta) /
                        np.maximum(length2, 1.e-12), 0., 1.)
            dist = np.linalg.norm(offset - u[:, :, None]*delta, axis=2)
            gap = np.minimum(gap, dist.min(axis=1) - radius)
        if not np.isfinite(gap).any():
            return None
        # Apply the same lane to every candidate. Masking individual points
        # at the outer boundary would reward driving just outside it, leading
        # to a repeated sequence of sidesteps and re-entry attempts.
        if np.linalg.norm(points-goal, axis=1).min() > tolerance+.55:
            return None
        return gap, blocked

    def predict(self, points, stamp):
        if points is None:
            self.prediction, self.prediction_stamp = None, -math.inf
        elif stamp >= self.prediction_stamp:
            self.prediction, self.prediction_stamp = points, stamp

    def obstacles(self, tracks, position, now):
        centres, velocities, confidence, spreads = [], [], [], []
        for tr in tracks:
            age = max(0., now - tr.stamp)
            filt = self.filters.get(tr.uid)
            v = tr.velocity.copy() if tr.hits >= 3 else np.zeros(2)
            residual = 0.
            if filt is not None:
                residual = filt.residual
                if tr.hits >= 4 and residual < .10 and np.linalg.norm(filt.state[1]-v) < .75:
                    v = .55*v + .45*filt.state[1]
            speed = np.linalg.norm(v)
            # The original tracker reacts faster at reversals. Do not smooth
            # across a turn, and widen the prediction cone until it settles.
            turn = 0. if tr.axis is None else abs(v[0]*tr.axis[1] - v[1]*tr.axis[0])
            spread = min(.46, residual*1.4 + .12*turn + .10*max(0., tr.cruise-speed))
            conf = min(1., tr.confidence(now)) * math.exp(-2.*spread)
            centres.append(tr.centre - position + v*(age + .035))
            velocities.append(v)
            confidence.append(conf)
            spreads.append(spread)
        confidence = np.array(confidence)
        future = np.array(centres) + TIMES[:, None, None]*np.array(velocities)
        margin = .14 + .18*(1.-confidence) + TIMES[:, None]*(.09 + np.array(spreads))
        return future, self.radius + .275 + margin, confidence, np.array(velocities)

    def choose(self, command, position, tracks, field, now, velocity, previous, *,
               scan_stamp, sources=None, yield_on_turn=False,
               goal=None, tolerance=.40, trajectory=None):
        """Return the predictive safe command plus evidence."""
        speed = float(np.linalg.norm(command))
        info = dict(mode=self.mode, native=geometry is not None, input=speed, reason='clear', mpc=False)
        if not np.isfinite([*command, *position, *velocity, *previous, now, scan_stamp]).all():
            self.reset()
            return np.zeros(2), dict(mode=self.mode, reason='invalid', output=0.)
        if now < self.last:
            self.reset()
        if now - self.last > .30:
            self.release()
        self.last = now
        if sources is None:
            sources = velocity_field(tracks, scan_stamp)

        nearby = [tr for tr in tracks
                  if (tr.stamp == scan_stamp or tr.uid in sources or
                      (tr.hits >= 3 and 0. <= scan_stamp - tr.stamp < .25))
                  and -.05 <= now-tr.stamp < .55 and np.linalg.norm(tr.centre-position) < 5.8]
        info.update(tracks=len(tracks), nearby=len(nearby), rollouts=0,
                    prediction_points=0 if self.prediction is None else len(self.prediction))
        if speed < .03:
            selected = command
            self.release()
            info['reason'] = 'upstream'
        elif max(speed, np.linalg.norm(velocity)) > 6.:
            selected = np.zeros(2)
            info['reason'] = 'invalid'
        elif not nearby:
            selected = command
            self.release()
        elif len(nearby) > 16:
            selected = np.zeros(2)
            info['reason'] = 'overload'
        else:
            selected = self.select(command, speed, position, nearby, field, now, velocity,
                                   previous, yield_on_turn, info, goal, tolerance, scan_stamp, trajectory)
        self.previous = selected.copy()
        result = selected
        info.update(output=float(np.linalg.norm(result)), proposed=float(np.linalg.norm(selected)),
                    proposed_xy=selected.tolist(),
                    forward=float(result @ command)/max(speed, 1.e-8),
                    proposed_forward=float(selected @ command)/max(speed, 1.e-8))
        return result, info

    def select(self, command, speed, position, tracks, field, now, velocity, previous, yielding,
               info, goal, tolerance, scan, trajectory, *, prediction=None, screened=None):
        started = perf_counter()
        direction = command / speed
        normal = np.array([-direction[1], direction[0]])
        # MINCO owns the passing side. Screen the requested velocity and
        # straight braking first. Only a failure of this safety envelope
        # warrants considering a lateral emergency manoeuvre.
        escape = prediction is not None
        screen = self.supervise and not escape
        rings = _RINGS[:_STOP+1] if screen else (_SUPERVISED_ESCAPE if escape else _RINGS)
        candidates = rings @ np.stack((command, normal*speed))
        candidates[0] = command
        paths, stopping, stopped_at = travel(candidates, velocity, self.delay, self.brake,
                                             self.reaction, previous, self.accel, split_power=self.arena)
        rolled = perf_counter()
        # All emergency rollouts share the same acquisition, ego pose
        # and first requested velocity. Compute the aligned prediction
        # only once. No prediction survives this control cycle.
        if prediction is None:
            ref = reference(self.prediction, self.prediction_stamp, now, position, self.dt, paths[0])
            measured = np.array([tr.centre for tr in tracks]) - position
            blind = np.array([tr.stamp != scan or tr.hits < 3 for tr in tracks])
            future, radii, confidence, speeds = self.obstacles(tracks, position, now)
        else:
            ref, measured, blind, future, radii, confidence, speeds = prediction
        predicted = perf_counter()
        info.update(mpc=ref is not None, rollouts=len(paths), rollout_ms=(rolled-started)*1000.,
                    predict_ms=(predicted-rolled)*1000., map_cells=int(field.distance.size),
                    trajectory_points=len(TIMES))
        # A new or occluded target can brake at the last observation. Check
        # that location throughout the stop, and for at least the old 300 ms.
        horizon = max(.80, stopped_at.max(),
                      self.delay + self.reaction + max(speed, np.linalg.norm(velocity))/self.brake)
        steps = int(math.ceil(horizon / STEP))
        info['blind'] = int(blind.sum())
        if steps >= len(TIMES):
            info['reason'] = 'horizon'
            return candidates[_STOP]
        end = int(math.ceil(stopped_at.max() / STEP))
        prefix = None
        if screen:
            prefix = planned_prefix(paths[0], ref, trajectory, position, steps)
            if prefix is not None and blind.any():
                # Unrelated occlusions must not replace a confirmed bend by
                # straight travel. Test both predictions against the entire
                # blind set before allowing a bend. Brake checks are shared.
                blind_size = .18 + self.radius + .275 + .25*(1.-confidence[blind])
                reach = max(np.linalg.norm(prefix[:steps+1], axis=1).max(),
                            np.linalg.norm(paths[0, :steps+1], axis=1).max())
                if (np.any(np.linalg.norm(measured[blind], axis=1) <= reach + blind_size) or
                        np.any(np.linalg.norm(future[:steps+1, blind], axis=2) <=
                               reach + radii[steps, blind])):
                    prefix = None
        info['aligned'] = prefix is not None or screened is not None
        if prefix is not None:
            prefix = slowed_prefixes(paths, prefix, steps)
        risk, short, braking, full_stop, closest, ttc = sweep_paths(
            paths, stopping, stopped_at, ref, future, radii, measured, blind, confidence,
            steps, end, self.radius, prefix)
        if screened is not None:
            # The emergency bank contains the straight speeds again.
            # A straight extrapolation cannot undo a veto on their bend.
            prior_risk, prior_short, prior_wall = screened
            n = len(prior_risk)
            np.minimum(risk[:n], prior_risk, out=risk[:n])
            np.minimum(short[:n], prior_short, out=short[:n])
        critical = int(ttc.argmin() if np.isfinite(ttc).any() else closest.argmin())
        obstacle = tracks[critical]
        info.update(target=int(obstacle.uid), confidence=float(confidence[critical]),
                    target_speed=float(np.linalg.norm(speeds[critical])),
                    gap=float(closest[critical]), ttc=float(ttc[critical]) if np.isfinite(ttc[critical]) else None,
                    age=max(0., now-obstacle.stamp))
        moving = risk[:, :steps].min(axis=1)
        dynamic = np.minimum(short, moving)
        far = np.maximum(0., .06 - risk[:, steps:]).max(axis=1, initial=0.)
        swept_at = perf_counter()
        info['sweep_ms'] = (swept_at-predicted)*1000.
        safe = np.minimum(dynamic, braking)
        info['brake_gap'] = float(braking[0])
        terminal = self.parking_gap(tracks, position, stopping, goal, tolerance)
        parking = None
        if terminal is not None:
            parking, blocked = terminal
            info['goal_blocked'] = blocked
            if np.isfinite(parking[0]):
                info['parking_gap'] = float(parking[0])
            safe = np.minimum(safe, parking)
        parked = perf_counter()
        info['parking_ms'] = (parked-swept_at)*1000.
        current = float(field.clearance(position))
        info['static_ms'] = (perf_counter()-parked)*1000.
        if current <= 0.:
            info['reason'] = 'map'
            return candidates[_STOP]
        parking_active = parking is not None and (blocked or np.any(parking < .08))
        # Every intervention must fit through the static brake corridor.
        # Include the first 300 ms of a sidestep in case the replan is late.
        checking = perf_counter()
        wall = wall_clearance(field, position, stopping[:, :end+1])
        wall = np.minimum(wall, wall_clearance(field, position, paths[:, :7]))
        if screened is not None:
            np.minimum(wall[:n], prior_wall, out=wall[:n])
        required = self.clearance + field.resolution * (math.sqrt(.5) + .25)
        wall_ok = (wall > 0.) & (wall >= min(required, current))
        info['static_ms'] += (perf_counter()-checking)*1000.
        if prefix is not None:
            bend_wall = wall_clearance(field, position, prefix[:, :steps+1])
            wall[:_STOP] = np.minimum(wall[:_STOP], bend_wall)
            wall_ok[:_STOP] &= (bend_wall > 0.) & (bend_wall >= min(required, current))
        if screen:
            allowed = (safe >= 0.) & wall_ok
            if allowed.any():
                # In order from full speed to brake. No independent
                # steering, even when another direction looks cheaper.
                i = int(np.argmax(allowed))
                info.update(selected_gap=float(safe[i]), wall=float(wall[i]),
                            candidates=int(allowed.sum()), selected_index=i,
                            stop_gap=float(safe[_STOP]), preference_ms=0.)
                if i > 0:
                    info['reason'] = 'brake' if i == _STOP else 'yield'
                return candidates[i]
            info['emergency_escape'] = True
            checks = (risk, short, wall) if prefix is not None else None
            return self.select(command, speed, position, tracks, field, now, velocity,
                               previous, False, info, goal, tolerance, scan, None,
                               prediction=(ref, measured, blind, future, radii, confidence, speeds),
                               screened=checks)
        # Compare emergencies over equal time, including the stationary
        # part of a braking manoeuvre. Moving and blind checks still apply.
        brake_exposure = full_stop if escape else braking
        # Soft preferences cannot alter an all-infeasible emergency escape.
        ranked = perf_counter()
        if (safe >= 0.).any():
            samples = paths[:, 1:17]
            # A full reachable lane can veto an entire crossing even after
            # a car has passed. Reserve that cost for uncertain manoeuvres.
            trend = np.zeros(len(paths))
            for tr, centre, v, conf in zip(tracks, measured, speeds, confidence):
                if tr.axis is not None and tr.cruise >= 1.5:
                    weight = max(.16, 1.-conf, min(1., 2.*(tr.cruise-np.linalg.norm(v))))
                    trend = np.maximum(trend, weight*turn_risk(samples, [tr], [centre], now))
            if yielding:
                # The UL detour includes rapid reversals. A bounded additional
                # preference must not outweigh all forward progress indefinitely.
                lane = crossing_cost(samples, tracks, measured, now)
                lane += meeting_cost(samples, candidates, self.previous, tracks, measured, now, field, position)
                trend += .42 * np.tanh(lane/5.)
        else:
            trend = np.zeros(len(paths))
        info['preference_ms'] = (perf_counter()-ranked)*1000.

        if not parking_active and safe[0] >= 0. and trend[0] < .10 and far[0] == 0. and wall_ok[0]:
            info['selected_gap'] = float(safe[0])
            return command
        valid = (safe >= 0.) & wall_ok
        info.update(measured_gap=float(short[0]), moving_gap=float(moving[0]),
                    measured_ok=int(np.count_nonzero(short >= 0.)),
                    moving_ok=int(np.count_nonzero(moving >= 0.)),
                    dynamic_ok=int(np.count_nonzero(dynamic >= 0.)),
                    braking_ok=int(np.count_nonzero(braking >= 0.)),
                    target_blind=bool(blind[critical]))
        progress = candidates @ direction
        lateral = candidates @ normal
        straight = _STRAIGHT[:len(rings)]
        cost = 2.1*(speed-progress) + .65*np.abs(lateral)
        cost += .28*np.linalg.norm(candidates-self.previous, axis=1)
        cost += 1.4*trend + 2.*far + 2.*np.maximum(0., .10-safe)
        cost += .24*(~straight)
        # A slower leader already opens space while we coast. Prefer
        # following while a straight candidate can maintain its speed.
        lead = speeds[critical] @ direction
        if (.35 < lead < speed and abs(speeds[critical] @ normal) < .35
                and (valid & straight & (progress >= .9*lead)).any()):
            cost += .45*(~straight)
        # Start moving off an oncoming centreline early enough to pass
        # without a late perpendicular escape or a stop in the other lane.
        if (speeds[critical] @ direction < -.6 and measured[critical] @ direction > 0.
                and abs(measured[critical] @ normal) < .95 and ttc[critical] < 1.25):
            idx = min(len(TIMES)-1, int(math.ceil(ttc[critical]/STEP)) + 4)
            separation = (paths[:, idx] - future[idx, critical]) @ normal
            cost += 2.5*np.maximum(0., 1.04 - np.abs(separation))
        if ref is not None:
            cost += .6*np.linalg.norm(paths[:, len(ref)-1]-ref[-1], axis=1)
        # Slowing behind a stopped vehicle never opens a time gap. Reward
        # gaining enough lateral distance to pass it on a steady side. Use
        # the current bearing so the return-to-path command cannot pull us
        # back into the original lane before we have rounded the obstacle.
        if (not blind[critical] and obstacle.hits >= 5 and
                np.linalg.norm(speeds[critical]) < .28 and closest[critical] < 0. and
                measured[critical] @ direction > 0.):
            centre = measured[critical]
            tangent = np.array([-centre[1], centre[0]]) / max(.01, np.linalg.norm(centre))
            gain = np.abs(paths[:, steps] @ tangent)
            cost += 4.5*np.maximum(0., .85 - gain)
        # For a crossing prefer letting the vehicle clear instead of
        # chasing it sideways and then turning back to the original path.
        if (abs(speeds[critical] @ normal) > 1. and
                abs(speeds[critical] @ direction) < .65 and (valid & straight).any()):
            cost += 1.6*(~straight)
        if self.target == obstacle.uid and now < self.until:
            cost += .65 * (lateral*self.side < -.025)
        if parking_active:
            # Aim to stop just inside the arrival circle. When there is no
            # safe parking spot, wait with the shortest feasible motion.
            distance = np.linalg.norm(position + stopping[:, -1] - goal, axis=1)
            error = abs(distance - max(.0, tolerance - .012))
            cost = 12.*error + .22*np.linalg.norm(candidates, axis=1)
            cost += .08*np.linalg.norm(candidates-self.previous, axis=1) + .20*far
            cost += .30*(~straight) + .05*np.minimum(trend, 2.)
            if (dynamic[_STOP] >= 0. and braking[_STOP] >= 0. and wall_ok[_STOP] and
                    (not valid.any() or (blocked and parking[_STOP] < .16))):
                info.update(reason='parking', selected_gap=float(safe[_STOP]), candidates=int(valid.sum()))
                return candidates[_STOP]
        if valid[:_REVERSE_START].any():
            valid[_REVERSE_START:] = False
        if valid.any():
            i = int(np.argmin(np.where(valid, cost, np.inf)))
            # Resolve near-ties towards the path, including straight yielding.
            if valid[0] and cost[0] <= cost[i] + .04:
                i = 0
            elif (valid & straight).any():
                j = int(np.argmin(np.where(valid & straight, cost, np.inf)))
                if cost[j] <= cost[i] + .16:
                    i = j
            if i == _STOP:
                info['reason'] = 'parking' if info.get('parking_gap', 0.) < 0. else 'brake'
            elif not straight[i]:
                self.side, self.target, self.until = np.sign(lateral[i]), obstacle.uid, now+.38
                info['reason'] = 'sidestep'
            elif i:
                info['reason'] = 'follow' if speeds[critical] @ direction > .35 else 'yield'
        else:
            # A sudden intrusion can put every candidate inside the safety
            # margin. Brake unless a statically feasible escape reduces the
            # predicted penetration without worsening immediate exposure.
            self.release()
            i = _STOP
            info['reason'] = 'emergency'
            loss = np.maximum(0., -risk[:, :steps])
            exposure = 4.*loss.max(axis=1) + 3.*loss.mean(axis=1) + np.maximum(0., -brake_exposure)
            escape = (wall_ok & (short >= short[i] - 1.e-6) & (dynamic >= dynamic[i] - 1.e-6)
                      & (braking >= braking[i] - 1.e-6))
            if self.arena and parking is None and not blind[critical] and obstacle.hits >= 4:
                safer = safer_stops(stopping[:, :steps+1], future[:steps+1], radii[:steps+1],
                                    measured, blind, confidence, self.radius)
                alternative = (wall_ok & (short >= short[i] - 1.e-6) &
                               (dynamic >= dynamic[i] - 1.e-6) & safer)
                info['extra_escape'] = int((alternative & ~escape).sum())
                escape |= alternative
            if parking is not None:
                escape &= parking >= min(0., parking[i])
            if self.arena:
                # Among similarly protective emergency manoeuvres prefer
                # alignment with the requested MPC velocity.
                advance = progress
                effective = escape & (exposure + .025 < exposure[i])
                low = np.min(exposure, where=effective, initial=np.inf)
                eligible = effective & (exposure <= low + .46)
                merit = exposure - .76*advance + .13*np.linalg.norm(candidates-previous, axis=1)
                merit += .42*np.maximum(0., -advance) - .14*progress
                j = int(np.argmin(np.where(eligible, merit, np.inf))) if eligible.any() else i
            else:
                j = int(np.argmin(np.where(escape, exposure, np.inf)))
            if escape[j] and exposure[j] + .025 < exposure[i]:
                i = j
        info.update(selected_gap=float(safe[i]), wall=float(wall[i]), candidates=int(valid.sum()),
                    selected_index=i, stop_gap=float(safe[_STOP]), wall_candidates=int(wall_ok.sum()))
        return candidates[i]
