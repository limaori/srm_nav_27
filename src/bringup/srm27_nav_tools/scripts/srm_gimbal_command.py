# Copyright 2026 SRM. Licensed under the Apache License, Version 2.0.
"""Convert decision yaw requests into a bounded simulated joint velocity."""

import math


class GimbalYawCommand:
    """Retain the latest request and stop on stale commands or joint feedback."""

    def __init__(self, timeout=0.3, max_rate=2.0):
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('command timeout must be positive and finite')
        if not math.isfinite(max_rate) or max_rate <= 0:
            raise ValueError('maximum yaw rate must be positive and finite')
        self.timeout = timeout
        self.max_rate = max_rate
        self.received = None
        self.request = None

    def update(self, now, mode, target, velocity, lower, upper):
        self.received = now
        self.request = None
        if mode == 1 and math.isfinite(target):
            self.request = (mode, target, 0., 0., 0.)
        elif mode == 2 and math.isfinite(velocity):
            if velocity == 0 or (math.isfinite(lower) and math.isfinite(upper) and lower < upper):
                self.request = (mode, 0., velocity, lower, upper)
        return self.request is not None

    def rate(self, now, yaw, feedback_at):
        if self.received is None:
            return None
        if (self.request is None or not 0 <= now - self.received <= self.timeout):
            return 0.
        mode, target, velocity, lower, upper = self.request
        if mode == 2 and velocity == 0:
            return 0.
        if (yaw is None or not math.isfinite(yaw) or feedback_at is None
                or not 0 <= now - feedback_at <= self.timeout):
            return 0.
        if mode == 1:
            error = math.atan2(math.sin(target - yaw), math.cos(target - yaw))
            velocity = 0. if abs(error) < 0.01 else 2. * error
        # Gazebo/JointState may report an unwrapped revolute angle (for
        # example 4.70 rad after several turns).  Decision limits are given
        # in the principal [-pi, pi] interval, so compare against the wrapped
        # angle to avoid falsely clamping a valid velocity request to zero.
        if mode == 2:
            bounded_yaw = math.atan2(math.sin(yaw), math.cos(yaw))
            if (velocity > 0 and bounded_yaw >= upper) or (velocity < 0 and bounded_yaw <= lower):
                return 0.
        return max(-self.max_rate, min(self.max_rate, velocity))
