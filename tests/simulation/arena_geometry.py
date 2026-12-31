"""Reproducible 2027 routes and physical test poses, independent of ROS."""
import math
import random

# RMUL red team. The east exit of the south tunnel leads directly into
# enemy_supply_zone (x >= 9.80, y <= 2.30). Go around the east block and
# visit its far side above the no-go zone. Keep the other eight goals intact.
REGIONS = [
    (1.05, 1.92, 3.00, 3.53), (5.52, 5.92, 2.68, 3.14),
    (5.56, 5.95, 5.75, 6.38), (6.27, 6.95, .94, 1.16),
    (10.64, 11.38, 3.04, 3.52), (10.68, 11.60, 5.79, 6.08),
    (5.50, 5.95, 7.07, 7.53), (1.43, 2.02, 7.23, 7.53)
]


def circuit(seed):
    rng = random.Random(seed)
    points = [(round(rng.uniform(a, b), 2), round(rng.uniform(c, d), 2))
              for a, b, c, d in REGIONS]
    if rng.choice([True, False]):
        points.reverse()
    return points + [(1.425, 7.225)]


def rmuc_circuit(seed):
    """Alternate parallel north/south routes and use both short ramp tunnels."""
    rng = random.Random(seed)
    inner = bool(seed % 2)
    south, north = (2.044, 13.959) if inner else (1.069, 14.934)
    regions = [
        (.76, .93, 4.04, 4.55), (7.49, 8.22, 5.48, 6.19),
        (9.18, 9.39, 3.97, 4.26), (9.20, 9.46, 1.34, 1.66),
        (10.74, 11.28, south-.07, south+.07), (19.03, 19.52, south-.07, south+.07),
        (20.85, 22.56, 4.10, 4.47), (26.27, 27.09, 6.33, 6.83),
        (26.99, 27.40, 9.52, 10.43), (27.16, 27.32, 12.05, 12.46),
        (22.99, 23.90, 9.71, 10.43), (19.17, 19.51, 9.63, 9.83),
        (18.53, 18.79, 14.34, 14.67), (16.72, 17.15, north-.07, north+.07),
        (8.48, 8.96, north-.07, north+.07), (5.14, 6.48, 11.69, 12.25),
    ]
    points = [(round(rng.uniform(a, b), 2), round(rng.uniform(c, d), 2))
              for a, b, c, d in regions]
    if seed % 4 >= 2:
        points.reverse()
    required = ['lane4', 'lane5', 'lane2' if inner else 'lane0', 'lane3' if inner else 'lane1']
    return points + [(3.825, 8.025)], required


def displacement_pose(world, pose, dx, dy, dyaw):
    x, y, z, roll, pitch, yaw = pose
    if max(abs(roll), abs(pitch)) > .05:
        raise RuntimeError('Only displace a nearly level robot')
    tx, ty = x+dx, y+dy
    if world == 'rmuc_2027':
        # Both ends must be in the open strip by the western spawn. Its
        # carpet slopes at 1.5 degrees and is 21 cm high on the centre line.
        def floor(v):
            return .02619 * min(v, 16.003-v)
        if not (all(3.63 <= u <= 5.02 and 5.40 <= v <= 9.07
                    for u, v in ((x, y), (tx, ty))) and abs(z - floor(y)) < .02):
            raise RuntimeError('Displace RMUC only on the open western spawn carpet')
        z += floor(ty) - floor(y)
        roll = math.copysign(math.atan(.02619), 8.0015 - ty)
    elif world == 'rmul_2027' and .4 <= tx <= 12.2 and .4 <= ty <= 8.15 and abs(z) < .02:
        roll = 0.
    else:
        raise RuntimeError('Only displace a level robot inside the arena')
    # World carpet tilt followed by the requested yaw in the tangent plane.
    half_yaw = (yaw + math.radians(dyaw)) / 2
    c, s = math.cos(half_yaw), math.sin(half_yaw)
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    return tx, ty, z, sr*c, -sr*s, cr*s, cr*c
