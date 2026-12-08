"""Measure candidate-goal projection under dense vs sparse obstacles.

For each config (RMUC2027 = 75 obstacles, demo = 1 obstacle):
  - sample N legal robot positions inside the field
  - build a world (2 allies pushing, 2 enemies raiding)
  - generate raw candidate goals (before projection) and project them
  - report displacement, dropped candidates, surviving candidates, chosen task
"""
import random
import statistics
import sys
from pathlib import Path

import numpy as np

from sentry_core.config import load_config
from sentry_core.geometry import TacticalMap
from sentry_core.model import Observation, Phase, Referee, Team, Vec2
from sentry_core.policy import DecisionEngine
from sentry_core.tracking import WorldModel

ROOT = Path(__file__).resolve().parent / "SentryWeave"
CONFIGS = {
    "dense(105 obs, 1.35x inflated + 20 pillars)": ROOT / "src/sentry_bringup/config/tactics_dense_135.yaml",
    "rmuc2027(75 obstacles)": ROOT / "src/sentry_bringup/config/tactics_rmuc2027.yaml",
    "demo(1 obstacle)": ROOT / "src/sentry_bringup/config/tactics.yaml",
}
N = int(sys.argv[1]) if len(sys.argv) > 1 else 120


def make_world(config, self_pos, allies, enemies, now=10.0, hp=0.9):
    model = WorldModel(config)
    for stamp in (now - 1.0, now - 0.5, now):
        model.observe(Observation(7, Team.ALLY, Vec2(*self_pos), stamp), stamp)
        for rid, x, y, vx, vy in allies:
            model.observe(Observation(rid, Team.ALLY,
                                      Vec2(x - vx * (now - stamp), y - vy * (now - stamp)),
                                      stamp, velocity=Vec2(vx, vy)), stamp)
        for rid, x, y, vx, vy in enemies:
            model.observe(Observation(rid, Team.ENEMY,
                                      Vec2(x - vx * (now - stamp), y - vy * (now - stamp)),
                                      stamp, velocity=Vec2(vx, vy)), stamp)
    model.update_referee(Referee(now, Phase.RUNNING, hp, 0.9, True, True, True))
    return model.snapshot(now)


for label, path in CONFIGS.items():
    config = load_config(path)
    arena = TacticalMap(config)
    engine = DecisionEngine(config)
    xs, ys, free, labels = arena._grid
    cells = [(float(xs[i]), float(ys[j])) for i, j in zip(*np.nonzero(free))]
    rng = random.Random(7)
    sample = rng.sample(cells, min(N, len(cells)))
    disp, dropped, total = [], 0, 0
    survive, chosen = [], {}
    reject = {}
    for pos in sample:
        # 2 allies pushing to the enemy side, 2 enemies raiding our half
        allies = [(1, config.bounds[2] * 0.55, config.bounds[3] * 0.5, 1.2, 0.0),
                  (3, config.bounds[2] * 0.60, config.bounds[3] * 0.7, 1.2, 0.0)]
        enemies = [(2, config.bounds[2] * 0.15, config.bounds[3] * 0.45, 1.5, 0.2),
                   (4, config.bounds[2] * 0.20, config.bounds[3] * 0.75, 1.4, -0.2)]
        world = make_world(config, pos, allies, enemies)
        info = engine.estimator.estimate(world)
        threats = engine._threats(world)
        origin = arena.origin(world.self_track.position)
        raw = (list(engine.generator._defense(world, threats))
               + list(engine.generator._support(world, info))
               + list(engine.generator._areas()))
        for g in raw:
            total += 1
            projected = (None if origin is None else
                         arena.nearest_legal(g.position, anchor=origin,
                                             in_scope=config.goal_scope != "full"))
            if projected is None:
                dropped += 1
            else:
                disp.append(projected.distance(g.position))
        cands, rejected = engine._candidates(world, info, threats)
        survive.append(len(cands))
        for r in rejected:
            reject[r.split(":")[-1]] = reject.get(r.split(":")[-1], 0) + 1
        dec = engine.step(world)
        chosen[dec.task.kind.value] = chosen.get(dec.task.kind.value, 0) + 1

    moved = [d for d in disp if d > 0.2]
    print(f"\n=== {label} | {len(sample)} positions ===")
    print(f"  dynamic goals generated : {total}")
    print(f"  dropped (no legal proj.): {dropped} ({100*dropped/max(total,1):.1f}%)")
    if disp:
        print(f"  projected displacement   : mean {statistics.mean(disp):.2f} m | "
              f"p95 {sorted(disp)[int(0.95*(len(disp)-1))]:.2f} m | max {max(disp):.2f} m")
        print(f"  moved > 0.2 m            : {len(moved)} ({100*len(moved)/len(disp):.1f}% of projected), "
              f"mean {statistics.mean(moved):.2f} m" if moved else "  moved > 0.2 m : 0")
    print(f"  surviving candidates/step: mean {statistics.mean(survive):.1f}, "
          f"min {min(survive)}, HOLD-only steps {sum(1 for c in survive if c == 1)}")
    print(f"  chosen tasks             : {chosen}")
    print(f"  top rejections           : {dict(sorted(reject.items(), key=lambda kv: -kv[1])[:5])}")
