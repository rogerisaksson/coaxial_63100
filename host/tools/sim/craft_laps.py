#!/usr/bin/env python3
"""A craft's laps of the course on a candidate sphere and dive: seconds, strikes, room.

    python tools/sim/craft_laps.py helicopter --g 6.0 --m-s 29.4 --seeds 1 2 3 4 5 6 7 8

The helicopter or the ornithopter flies the course's card on its law (no boards) on its own crossings
(`course.HELI_WAYS`, `course.ORNI_WAYS`), on a sphere of `--g` g and a dive no faster than `--m-s`. Each
flight prints its laps' seconds, what it struck, and the farthest off a gate's middle it crossed one, of
the gate's half size - where it struck a gate, where it was then. Moving each crossing against the
craft's miss of the middle was tried as a way to lay a line and lost flights that were whole: a line
is searched whole (`quad_race.py --search`), not centred gate by gate.
"""
import argparse
import importlib
import math
import multiprocessing
import os
import sys
from concurrent.futures import ProcessPoolExecutor

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from machine.aircraft import aerobatics, aerokin, course, grounds, pull, weather

#: A flight's longest, s; the law's pass and the sky's step, s.
LONGEST_S, PASS_S, STEP_S = 100.0, 0.02, 0.002
WAYS = {'helicopter': 'HELI_WAYS', 'ornithopter': 'ORNI_WAYS'}


def crossed(was, at, k, struck=False):
    """(across, up) m off gate `k`'s middle where the way from `was` to `at` crosses its plane, or None;
    `struck` on the gate, where `at` is."""
    gx, gy, gz, heading, size = grounds.GATES[k]
    nx, nz = math.sin(math.radians(heading)), math.cos(math.radians(heading))
    before = (was[0] - gx) * nx + (was[2] - gz) * nz
    after = (at[0] - gx) * nx + (at[2] - gz) * nz
    if not (struck or before < 0.0 <= after) or math.hypot(at[0] - gx, at[2] - gz) > 2.0 * size:
        return None
    u = (before / (before - after), 1.0)[int(struck)]
    x, y, z = (was[i] + u * (at[i] - was[i]) for i in range(3))
    return (x - gx) * nz - (z - gz) * nx, y - gy


def flown(job):
    """One flight of `job` (craft, ways, g, m/s, seed, air): (its laps' seconds, what it struck, {gate: [miss]})."""
    name, ways, laid_g, laid_m_s, seed, kind = job
    craft = importlib.import_module('machine.aircraft.' + name)
    frame = importlib.import_module('machine.aircraft.%s.airframe' % name)
    kit = importlib.import_module('machine.aircraft.helicopter.kit')
    so3 = kit.SO3
    sphere, _pitch, card, _f = course.craft_setup(
        frame, ways, kit.quick(frame.ATT_KP) * (so3['smooth_pole_base'] + so3['smooth_pole_boost']), laid_g, laid_m_s,
        slew=kit.slew(frame.ATT_KP))
    sky, core, law = craft.Sky(grounds.solids()), craft.Core(), aerokin.fresh()
    route, air = aerobatics.routine(card), weather.air(seed, kind)
    w_top = pull.held(pull.I_MAX, craft.ROTOR)
    top, whole = craft.K_THRUST * w_top * w_top / craft.MASS_KG, aerokin.HEADROOM * craft.PULL_MAX
    lap_s, gate, misses, was, stage = 0.0, 0, {}, None, ''
    for k in range(int(LONGEST_S / PASS_S)):
        st = sky.state()
        route['seen'] = dict(aerokin.seen(law, st, PASS_S, sphere, top), spent=False)
        before, (stage, row) = stage, aerobatics.fly(route, k * PASS_S, ('held', 'fit') if law['held'] else ('fit',))
        along = core.plan(law, row, st, PASS_S, whole)
        for _ in range(round(PASS_S / STEP_S)):
            ans = core.step(law, row, sky.state(), STEP_S, whole, None, along)
            weather.blown(air, STEP_S)
            sky.step(ans.speeds + ans.controls, STEP_S, air)
        at = tuple(float(x) for x in sky.state()['at'])
        if stage == 'lap':
            lap_s += PASS_S
            miss = crossed(was, at, gate, sky.hit == 'gate%d' % gate) if was else None
            if miss is not None:
                misses.setdefault(gate, []).append(miss)
                gate = (gate + 1) % len(grounds.GATES)
        was = at
        if sky.hit is not None or (before == 'land' and stage == 'idle'):
            break
    return lap_s, sky.hit, misses


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('craft', choices=sorted(WAYS))
    parser.add_argument('--g', type=float, required=True, help="the sphere flown, g")
    parser.add_argument('--m-s', type=float, default=math.inf, help="the dive's ceiling, m/s")
    parser.add_argument('--seeds', type=int, nargs='*', default=[3, 7])
    parser.add_argument('--air', default='gusty', help="the air's kind (`weather.air`): gusty, turbulent")
    args = parser.parse_args(argv)
    ways = getattr(course, WAYS[args.craft])
    with ProcessPoolExecutor(len(args.seeds), mp_context=multiprocessing.get_context('spawn')) as pool:
        flights = pool.map(flown, [(args.craft, ways, args.g, args.m_s, s, args.air) for s in args.seeds])
        for seed, (lap_s, struck, misses) in zip(args.seeds, flights):
            far = max((max(abs(a), abs(u)) / (0.5 * grounds.GATES[k][4]) for k, got in misses.items()
                       for a, u in got[int(k == 0):]), default=math.nan)
            print('air %d: laps %.1f s, struck %s, %.0f %% of a gate\'s half off its middle at the most' % (
                seed, lap_s, struck, 100.0 * far))
    return 0


if __name__ == '__main__':
    sys.exit(main())
