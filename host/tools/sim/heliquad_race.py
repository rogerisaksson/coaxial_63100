"""The heliquad's course on all its drives have: its lap in the least time, the ways on and off it.

    lines = heliquad_race.raced(kept, 4)             # {'off', 'lap', 'out'} as they are kept (`heliquad.lap_rows`), begun from those `kept`, the lap sought in so many rounds
"""
from typing import NamedTuple

import numpy as np

from machine import blas
from machine.aircraft import flightpack, grounds, pitched, pull
from machine.aircraft.heliquad import airframe, blades, line as hline
from machine.aircraft.heliquad.airframe import (CANT_C, CANT_S, COLL_RAD, DISC_M, GEAR, GOV_RAD_S, GRAVITY, INERTIA, K_PITCH, K_ROLL, K_YAW, LINKAGE, MASS_KG, PACK, PULL_G, REACH_M, SIDES, STALL,
                                                SWINGS, TILT)
from machine.sown import uniform
from tools.sim import direct_bounds as db, leasttime_bounds as bd, leasttime_direct as ld, quad_figures, quad_lap, quad_lines, quad_tries
from tools.sim.direct_motion import Flown, across
from tools.sim.direct_nose import AWAY

#: What each rotor is to have left: its drive's pull in a gust of so many m/s up its shaft at a bend's g, a share of its amps.
GUST_M_S, SPARE = 4.5, 0.25
#: What of its pack's charge a course is laid on, the least it has in its second lap; the rounds in which its bus and the amps that leaves come to one another.
LEFT, SETTLED = 0.8, 30
#: What a drive may draw over a lap, A, by its mean square. Flown, its loop and the law's corrections take 4 A besides.
WARM_A = 68.0
#: The least pull, g; how fast the axis turns, rad/s; what of a whole tilt that may take; how fast a rotor's pull may change, of its collective's whole a second.
LEAST_G, TURN, SHARE, MOVED = 0.9, 13.0, 0.5, 20.0
#: What of a whole turn of the four's a line may give its nose, a share; how far to the side its nose may go, a metre a metre, and so many m/s besides.
YAWED, SKEW, FREE_M_S = 0.3, 1.0, 2.0
#: The air through a disc the pull is told at, m/s.
AIRS = np.linspace(-60.0, 60.0, 481)
#: What a blade is to have left over its own boom, m: the arm bends 10 mm, its hub turns 30 mrad, the blade swings 15 mm more.
BOOM_M, REACHES, TRIED, NEARER_M = 0.055, ((-110.0, 120.0), (-25.0, 25.0), (-5.0, 35.0), (-22.0, 22.0), (-10.0, 10.0), (-12.0, 12.0)), 1200, 0.02
#: The room its tips have in a gate's frame, past what stands.
GATE_M, ROOM_M, ASLANT_M = 0.35, 0.45, 0.15
#: A lap's nodes as its guesses are sought, and as the quickest are; a round's seconds of this machine's; a way's nodes and its rounds' seconds.
ROUGH, NODES, ROUND_S, WAY_NODES, WAY_S = 176, 260, 110.0, 90, (90.0, 60.0, 60.0)
#: How long into the lap the pad's way joins it and before its end the stand's leaves it, s, each a try; over how much of a way's first guess it is drawn aside to where it stands.
JOINS_S, LEAVES_S, ASIDE = (0.9, 1.2, 1.4, 1.6, 1.8, 2.0, 2.2), (0.9, 1.2, 1.5, 1.7, 1.9, 2.1, 2.4), 0.6
#: How many guesses of its own a lap is sought from, and the pace a guess has from gate to gate, m/s.
SEEDS, PACES = 23, (16.0, 24.0)
#: The nodes held at a stand; how many of the ways tried are sought on.
STOOD, BEST = 3, 4


def _rooms(pull, air=0.0, ahead=0.0, turns=(0.0, 0.0), aside=0.0):
    """What each rotor's tips have left over its own boom, m, in a node's air, speed and turns."""
    (wx, wz), ones = turns, np.ones(len(SIDES))
    sides, ends = np.array(SIDES, float).T
    own = CANT_C * air - (CANT_S * ahead + SWINGS[0] * wx) * ends + SWINGS[2] * wz * sides
    pitch, thrust = COLL_RAD * (pull / hline.PULL + own / hline.CLIMB), pull * MASS_KG / (len(SIDES) * CANT_C) * ones
    lean, _beside, up, _hub = blades.driven_np(GOV_RAD_S / GEAR * ones, pitch, thrust, (aside, air, ahead), (wx, 0.0, wz))
    return blades.spared_np(pitch, up, lean, 0.0 * ones, 0.0 * ones, (1.0,))


def _booms():
    """[`direct_bounds.Boom` a rotor]: `_rooms` told by straight rows."""
    rng = np.random.default_rng(1)
    does = np.stack([uniform(rng, low, high, TRIED) for low, high in REACHES])
    pull, air, ahead, aside, nod, bank = does
    rooms = np.array([_rooms(p, u, v, (n, -b), w) for p, u, v, w, n, b in does.T])
    rows = np.stack([np.ones(TRIED), pull, air, nod, bank, *(way * by for way in (ahead, aside) for by in (np.ones(TRIED), pull, air, way))], 1)
    out = []
    for side, room in zip(SIDES, rooms.T):
        weight = 1.0 / (NEARER_M + np.maximum(room, 0.0))
        still, lift, blown, *turns, a, b, c, d, e, f, g, h = blas.lstsq(rows * weight[:, None], room * weight)[0].tolist()
        out.append(db.Boom(*side, still - BOOM_M, lift, blown, tuple(turns), (a, b, c, d), (e, f, g, h)))
    return out


def craft():
    """`direct_bounds.Craft` of the heliquad."""
    gives = pull_given()
    drives = hline.PULL * np.array([pitched.most(hline.HELD, gives, GOV_RAD_S, float(q) + GUST_M_S, 1.0) for q in AIRS])
    reach = hline.PULL * np.minimum(STALL, LINKAGE - AIRS / hline.CLIMB) - SPARE * hline.PULL
    ahead, aside = [db.Tilt(hline.PULL * TILT / whole, held, SHARE * whole, swing) for whole, held, swing in (
        (k * GOV_RAD_S * GOV_RAD_S / INERTIA[n], blades.holds()[n] / INERTIA[n], SWINGS[n]) for k, n in ((K_PITCH, 0), (K_ROLL, 2)))]
    (by_pull, by_air), (x, y, z), whole = blades.backs(), INERTIA, K_YAW * GOV_RAD_S * GOV_RAD_S / INERTIA[1]
    nose = db.Nose(hline.PULL * airframe.TURN / whole, YAWED * whole, ((x + y - z) / x, (z + y - x) / z, (z - x) / y), SKEW, FREE_M_S)
    back = tuple((MASS_KG * by_pull / inertia, by_air / inertia) for inertia in (x, z))
    return db.Craft(GRAVITY, hline.DRAG, AIRS, np.minimum(drives, reach), ahead, aside, nose, (CANT_C, CANT_S), back, PULL_G * GRAVITY, LEAST_G * GRAVITY, TURN, MOVED * hline.PULL, tuple(_booms()), db.Warm(WARM_A * WARM_A, _drawn))


def _drawn(pulls, own, over):
    """What a drive draws, A, as its rotor pulls `pulls` m/s^2 of the craft's at the governed speed."""
    rotor, edge = hline.ROTOR, 1.0 + (1.0 - airframe.INFLOW_FLOOR) * np.minimum(airframe.INFLOW_FLOOR, over / (GOV_RAD_S * airframe.TIP_R))
    load = pitched.load_np(airframe.HEAD, pulls / hline.PULL / edge, own, edge, GOV_RAD_S)
    return (rotor.drag * GOV_RAD_S * GOV_RAD_S * load + rotor.b * GOV_RAD_S) / rotor.kt


def pull_given():
    """What a drive gives at the governed speed on war emergency power, N m, LEFT of its pack's charge."""
    volts, amps = flightpack.open_volts(LEFT, PACK), pull.I_WEP
    for _ in range(SETTLED):
        bus = flightpack.sagged(volts, len(SIDES) * pull.watts(GOV_RAD_S, amps, amps, hline.ROTOR), PACK)
        amps = min(pull.I_WEP, 0.5 * (amps + pull.room(GOV_RAD_S, bus, hline.ROTOR)))
    return pull.given(GOV_RAD_S, bus, pull.I_WEP, hline.ROTOR)


def by():
    """What a course is laid by (`quad_lap.By`): its gates' rooms and what stands."""
    limits = bd.Limits(GRAVITY, hline.DRAG, PULL_G * GRAVITY, LEAST_G * GRAVITY, TURN, craft().ahead.most, PULL_G * GRAVITY, hline.CLIMB, -np.inf, 0.0)
    return quad_lap.By(quad_figures.Craft(hline.STANDS_M, DISC_M, REACH_M), limits, limits, GATE_M, ROOM_M, hline.STANDS_M, ASLANT_M)


def _among(line):
    """`direct_bounds.Course` of a `leasttime.Line`: what it is laid among."""
    return db.Course(tuple(line.windows), line.solids, line.low, tuple(line.tip))


def read(row):
    """The kept lap's `row` as a `direct_motion.Flown`."""
    each = np.array([seconds / spans for _name, spans, seconds in row['pieces'] for _ in range(spans)])
    flown = ld.begun(ld.Kept(quad_lines.UNIT_M * np.array(row['at'], float), each), row['gates'], craft())
    return flown._replace(nose=quad_lines.UNIT_M * np.array(row['nose'], float)) if 'nose' in row else flown


def renoded(flown, nodes):
    """The round line `flown` on so many nodes, as close to one another as they were."""
    from scipy.interpolate import CubicSpline
    t = np.concatenate([[0.0], np.cumsum(flown.each)])
    now = np.interp(np.arange(nodes + 1) * len(flown.at) / nodes, np.arange(len(t)), t)
    near = [int(np.searchsorted(now, t[k], side='right')) - 1 for k in flown.near]
    at, nose = (CubicSpline(t, np.vstack([rows, rows[:1]]), bc_type='periodic')(now[:-1]) for rows in (flown.at, flown.nose))
    line = ld.begun(ld.Kept(at, np.diff(now)), near, craft())
    return line._replace(nose=across(nose, line.up))


def _lap(flown):
    """The lap's stand-in for what lays a course (`quad_lap`): its seconds, its nodes and its gates."""
    return quad_lap.lap_on(float(flown.each.sum()), list(flown.near), len(flown.at), by())


def drawn(seed):
    """A lap's first guess of `seed`'s."""
    from scipy.interpolate import CubicSpline
    rng = np.random.default_rng(seed)
    windows = quad_lap.lap_on(1.0, [0] * len(grounds.GATES), ROUGH, by()).windows
    places = []
    for window, (aside, over) in zip(windows, uniform(rng, -1.0, 1.0, (len(windows), 2))):
        _way, right, up = bd.framed(window.way)
        half, under, high = window.half
        places.append(np.array(window.middle) + aside * half * right + (high if over > 0.0 else under) * over * up)
    gates = np.array(places)
    far = np.sqrt(((np.roll(gates, -1, 0) - gates) ** 2).sum(1))
    t = np.concatenate([[0.0], np.cumsum(far / uniform(rng, *PACES, len(far)))])
    line, now = CubicSpline(t, np.vstack([gates, gates[:1]]), bc_type='periodic'), np.arange(ROUGH) * t[-1] / ROUGH
    near = [min(ROUGH - 1, int(np.searchsorted(now, q, side='right')) - 1) for q in t[:-1]]
    return ld.begun(ld.Kept(line(now), np.full(ROUGH, t[-1] / ROUGH)), near, craft())


def rounds(job):
    """(a lap sought in so many rounds, how far it breaks its bounds): `job` its guess and the rounds."""
    flown, many = job
    line = ld.Line(craft(), _among(_lap(flown)))
    for _ in range(many):
        flown = line.sought_on(flown, ROUND_S)
    return flown, sum(line.broken_by(flown).values())


class Way(NamedTuple):

    """A way of the lap's: its line, where it leaves off being the lap's own (the lap's node its row begins or ends at),
    and the lap's seconds it goes in place of."""

    flown: Flown
    node: int
    saved: float


def _stood(at, count):
    """`count` nodes of a stand at `at`: (their places, axes, pulls, noses)."""
    return np.tile(np.array(at, float), (count, 1)), np.tile(db.UP, (count, 1)), np.full(count, GRAVITY), np.tile(AWAY, (count, 1))


def _run(lap, begins, long, still):
    """(a way's first guess along the `lap`'s own way: its places, axes, pulls, noses, a span's seconds)."""
    from scipy.interpolate import CubicSpline
    n, first = len(lap.at), lap.near[0]
    t, at = np.concatenate([[0.0], np.cumsum(np.roll(lap.each, -first))]), np.roll(lap.at, -first, 0)
    line, u = CubicSpline(t, np.vstack([at, at[:1]]), bc_type='periodic'), np.linspace(0.0, 1.0, WAY_NODES + 1)
    off, whole, step = begins == 0.0, 2.0 * long, 2.0 * long / WAY_NODES
    on = whole * (u ** 3 - 0.5 * u ** 4) if off else whole * (u - u ** 3 + 0.5 * u ** 4)          # its pace a smooth step from none to the lap's or back: half of it in all
    share = np.clip((1.0 - u if off else u) / ASIDE - (1.0 - ASIDE) / ASIDE, 0.0, 1.0)
    end = line(0.0 if off else begins + long)
    places = line((begins + on) % t[n]) + (share * share * (3.0 - 2.0 * share))[:, None] * (still - end)
    vel, acc = np.gradient(places, step, axis=0), np.gradient(np.gradient(places, step, axis=0), step, axis=0)
    told = ld.pulled(ld.Kept(places, np.full(WAY_NODES + 1, step)), vel, acc, (), craft(), 0 if off else -1)
    return places, told.up, np.clip(told.lift, LEAST_G * GRAVITY, PULL_G * GRAVITY), told.nose, step


def _sought(job):
    """A way sought in its rounds: (its line, its course, the nodes held, those counted)."""
    flown, course, held, counted = job
    line = ld.Line(craft()._replace(warm=None), course, held, counted)
    for seconds in WAY_S:
        flown = line.sought_on(flown, seconds)
    return flown, sum(line.broken_by(flown).values())


def _off(lap, join_s):
    """(a try of the pad's way into the `lap`, `join_s` s past its first gate; its end; the seconds saved)."""
    n, first, joined = len(lap.at), lap.near[0], quad_lap.JOINED
    since = np.concatenate([[0.0], np.cumsum(np.roll(lap.each, -first))])
    on = int(np.searchsorted(since, join_s))
    pad = np.array([0.0, quad_figures.PAD_UP_M, 0.0])
    *own_way, step = _run(lap, 0.0, float(since[on]), pad)
    own = (first + on + np.arange(joined + 1)) % n
    at, up, lift, nose = (np.concatenate([row[:-1], laps[own]]) for row, laps in zip(own_way, (lap.at, lap.up, lap.lift, lap.nose)))
    at[:STOOD], up[:STOOD], lift[:STOOD], nose[:STOOD] = _stood(pad, STOOD)
    line = quad_lap.way_at(_lap(lap), lap.at, (first, first + on + joined), seconds=float(WAY_NODES * step), off=True, by=by(), nodes=WAY_NODES,
                           near=lambda past: int(np.argmin(((at[:WAY_NODES] - lap.at[(first + past) % n]) ** 2).sum(1))))
    way = Flown(at, up, lift, np.concatenate([np.full(WAY_NODES, step), lap.each[own]]), tuple(min(w.near, len(at) - 2) for w in line.windows), nose)
    k = np.arange(len(at))
    return (way, _among(line), (k < STOOD) | (k >= WAY_NODES), (k >= STOOD - 1) & (k <= WAY_NODES + 1)), (first + on + joined) % n, float(since[on + joined])


def _out(lap, leave_s):
    """... of the way out of the `lap`, `leave_s` s before its first gate, onto the stand."""
    n, first, joined = len(lap.at), lap.near[0], quad_lap.JOINED
    until = np.concatenate([[0.0], np.cumsum(np.roll(lap.each, -first)[::-1])])
    back = int(np.searchsorted(until, leave_s))
    leaves, since, stand = first - back, until[back] - until[back::-1], np.array(quad_lap.STAND)
    *own_way, step = _run(lap, float(lap.each.sum() - until[back] + since[joined]), float(until[back] - since[joined]), stand)
    own = (leaves + np.arange(joined + 1)) % n
    at, up, lift, nose = (np.concatenate([laps[own], row[1:]]) for row, laps in zip(own_way, (lap.at, lap.up, lap.lift, lap.nose)))
    at[-STOOD:], up[-STOOD:], lift[-STOOD:], nose[-STOOD:] = _stood(stand, STOOD)
    line = quad_lap.way_at(_lap(lap), lap.at, (leaves, first), seconds=float(WAY_NODES * step), off=False, by=by(), nodes=WAY_NODES,
                           near=lambda past: joined + int(np.argmin(((at[joined:] - lap.at[(leaves + past) % n]) ** 2).sum(1))))
    way = Flown(at, up, lift, np.concatenate([lap.each[own[:-1]], np.full(WAY_NODES + 1, step)]), tuple(min(w.near, len(at) - 2) for w in line.windows), nose)
    k, many = np.arange(len(at)), len(at)
    return (way, _among(line), (k <= joined) | (k >= many - STOOD), (k >= joined - 1) & (k <= many - STOOD)), leaves % n, float(since[-1])


def _again(kept, name, lap):
    """A try from the way `name` as it was `kept`, laid onto the `lap`: (it, its node, the seconds saved)."""
    from scipy.interpolate import CubicSpline
    row, n, joined, off = kept[name], len(lap.at), quad_lap.JOINED, name == 'off'
    at, nose = (quad_lines.UNIT_M * np.array(row[told], float) for told in ('at', 'nose'))
    each, first, many = np.array([piece[2] for piece in row['pieces']]), lap.near[0], len(at)
    own = (kept['lap']['join'] - joined if off else kept['lap']['leave']) + np.arange(joined + 1)
    there = np.arange(many - joined - 1, many) if off else np.arange(joined + 1)
    at[there], nose[there], each[there[:-1]] = lap.at[own % n], lap.nose[own % n], lap.each[own[:-1] % n]
    t = np.concatenate([[0.0], np.cumsum(each)])
    line = CubicSpline(t, at, bc_type='clamped' if off else 'natural')
    way = ld.pulled(ld.Kept(at, np.append(each, each[-1])), line(t, 1), line(t, 2), (), craft())
    up, lift = way.up, way.lift
    up[there], lift[there] = lap.up[own % n], lap.lift[own % n]
    still = np.arange(STOOD) if off else np.arange(many - STOOD, many)
    at[still], up[still], lift[still], nose[still] = _stood(at[0 if off else -1], STOOD)
    since = np.concatenate([[0.0], np.cumsum(np.roll(lap.each, -first))])
    passed = (own[-1] - first) % n if off else (first - own[0]) % n
    window = quad_lap.way_at(_lap(lap), lap.at, (first, first + passed) if off else (first - passed, first), seconds=float(each.sum()), off=off, by=by(), nodes=many - joined - 1,
                             near=lambda past: int(np.argmin(((at - lap.at[(first + past if off else first - passed + past) % n]) ** 2).sum(1))))
    k = np.arange(many)
    held, counted = ((k < STOOD) | (k >= many - joined - 1), (k >= STOOD - 1) & (k <= many - joined)) if off else ((k <= joined) | (k >= many - STOOD), (k >= joined - 1) & (k <= many - STOOD))
    flown = Flown(at, up, lift, np.append(each, each[-1]), tuple(min(w.near, many - 2) for w in window.windows), nose)
    return (flown, _among(window), held, counted), int(own[-1 if off else 0]) % n, float(since[passed] if off else lap.each.sum() - since[n - passed])


def _soonest(tries, told):
    """The `Way` of `tries` soonest done of those that hold: all sought, and the BEST of them sought on."""
    def cost(way, left):
        return way.flown.each[:-1].sum() - way.saved + 10.0 * min(left, 1.0)

    def sought(some):
        done = quad_tries.side_by_side(_sought, [job for job, _node, _saved in some])
        return [(Way(flown, node, saved), left, (flown, *job[1:])) for (flown, left), (job, node, saved) in zip(done, some)]
    first = sorted(sought(tries), key=lambda got: cost(*got[:2]))[:BEST]
    ways = first + sought([(job, way.node, way.saved) for way, _left, job in first])
    for way, left, _job in ways:
        told('  %.2f s for %.2f of the lap, %.3f broken' % (way.flown.each[:-1].sum(), way.saved, left))
    return min(ways, key=lambda got: cost(*got[:2]))[0]


def _row(name, flown, last):
    """A line as it is kept: a piece a span, its places in UNIT_M and its noses in as much of a unit."""
    each = flown.each if last else flown.each[:-1]
    return {'pieces': tuple((name, 1, round(float(seconds), 9)) for seconds in each),
            **{name: tuple(tuple(int(round(float(c) / quad_lines.UNIT_M)) for c in p) for p in rows) for name, rows in (('at', flown.at), ('nose', flown.nose))}}


def lapped(kept, more, seeds, told=print):
    """The least-time lap sought from the one `kept` and from so many guesses of its own (`drawn`)."""
    field = quad_tries.side_by_side(rounds, [(guess, 1) for guess in (renoded(read(kept['lap']), ROUGH), *(drawn(seed) for seed in range(seeds)))])
    for flown, left in sorted(field, key=_worth):
        told('  a lap in %.3f s, %.3f broken' % (flown.each.sum(), left))
    best = quad_tries.side_by_side(rounds, [(renoded(flown, NODES), more) for flown, _left in sorted(field, key=_worth)[:quad_tries.JOBS]])
    return min(best, key=_worth)[0]


def _worth(got):
    """What a line found counts as, s: its seconds, and what is broken at a tenth of a second a hundredth."""
    flown, left = got
    return float(flown.each.sum()) + 10.0 * left


def raced(kept, more, seeds=0, told=print):
    """{'off', 'lap', 'out'} as they are kept."""
    lap = lapped(kept, more, seeds, told) if seeds else rounds((read(kept['lap']), more))[0]
    told('the lap in %.3f s, %s broken' % (lap.each.sum(), {name: round(past, 3) for name, past in ld.Line(craft(), _among(_lap(lap))).broken_by(lap).items() if past > 1e-3}))
    old = {name: [_again(kept, name, lap)] if not seeds and 'nose' in kept[name] else [] for name in ('off', 'out')}
    off, out = _soonest([*old['off'], *(_off(lap, s) for s in JOINS_S)], told), _soonest([*old['out'], *(_out(lap, s) for s in LEAVES_S)], told)
    return {'off': _row('off', off.flown, False), 'lap': dict(_row('lap', lap, True), gates=tuple(int(k) for k in lap.near), join=int(off.node), leave=int(out.node)),
            'out': _row('out', out.flown, False)}
