"""The air a craft flies through: a kind of weather, its wind swinging, its gusts, its eddies.

    air = weather.air(seed, 'gusty')              # still before its first second, that kind kept
    weather.blown(air, dt)                        # the air on: its wind, its gusts, its eddies
    wind = weather.wind_at(air['wind'], h)        # its wind where the frame is

What the frame is flown through, none of it told to its law (`AIR`).
"""
import math
import random

from machine.aircraft import compile as aircraft_compile
from machine import sown

_W = aircraft_compile.weather()

#: The air's kinds (`world.toml` `[weather]`): mean m/s, veer deg, veer s, gust m/s, every s, eddy m/s rms.
AIR = _W['air']
#: Weather tour order, kind dwell s, S-curve ease s, and random kind-turn range deg.
TOUR, KIND_S, EASE_S, TURN_DEG = tuple(AIR), _W['kind_s'], _W['ease_s'], _W['turn_deg']
#: Cosine-gust duration range s, amplitude share range, and off-wind angle range deg.
GUST_S, GUST_SHARE, GUST_DEG = _W['gust_s'], _W['gust_share'], _W['gust_deg']
#: Dryden frozen-turbulence spatial eddy scales m (frame, disc), minimum advection m/s, and disc/up shares.
EDDY_M, EDDY_DISC_M, EDDY_V_MIN = _W['eddy_m'], _W['eddy_disc_m'], _W['eddy_v_min']
EDDY_DISC, EDDY_UP = _W['eddy_disc'], _W['eddy_up']
#: Reference wind height m, power-law shear exponent, floor clamp m, shear ceiling, and eddy rise height m.
REF_M, SHEAR, SHEAR_M, SHEAR_MOST, RISE_M = _W['ref_m'], _W['shear'], _W['shear_m'], _W['shear_most'], _W['rise_m']
#: Rotor disc count for independent disc eddies, 2-stage integral scale factor, and white-noise gain.
DISCS = _W['discs']
_TWO_STAGE = 2.0
_SQRT2 = math.sqrt(2.0)
#: Cached per-(dt, speed) 2-stage eddy decay tuple (`test_wear` checks tuple + index 0 == dt).
decay_held: tuple = (None, None, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)


def air(seed=3, kind=None):
    """Air before its first second, still: the 'kind' it is in - toured from TOUR's first, or
    `kind` 'kept' -, how long 'for', its sizes 'come' so far (the wind's mean, its way's swing,
    its gusts', its eddies'); the 'way' its wind blows, rad from z toward x, the way it comes
    round 'to' and its 'swing', eased 'from' (its sizes, its way) where its kind turned; its
    'gust' (s into it, of, its share, rad off the way) and the seconds to the 'next'; the
    frame's 'eddy' and each disc's, m/s, and the first stages they follow, 'stirs'; what they
    make: its 'wind' at REF_M, m/s in the world, of it the 'steady' - its mean along its way -,
    the gust in it 'blows', m/s."""
    return {'kind': kind or TOUR[0], 'kept': kind is not None, 'for': 0.0, 'come': [0.0] * 4,
            'from': ([0.0] * 4, 0.0), 'way': 0.0, 'to': 0.0, 'swing': 0.0, 'gust': None,
            'next': 0.0, 'blows': 0.0, 'eddy': [0.0] * 3, 'eddies': [[0.0] * 3 for _ in range(DISCS)],
            'stirs': [[0.0] * 3 for _ in range(DISCS + 1)],
            'dice': random.Random(seed), 'wind': (0.0, 0.0, 0.0), 'steady': (0.0, 0.0, 0.0)}


def _eddied(air, gauss, dt, rough: float, speed: float):
    """The air's eddies `dt` s on at wind `speed` m/s, the frame's - given back - and each disc's, `rough` (m/s rms)
    stirred in by `gauss`: two first-order stages each over Dryden's spatial scales, decays kept while `(dt, speed)`
    hold."""
    global decay_held
    dec = decay_held
    if dec[0] != dt or dec[1] != speed:
        k0, k1 = math.exp(-_TWO_STAGE * speed * dt / EDDY_M), math.exp(-_TWO_STAGE * speed * dt / EDDY_DISC_M)
        dec = (dt, speed, k0, 1.0 - k0, math.sqrt(1.0 - k0 * k0), k1, 1.0 - k1, math.sqrt(1.0 - k1 * k1))
        decay_held = dec
    _dt, _sp, k0, om0, s0, k1, om1, s1 = dec
    eddy, stirs = air['eddy'], air['stirs']
    st0 = stirs[0]
    kick0 = (_SQRT2 * rough) * s0
    v0 = st0[0] = st0[0] * k0 + (1.0 * kick0) * gauss(0.0, 1.0)
    eddy[0] = eddy[0] * k0 + v0 * om0
    v1 = st0[1] = st0[1] * k0 + (EDDY_UP * kick0) * gauss(0.0, 1.0)
    eddy[1] = eddy[1] * k0 + v1 * om0
    v2 = st0[2] = st0[2] * k0 + (1.0 * kick0) * gauss(0.0, 1.0)
    eddy[2] = eddy[2] * k0 + v2 * om0
    eddies = air['eddies']
    kick1 = (_SQRT2 * (EDDY_DISC * rough)) * s1
    n_ed = min(len(eddies), len(stirs) - 1)
    for idx in range(n_ed):
        ed, st = eddies[idx], stirs[idx + 1]
        v0 = st[0] = st[0] * k1 + (1.0 * kick1) * gauss(0.0, 1.0)
        ed[0] = ed[0] * k1 + v0 * om1
        v1 = st[1] = st[1] * k1 + (EDDY_UP * kick1) * gauss(0.0, 1.0)
        ed[1] = ed[1] * k1 + v1 * om1
        v2 = st[2] = st[2] * k1 + (1.0 * kick1) * gauss(0.0, 1.0)
        ed[2] = ed[2] * k1 + v2 * om1
    return eddy


def blown(air, dt):
    """The air `dt` s on, its wind at REF_M: its kind's turn over, TOUR's next and a new way;
    its sizes eased to its kind's and its way round, swung; a gust begun where one is due,
    risen and fallen; its eddies turned over across Dryden's metres of the wind."""
    dice = air['dice']
    air['for'] += dt
    if not air['kept'] and air['for'] >= KIND_S:
        air['kind'], air['for'] = TOUR[(TOUR.index(air['kind']) + 1) % len(TOUR)], 0.0
        air['from'] = (list(air['come']), air['way'])
        air['to'] += math.radians(sown.uniform(dice, -TURN_DEG, TURN_DEG))
    mean, veer, veer_s, gust, every, rough = AIR[air['kind']]
    ease = min(1.0, air['for'] / EASE_S)
    ease *= ease * (3.0 - 2.0 * ease)
    was, way = air['from']
    come = air['come']
    mean = come[0] = was[0] + (mean - was[0]) * ease
    veer = come[1] = was[1] + (veer - was[1]) * ease
    gust = come[2] = was[2] + (gust - was[2]) * ease
    rough = come[3] = was[3] + (rough - was[3]) * ease
    air['way'] = way + (air['to'] - way) * ease
    air['swing'] += math.tau * dt / veer_s if veer_s else 0.0
    way = air['way'] + math.radians(veer) * math.sin(air['swing'])
    calm = air['gust'] is None
    if calm:
        air['next'] -= dt
    if calm and every and air['next'] <= 0.0:
        air['gust'] = (0.0, sown.uniform(dice, *GUST_S), sown.uniform(dice, *GUST_SHARE),
                       math.radians(sown.uniform(dice, -GUST_DEG, GUST_DEG)))
        air['next'] = every * sown.uniform(dice, 0.5, 1.5)
    blows, off = 0.0, 0.0
    if air['gust'] is not None:
        into, of, share, off = air['gust']
        blows = 0.5 * share * gust * (1.0 - math.cos(math.tau * into / of))
        air['gust'] = (into + dt, of, share, off) if into + dt < of else None
    eddy = _eddied(air, dice.gauss, dt, rough, max(EDDY_V_MIN, mean + blows))
    sw, cw = math.sin(way), math.cos(way)
    sx, sz = mean * sw, mean * cw
    air['blows'], air['steady'] = blows, (sx, 0.0, sz)
    air['wind'] = (sx + blows * math.sin(way + off) + eddy[0], eddy[1],
                   sz + blows * math.cos(way + off) + eddy[2])
    return air['wind']


def kept(air):
    """The air's kind stepped by hand: TOUR's first, kept, then the next; after the last, the
    tour again."""
    k = TOUR.index(air['kind']) + 1 if air['kept'] else 0
    air['kind'], air['kept'], air['for'] = TOUR[k % len(TOUR)], k < len(TOUR), 0.0
    air['from'] = (list(air['come']), air['way'])


def airspeeds(frame, air):
    """(the frame's speed as its flight controller has it - over the ground -, its speed
    through `air`), m/s: what its boards' observers are told, what their truths fly in."""
    wind = wind_at(air['wind'], frame['h'], air['steady']) if air else (0.0, 0.0, 0.0)
    return (math.sqrt(sum(float(v) ** 2 for v in frame['vel'])),
            math.sqrt(sum((float(v) - u) ** 2 for v, u in zip(frame['vel'], wind))))


def wind_at(wind, h, steady=(0.0, 0.0, 0.0)):
    """The air's speed `wind`, m/s at REF_M, where the frame is `h` m up: sheared along the
    floor, what of it is not `steady` - its gusts, its eddies, its rise and fall - none at the
    floor."""
    low, near = min(SHEAR_MOST, (max(h, SHEAR_M) / REF_M) ** SHEAR), min(1.0, max(0.0, h) / RISE_M)
    return (low * (steady[0] + near * (wind[0] - steady[0])), low * near * wind[1],
            low * (steady[2] + near * (wind[2] - steady[2])))
