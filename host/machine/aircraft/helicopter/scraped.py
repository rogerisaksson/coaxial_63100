"""The helicopter's runs along the runway, its blades' tips on it: a tic-toc down, a weave back up.

    SWEEP = sweep.Swept(..., then=scraped.RUNS, end=scraped.FROM_M)     # flown on from where the helicopter's sweep ends

Thrown from side to side before the spectator. Down the runway (`toc`) its nose is ahead and its disc on edge, rocked a
quarter turn over its nose two and a half times a second as the row's `speed` walks it past, a tip in the asphalt at each
swing. With its nose to them it went broadside, its disc's face to its way. Back up it (`weave`) it leans from one side of
the line to the other, as far as its low tip lets it (`skim`). Each ends where the helicopter is, not when: against a wind the tic-toc walks half as fast.
"""
import math

from machine import libm
from machine.aircraft import airfield
from machine.aircraft.aerobatics import ease
from machine.aircraft.helicopter.airframe import STUNTS, TICTOC_HZ

#: The runs' ends along the runway, m: from where the sweep is left past the spectator, at -2, as far the other way, and
#: back up it to where the figures are taken over home.
FROM_M, TO_M, HOME_M = 10.0, -11.0, 6.0
#: The tic-toc's first swing goes 35 degrees past its others: begun OVER_M over the height it scrapes at, it is down to that in
#: DOWN_S.
OVER_M, DOWN_S = 0.25, 1.0
#: As it rocks, its pull goes from side to side across its way: its miss of its line is taken back at BACK_K, 1/s, and no faster than BACK_M_S. Taken back as
#: read, the beat with it, at 1.5 a second and more, the 700 went 1.5 m aside with a tip too deep in the runway, 9 runs of 9.
BACK_K, BACK_M_S = 1.0, 0.4
#: The weave: its half width across the line, m, its beat, rad/s, its speed along the runway, m/s, and the seconds it comes to
#: them in from the tic-toc's the other way, its nose brought round: asked at once, the pull that took put the tail's fin in the runway. The helicopter's
#: miss of its place across is taken back at ACROSS_K, 1/s: on its spot's own hold its swings lay 1.3 m to one side.
WIDE_M, BEAT_RAD_S, ALONG_M_S, SPED_S, ACROSS_K = 0.9, 5.2, 8.0, 1.0, 2.5
#: ... climbed out of by UP_M over its last OUT_M, m, and braked up there: braked at 0.35 m, its nose up, the fin struck.
UP_M, OUT_M = 1.1, 2.5
_DOWN_IT, _BACK, _UP = airfield.RUNWAY_RAD + math.pi, -1.0, 1.0


def there(route, there):
    """What the row holds: `there` once the run is at its end."""
    route['holds'] = (route.get('holds', ()), ('there',))[int(there)]


def told_along(route):
    """(along, across) the runway, m, of the helicopter as its row's giver is told it (`aerokin.seen`)."""
    s, c = libm.sin(airfield.RUNWAY_RAD), libm.cos(airfield.RUNWAY_RAD)
    x, _y, z = route['seen']['at']
    return x * s + z * c, x * c - z * s


def going(route, way, across):
    """{speed, slide}, m/s, of the helicopter's heading that goes `way` along the runway and `across` it."""
    off = airfield.RUNWAY_RAD - route['seen']['heading']
    s, c = libm.sin(off), libm.cos(off)
    return {'speed': way * c - across * s, 'slide': way * s + across * c}


def eased_back(route, across, hz):
    """How fast a helicopter that rocks `hz` times a second over its nose is asked across its line, m/s, to come back onto it from `across`, m: read over a beat."""
    dt = route['seen']['dt']
    route['aside'] = aside = route.get('aside', across) + min(1.0, dt * hz) * (across - route.get('aside', across))
    return max(-BACK_M_S, min(BACK_M_S, -BACK_K * aside))


def toc(route, now):
    """The tic-toc's row (`aerobatics.fly`'s giver): rocked over its nose, that ahead, walked down the runway;
    `there` past TO_M, its beat whole."""
    row, beats = STUNTS['runway_toc'], (now - route['at']) * TICTOC_HZ
    along, across = told_along(route)
    whole = abs(beats - round(beats)) <= 0.5 * route['seen']['dt'] * TICTOC_HZ
    there(route, along <= TO_M and whole)
    x, z = airfield.placed(along, 0.0)
    return dict(row, x=x, z=z, height=row['height'] + OVER_M * (1.0 - ease((now - route['at']) / DOWN_S)), face=_DOWN_IT, facing=1.0,
                **going(route, _BACK * row['speed'], eased_back(route, across, TICTOC_HZ)))


def weave(route, now):
    """The weave's row (`aerobatics.fly`'s giver): from side to side of the runway's line up it, its nose along it, a tip
    down on each side; `there` past HOME_M."""
    t, (along, across), row = now - route['at'], told_along(route), STUNTS['weave']
    there(route, along >= HOME_M)
    on, out, beat = ease(t / SPED_S), ease((along - HOME_M + OUT_M) / OUT_M), BEAT_RAD_S * t
    wide, came = WIDE_M * on * (1.0 - out), _BACK * STUNTS['runway_toc']['speed']
    side = wide * libm.sin(beat)
    x, z = airfield.placed(along, side)
    return dict(row, x=x, z=z, height=row['height'] + UP_M * out, skim=1.0 - out, face=airfield.RUNWAY_RAD, facing=1.0, **going(
        route, came + (_UP * ALONG_M_S - came) * on, wide * BEAT_RAD_S * libm.cos(beat) + on * ACROSS_K * (side - across)))


#: The runs as a card's rows, from where the sweep ends (`sweep.Swept`'s `then`): down to the runway with the nose along it,
#: the tic-toc, the weave, and home over the middle from where that is left.
RUNS = (('nose in', dict(STUNTS['hover'], **dict(zip('xz', airfield.placed(FROM_M, 0.0))), height=0.6, face=_DOWN_IT, facing=1.0),
         0.6, 0.6, 'held'),
        ('tic-toc run', toc, 0.0, 0.0, 'there'), ('blade scrape', weave, 0.0, 0.0, 'there'),
        ('home', STUNTS['home'], 0.8, 0.5, 'held'))
