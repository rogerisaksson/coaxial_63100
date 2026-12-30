"""The 700 helicopter past the spectator, wide and fast: rings of 28 m, a tic-toc the runway long.

    card = wide.opened(card)        # its show's card: two of its funnels a wide ring each, the long tic-toc and a dash back after its weave

What a figure's tone does is what the helicopter does toward the spectator and from them: round a circle of 3.5 m at 12 m/s it bent 0.6 of a halftone
either way, in a tic-toc walked down the runway at 6 m/s 0.2. A ring goes through home, its middle on the runway's far side, down it or up it, its near
side NEAR_M from the spectator; the helicopter slides round it, nose or tail in, from a stand to a stand: 1.1 halftones either way. The long tic-toc
is flown on the speed it is come to with: 1.0 coming, 0.7 going.
"""
import functools
import math
from typing import NamedTuple

from machine import libm
from machine.aircraft import airfield
from machine.aircraft.aerobatics import ease
from machine.aircraft.heli700.airframe import STUNTS, TICTOC_HZ
from machine.aircraft.helicopter.scraped import eased_back, going, there, told_along

#: A ring's radius, m, how near the spectator it comes, m, and how fast the helicopter goes round it, m/s: 3.2 g across, of the 4.7 its rotor pulls.
#: Of 12 m at 21.5 m/s, 3.9 g, two such left its board so hot that the course after them ended in its first lap. What it comes to that in, s: in 1.7
#: the drive's 90 A were not enough, the head lost 15 % of its turns and the helicopter the ring; how hard it is braked from it, m/s2, and how near its
#: round's end it is there, m; its miss of the ring taken back at RING_K, 1/s.
RING_M, NEAR_M, RING_M_S, IN_S, BRAKES, ROUND_M, RING_K = 14.0, 5.5, 21.0, 2.6, 22.0, 0.4, 3.0
#: Where the spectator stands (along, across) the runway, m: every page's (`terminal.views.show_quad`'s SPOT).
SPOT_AT = (-2.0, -10.0)


class Ring(NamedTuple):

    """A wide funnel: its row's figure, its middle (along, across) the runway from home, m, which way it goes round that (1 from along to across), whether
    its nose is out from the middle (0) or in to it (pi), its laps, how much higher it ends, m."""

    figure: str
    middle: tuple
    way: float
    nose: float
    laps: float
    climbs: float


def middle(up):
    """The middle (along, across) of the ring through home whose near side is NEAR_M from the spectator, m: up the runway of them, or down it."""
    away, far = libm.sq(SPOT_AT[0]) + libm.sq(SPOT_AT[1]), RING_M + NEAR_M
    share = 0.5 * (RING_M * RING_M + away - far * far) / away                      # how far along the way to the spectator it is, a share of that
    aside = math.sqrt(RING_M * RING_M / away - share * share) * (1.0 if up else -1.0)
    return share * SPOT_AT[0] - aside * SPOT_AT[1], share * SPOT_AT[1] + aside * SPOT_AT[0]


def _gone(of, route, along, across):
    """How far round the ring `of` the helicopter has come since its row began, m, by where it is itself: kept in the route, a pass's way more each."""
    is_at = libm.arctan2(across - of.middle[1], along - of.middle[0])
    fresh = {'began': route['at'], 'at': libm.arctan2(-of.middle[1], -of.middle[0]), 'gone': 0.0}
    run = route.get('round', fresh)
    run = (run, fresh)[int(run['began'] != route['at'])]
    turned = (is_at - run['at'] + math.pi) % math.tau - math.pi
    route['round'] = {'began': run['began'], 'at': is_at, 'gone': run['gone'] + of.way * RING_M * turned}
    return is_at, route['round']['gone']


def ring(of, route, now):
    """A wide ring's row (`aerobatics.fly`'s giver): `of` it, slid round from where it goes through home; `there` as it is round."""
    row, (along, across) = STUNTS[of.figure], told_along(route)
    at, gone = _gone(of, route, along, across)
    whole = of.laps * math.tau * RING_M
    left = max(0.0, whole - gone)
    there(route, left <= ROUND_M)
    # short of its pull it goes round as fast as that bends it, the ring its own
    fast = min(RING_M_S * math.sqrt(route['seen'].get('spares', 1.0)) * ease((now - route['at']) / IN_S), math.sqrt(2.0 * BRAKES * left))
    s, c = libm.sin(at), libm.cos(at)
    out, rate = RING_K * (RING_M - libm.hypot(along - of.middle[0], across - of.middle[1])), of.way * fast / RING_M
    x, z = airfield.placed(of.middle[0] + RING_M * c, of.middle[1] + RING_M * s)
    return dict(row, x=x, z=z, home=0.0, lined=0.0, height=row['height'] + of.climbs * ease(2.0 * gone / whole - 1.0), turn=math.degrees(rate),
                face=airfield.RUNWAY_RAD + at + of.nose, facing=1.0, **going(route, out * c - of.way * fast * s, out * s + of.way * fast * c))


#: The runway's long tic-toc: how far out along it the helicopter begins, and across, m; what it comes to there in SPED_S, m/s, its nose
#: ahead; the tic-toc from FROM_M to TO_M on that speed, let down to LAST_M_S as it goes: rocked, its cyclic is spent on the rocking, and of a
#: stand it came to 3 m/s in five seconds. UP_M up; its miss across taken back at RING_K.
OUT_M, ACROSS_M, FAST_M_S, SPED_S, FROM_M, TO_M, LAST_M_S, UP_M = 44.0, 1.0, 21.0, 1.5, 24.0, -24.0, 14.0, 2.2
_DOWN_IT, _DOWN = airfield.RUNWAY_RAD + math.pi, -1.0


def _run(route, row, fast, past, whole=True, back=None):
    """The `row` flown down the runway's line as `fast` as told, its nose ahead; `there` where the helicopter is `past`, m, and `whole`; its line come back to `back` fast, m/s, else by its
    miss of it."""
    along, across = told_along(route)
    there(route, along <= past and whole)
    x, z = airfield.placed(along, ACROSS_M)
    return dict(row, x=x, z=z, home=0.0, lined=0.0, height=UP_M, face=_DOWN_IT, facing=1.0, **going(route, _DOWN * fast, RING_K * (ACROSS_M - across) if back is None else back))


def sped(route, now):
    """The run up to the long tic-toc (`aerobatics.fly`'s giver)."""
    return _run(route, dict(STUNTS['hover'], lean=RUN_LEAN), FAST_M_S * ease((now - route['at']) / SPED_S), FROM_M)


def toc(route, now):
    """The long tic-toc's row (`aerobatics.fly`'s giver): rocked over its nose on the speed it came with; `there` past TO_M, its beat whole."""
    beats, along = (now - route['at']) * TICTOC_HZ, told_along(route)[0]
    left = min(1.0, max(0.0, (along - TO_M) / (FROM_M - TO_M)))
    return _run(route, dict(STUNTS['side_toc'], lean=TOC_LEAN), LAST_M_S + (FAST_M_S - LAST_M_S) * left, TO_M,
                abs(beats - round(beats)) <= 0.5 * route['seen']['dt'] * TICTOC_HZ, back=eased_back(route, told_along(route)[1] - ACROSS_M, TICTOC_HZ))


#: The pull along the ground on the run up and in the tic-toc, at the most, m/s2. In that its lean ahead turns over as the disc goes through its edge: at 10
#: the frame came round 6 rad/s about its mast there and the tail was asked 0.96 of its pitch to stop that, and it was no faster for it.
RUN_LEAN, TOC_LEAN = 32.0, 5.0


#: The dash back: how fast, m/s, come to from the tic-toc's own way in BACK_S, s, how high, m, how hard it is braked before home and pulls on the way,
#: m/s2, and how near home it is there, m.
BACK_M_S, BACK_S, BACK_UP_M, BACK_BRAKES, BACK_LEAN, HOME_M = 25.0, 1.7, 1.5, 20.0, 40.0, 1.0


def dash(route, now):
    """The dash's row (`aerobatics.fly`'s giver): nose first back up the runway past the spectator, low, and braked at home; `there` as it stands."""
    along, across = told_along(route)
    asked = -LAST_M_S + (BACK_M_S + LAST_M_S) * ease((now - route['at']) / BACK_S)
    there(route, along >= -HOME_M)
    x, z = airfield.placed(along, 0.0)
    return dict(STUNTS['hover'], x=x, z=z, home=0.0, lined=0.0, height=BACK_UP_M, lean=BACK_LEAN, face=airfield.RUNWAY_RAD, facing=1.0,
                **going(route, min(asked, math.sqrt(2.0 * BACK_BRAKES * max(0.0, -along))), -RING_K * across))


def _aimed(row, of):
    """The card's `row` with its nose brought round for the ring `of` that comes after it."""
    name, figure, *rest = row
    at = libm.arctan2(-of.middle[1], -of.middle[0])
    return name, dict(figure, face=airfield.RUNWAY_RAD + at + of.nose, facing=1.0), *rest


def opened(card):
    """A show's `card` with its long tic-toc and the dash back after its weave, its first funnel on its back and its first the right way up a wide ring
    each, the climbing lap in that."""
    x, z = airfield.placed(OUT_M, ACROSS_M)
    runs = (('run out', dict(STUNTS['hover'], x=x, z=z, height=UP_M, pace=RUN_OUT_M_S, face=airfield.RUNWAY_RAD, facing=1.0), RUN_OUT_S, TURNS_S, ''),
            ('run up', sped, 0.0, 0.0, 'there'), ('tic-toc pass', toc, 0.0, 0.0, 'there'), ('dash', dash, 0.0, 0.0, 'there'))
    down, up = Ring('hurricane', middle(False), 1.0, 0.0, 2.0, 0.0), Ring('funnel', middle(True), -1.0, math.pi, 2.0, CLIMBS_M)
    names = [row[0] for row in card]
    weave, poise, back, front = names.index('blade scrape') + 1, names.index('poise'), names.index('hurricane'), names.index('funnel')
    laid = {poise: (_aimed(card[poise], down),), front - 1: (_aimed(card[front - 1], up),), front + 1: (),
            back: (('hurricane', functools.partial(ring, down), 0.0, 0.0, 'there'),), front: (('funnel', functools.partial(ring, up), 0.0, 0.0, 'there'),)}
    rows = [new for k, row in enumerate(card) for new in laid.get(k, (row,))]
    return (*rows[:weave], *runs, *rows[weave:])


#: The way out to the long tic-toc's run up: how fast, m/s, how long, s, and how much of that its nose comes round in; how much higher
#: the funnel's second lap ends, m.
RUN_OUT_M_S, RUN_OUT_S, TURNS_S, CLIMBS_M = 22.0, 3.4, 0.6, 2.0
