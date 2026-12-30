"""The 700 helicopter's tips on the ground: a tic-toc down the runway, a weave, a ring on the pad.

    SWEEP = sweep.Swept(..., then=scraped.RUNS, end=scraped.FROM_M)     # flown on from where the helicopter's sweep ends
    card = scraped.on_pad(card)                                         # its page's card, the pad's ring before its last climb

Thrown from side to side before the spectator. Down the runway (`toc`) its nose is ahead and its disc on edge, rocked a
quarter turn over its nose two and a half times a second as the row's `speed` walks it past, a tip in the asphalt at each
swing. With its nose to them it went broadside, its disc's face to its way. Back up it (`weave`) it leans from one side of
the line to the other, as far as its low tip lets it (`skim`). Each ends where the helicopter is, not when: against a wind the tic-toc walks half as fast.
"""
import math

from machine import libm
from machine.aircraft import airfield, runway
from machine.aircraft.aerobatics import ease, paced, placed
from machine.aircraft.heli700.airframe import ROTOR_R, STUNTS, TICTOC_HZ
from machine.aircraft.helicopter.scraped import eased_back, going, there, told_along

#: The runs' ends along the runway, m: from where the sweep is left past the spectator, at -2, as far the other way, and
#: back up it to where the figures are taken over home.
FROM_M, TO_M, HOME_M = 10.0, -11.0, 6.0
#: How high it comes in to the runs, its nose turned down the runway, m; the tic-toc's first swings go past its others: begun there, it is down to the
#: height it scrapes at in DOWN_S.
IN_M, DOWN_S = 1.6 * ROTOR_R, 4.0
#: The weave: its half width across the line, m, its beat, rad/s, its speed along the runway, m/s, and the seconds it comes to
#: them in from the tic-toc's the other way, its nose brought round: asked at once, the pull that took put the tail's fin in the runway. The helicopter's
#: miss of its place across is taken back at ACROSS_K, 1/s: on its spot's own hold its swings lay 1.3 m to one side.
WIDE_M, BEAT_RAD_S, ALONG_M_S, SPED_S, ACROSS_K = 1.1, 4.2, 8.0, 1.0, 2.5
#: ... climbed out of by UP_M over its last OUT_M, m, and braked up there: braked at 0.35 m, its nose up, the fin struck. Down to it from DOWN_M
#: over it goes as it comes to its beat: a metre of tail swung round at its height struck the runway two times in five.
UP_M, OUT_M, DOWN_M = 1.1, 2.5, 0.5 * ROTOR_R
#: The pad's ring: how far off the pad's middle it goes round that, m, how fast, rad/s, what it comes to that in and how long it goes on, s, and its
#: miss of the ring taken back at RING_K, 1/s. The leant pull holds it there with an eighth over to steer by: its tips asked twice as deep as down the
#: runway at the most, told as deep they left it none, and it swung out to 2.7 m. How long it then climbs on its back, and the right way up after that, s:
#: 45 m up, a fall of five seconds.
RING_M, RING_RAD_S, RINGED_S, RING_S, RING_K, RING_SKIM, ROCKET_S, LAST_S = 0.6, 3.3, 1.6, 4.0, 4.0, 2.0, 1.0, 0.3
_DOWN_IT, _BACK, _UP = airfield.RUNWAY_RAD + math.pi, -1.0, 1.0


def toc(route, now):
    """The tic-toc's row (`aerobatics.fly`'s giver): rocked over its nose, that ahead, walked down the runway;
    `there` past TO_M, its beat whole."""
    row, beats = STUNTS['runway_toc'], (now - route['at']) * TICTOC_HZ
    along, across = told_along(route)
    whole = abs(beats - round(beats)) <= 0.5 * route['seen']['dt'] * TICTOC_HZ
    there(route, along <= TO_M and whole)
    x, z = airfield.placed(along, 0.0)
    return dict(row, x=x, z=z, height=IN_M + (row['height'] - IN_M) * ease((now - route['at']) / DOWN_S), face=_DOWN_IT, facing=1.0,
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
    return dict(row, x=x, z=z, height=row['height'] + UP_M * out + DOWN_M * (1.0 - on), skim=on * (1.0 - out), face=airfield.RUNWAY_RAD, facing=1.0, **going(
        route, came + (_UP * ALONG_M_S - came) * on, wide * BEAT_RAD_S * libm.cos(beat) + on * ACROSS_K * (side - across)))


#: The runs as a card's rows, from where the sweep ends (`sweep.Swept`'s `then`): down to the runway with the nose along it,
#: the tic-toc, the weave, and home over the middle from where that is left.
RUNS = (('nose in', dict(STUNTS['hover'], **dict(zip('xz', airfield.placed(FROM_M, 0.0))), height=IN_M, face=_DOWN_IT, facing=1.0),
         0.6, 0.6, 'held'),
        ('tic-toc run', toc, 0.0, 0.0, 'there'), ('blade scrape', weave, 0.0, 0.0, 'there'),
        ('home', STUNTS['home'], 0.8, 0.5, 'held'))


def ring(route, now):
    """The pad's ring's row (`aerobatics.fly`'s giver): on its back round the pad's middle, its heading out from that, so its nose is to it, leant in as
    far as its low tip lets it (`skim`): that is on the pad all the way round; `there` after RING_S."""
    t, (along, across), row = now - route['at'], told_along(route), STUNTS['pad_scrape']
    there(route, t >= RING_S)
    on, out = ease(t / RINGED_S), route['seen']['heading'] - airfield.RUNWAY_RAD
    s, c, (pad, beside) = libm.sin(out), libm.cos(out), runway.PAD_AT
    r, rate, grows = RING_M * on, RING_RAD_S * on, RING_M * paced(t / RINGED_S) / RINGED_S
    to, side = pad + r * c, beside + r * s
    x, z = runway.placed(to, side)
    return dict(row, x=x, z=z, height=row['height'] + (STUNTS['snap_in']['height'] - row['height']) * (1.0 - on), skim=RING_SKIM * on, turn=math.degrees(rate),
                **going(route, grows * c - rate * r * s + RING_K * (to - along), grows * s + rate * r * c + RING_K * (side - across)))


def on_pad(card):
    """The page's `card` with what its pad sees before its last climb: flipped onto its back there, the ring, and up on its back, over as it goes."""
    names = [row[0] for row in card]
    at, (_name, figure, seconds, *_rest) = names.index('level') + 1, card[names.index('flip-in')]
    flown = (('pad flip', figure, seconds, 0.0, ''), ('rocket', STUNTS['rocket'], ROCKET_S, 0.1, ''), ('rocket flip', STUNTS['snap_up'], seconds, 0.0, ''))
    flip, *up = (placed(row, runway.PAD) for row in flown)
    return (*card[:at], flip, ('pad scrape', ring, 0.0, 0.0, 'there'), *up, *((*row[:2], LAST_S, *row[3:]) if row[0] == 'full tilt' else row for row in card[at:]))
