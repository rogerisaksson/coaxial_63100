"""A helicopter struck: its drives stuck on for a moment, its blades whipping about, its frame thrown.

    wreck.whipped(rotors, sky, flight, dt)       # the wreck `dt` s older (`quad.flying.wrecked`'s `falls`), where its craft's `Sky.whips`

A head holds kilojoules: broken, its blades hit the ground, the boom and what lies about once a turn or so and at no beat, till that is spent. The
controller takes a moment to know, its loop asking the speed it had: the head goes on whipping on all the board has. A film of one that struck on a full throttle has
12 to 58 knocks a second, 5 to 90 ms apart, for as long as its motor turned it.
"""
import functools
import math
import random

from terminal.views.quad import drives, flight as qflight

#: How long the drives are on after a strike, s; how often a head's blades hit something, times a turn; how much of a blow is up, a share of it along the ground.
STUCK_S, HITS_A_TURN, UPWARD = 1.2, 0.6, 0.6
#: What the frame is thrown by as the first blade goes, N s: a third of what a blade of 0.18 kg holds whose middle goes at 90 m/s. By the later hits alone a
#: helicopter stood on its skids through all of it.
BREAKS_NS = 5.5
#: What its broken blades' stumps drag on the ground by, N m at the motor: they stop it, where the hits go by its speed's square and never would.
DRAGS_NM = 0.5
#: A blade's tip over the radius it hits at, a share of the disc's; what tells one pass of a wreck from the next, a second, and one wreck from
#: another, a metre.
REACH, PASSES, PLACES = 0.8, 1e4, 1e7


def _turns(rotor, sky):
    """How fast its head turns, turns a second."""
    return abs(rotor['w']) / (math.tau * sky._gear_drag[0])


def _spends(rotor, sky):
    """What a turn of the head's hits take of it, J: a share of what it holds (`Sky.whips`)."""
    return sky.whips * 0.5 * rotor['rotor'].j * rotor['w'] * rotor['w']


def _over(sky):
    """The way its hub goes as the frame goes over, rad from x to z."""
    xm, (wx, _wy, wz) = sky._xm, sky._qv[3:6]
    return math.atan2(wx * xm[8] - wz * xm[6], wx * xm[2] - wz * xm[0])


def whipped(rotors, sky, flight, dt):
    """The wreck `dt` s older: its rotors on while they are stuck, let go then, both against their blades' hits; its frame thrown by each hit."""
    old, head = flight['wreck']['for'], rotors[0]
    flight['wreck']['whips'] = True
    sky.bladed(False)
    spends, turns = _spends(head, sky), _turns(head, sky)
    each = drives.stuck if old < STUCK_S else drives.fallen
    qflight.ran(rotors, sky, flight, dt, qflight.quad.COOLING, functools.partial(each, rubs=DRAGS_NM + spends / (math.tau * sky._gear_drag[0])))
    place = sky.state(False)['at']
    dice, reach = random.Random(int(PASSES * old) + int(PLACES * abs(place[0] + place[2]))), REACH * sky._disc[1]
    later = spends / max(1.0, math.tau * turns * reach)                       # a hit's N s: the energy it takes of a blade over how fast that goes
    # the first goes on with what threw it down: pushed that way, lifted on the side that rises
    over = _over(sky)
    hits = [(BREAKS_NS, 1.0, over, over + math.pi)] * int(old <= dt)
    hits += [(later, UPWARD * dice.random(), math.tau * dice.random(), math.tau * dice.random())] * int(turns * dt * HITS_A_TURN + dice.random())
    for push, up, way, at in hits:
        sky.thrown((push * math.cos(way), up * push, push * math.sin(way)), (reach * math.cos(at), 0.0, reach * math.sin(at)))
    sky.step([r['w'] for r in rotors], dt, flight.get('air'), driven=True)
