"""A heliquad struck: each rotor that strikes breaks and whips by itself, its own boom or the ground.

    wreck.whipped(rotors, sky, flight, dt)       # the wreck `dt` s older (`quad.flying.wrecked`'s `falls`)
"""
import math
import random

from machine.aircraft import weather
from terminal.views.helicopter import wreck
from terminal.views.quad import drives, flight as qflight

#: What the frame is thrown by as a rotor's first blade goes, N s: a third of what a blade of 43 g holds whose middle goes at 110 m/s; a rotor as good as still, rad/s.
BREAKS_NS, STILL = 1.6, 1.0


def _hits(rotor, sky, old, dt, dice):
    """[(N s, how much of it up, which way, where round its hub, rad)] a struck `rotor`'s blades hit by."""
    way, goes = wreck.over(sky), wreck.turns(rotor, sky)
    later = wreck.spends(rotor, sky) / max(1.0, math.tau * goes * wreck.REACH * sky._disc[1])
    many = int(goes * dt * wreck.HITS_A_TURN + dice.random())
    return [(BREAKS_NS, 1.0, way, way + math.pi)] * int(old <= dt) + [
        (later, wreck.UPWARD * dice.random(), math.tau * dice.random(), math.tau * dice.random()) for _ in range(many)]


def whipped(rotors, sky, flight, dt):
    """The wreck `dt` s older."""
    fell, reach = flight['wreck'], wreck.REACH * sky._disc[1]
    since, old, (x, _y, z) = fell.setdefault('since', {}), fell['for'], sky.state(False)['at']
    since.update({k: old for k in sky.struck(not since) if k not in since})
    sky.bladed(False, since)
    hits, volts, (gear, _drag) = [], flight['cells']['volts'], sky._gear_drag
    goes_on, seed = drives.stuck if old < wreck.STUCK_S else drives.fallen, len(rotors) * (int(wreck.PASSES * old) + int(wreck.PLACES * abs(x + z)))
    for k, (rotor, begun) in enumerate(zip(rotors, map(since.get, range(len(rotors))))):
        whips = begun is not None
        rubs = wreck.DRAGS_NM + wreck.spends(rotor, sky) / (math.tau * gear) if whips else 0.0
        goes_on(rotor, volts, dt, rubs=rubs)
        hits += [(k, *hit) for hit in _hits(rotor, sky, old - begun, dt, random.Random(seed + k))] if whips else []
    qflight.step_bus_and_heat(rotors, sky, flight, dt, qflight.quad.COOLING)
    if flight.get('air') is not None:
        weather.blown(flight['air'], dt)
    first = max(STILL, abs(rotors[0]['w']))
    fell['whips'] = sum(min(1.0, abs(rotor['w']) / first) for k, rotor in enumerate(rotors) if k in since)
    for k, push, up, way, at in hits:
        sky.thrown((push * math.cos(way), up * push, push * math.sin(way)), (reach * math.cos(at), 0.0, reach * math.sin(at)), k)
    sky.step([r['w'] for r in rotors], dt, flight.get('air'), driven=True)
