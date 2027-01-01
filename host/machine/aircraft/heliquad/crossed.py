"""How near the blades of a side's two rotors pass one another as they turn.

    air = crossed.passes(motors, shafts, spots, tips)      # m, for each pair of PAIRS: the least air between the front rotor's blades' middles and the rear one's, as both go round
    met = crossed.met(air)                                 # the rotors whose blades touch: every pair's that come nearer than TOUCH_M

A side's two discs lean 36 degrees on one another and cross along one line between their hubs: each rotor's blades go through there twice a turn, the other's a quarter of a turn later. Nothing but
the two motors' step holds them so. A motor's place tells its blades': its belt turns the rotor once while the motor turns twice, and after half a turn of the rotor the other blade stands where the
first did, so one place of the motor is one place of the blades (`heliquad_form.solved`).
"""
import functools
import math

from machine import libm
from machine.aircraft import heliquad_form as form
from machine.aircraft.heliquad.airframe import GEAR, ROTORS, SIDES

#: The rotors that share a side, the front one first.
PAIRS = tuple((SIDES.index((side, 1.0)), SIDES.index((side, -1.0))) for side in (-1.0, 1.0))
#: How near two blades' middles come as their surfaces touch, m: a chord of 43 mm, 7 thick, at 36 deg to the other; 80 deg out of step as built (`tests.test_heliquad.MEET_DEG`).
TOUCH_M = 0.0245
#: How many places of half a turn are looked at; how far round from the craft's right its first blade is drawn at rest (`tools.render.heliquad_solid.SET_DEG`), rad; the blade's tip's radius, m.
PLACES, SET_RAD, _TIP = 45, 0.25 * math.pi, 1e-3 * form.TIP
#: Which way each rotor turns about its shaft; the places' own cosines and sines, each turned by where its rotor is.
WAYS = tuple(form.way(side, end) for side, end in SIDES)
ROUND = tuple((float(libm.cos(k * math.pi / PLACES)), float(libm.sin(k * math.pi / PLACES))) for k in range(PLACES))
#: A pass's input: the motors' places, rad; the shafts, three a rotor; the hubs, m, three a rotor; how high the tips stand off their discs, m: all round, along x and beside that, four each.
I_SHAFTS, I_SPOTS, I_TIPS, TOLD = ROTORS, 4 * ROTORS, 7 * ROTORS, 10 * ROTORS


def passes_np(inp, out):
    """The least air, m, between each of PAIRS' blades' middles over half a turn of both, into `out`."""
    import numpy as np
    shafts, spots, tips, way = inp[I_SHAFTS:I_SPOTS].reshape(ROTORS, 3).T, inp[I_SPOTS:I_TIPS].reshape(ROTORS, 3).T, inp[I_TIPS:TOLD].reshape(3, ROTORS), np.array(WAYS)
    at, goes = SET_RAD + way * inp[0:ROTORS] / GEAR, np.array(ROUND)
    # each disc as its blades' tips go round in it: across, x less what of that is along the shaft; beside, the shaft x across
    across = np.stack([1.0 - shafts[0] * shafts[0], -shafts[0] * shafts[1], -shafts[0] * shafts[2]]) + shafts * (tips[1] / _TIP)
    beside = np.stack([0.0 * shafts[0], shafts[2], -shafts[1]]) + shafts * (tips[2] / _TIP)
    fore, aft = np.array([pair[0] for pair in PAIRS]), np.array([pair[1] for pair in PAIRS])
    gap, on, off = spots[:, fore] - spots[:, aft], goes[:, 0:1], goes[:, 1:2] * way
    cos, sin = libm.cos(at), libm.sin(at)
    blade = across[:, None, :] * (cos * on - sin * off) + beside[:, None, :] * (sin * on + cos * off)
    a, b = blade[:, :, fore], blade[:, :, aft]
    # two lines through two hubs, no longer than their blades: where each is nearest the other
    along, off_a, off_b = np.sum(a * b, 0), np.sum(a * gap[:, None], 0), np.sum(b * gap[:, None], 0)
    u = np.clip((along * off_b - off_a) / np.maximum(1e-9, 1.0 - along * along), -_TIP, _TIP)
    v = np.clip(along * u + off_b, -_TIP, _TIP)
    u = np.clip(along * v - off_a, -_TIP, _TIP)
    apart = gap[:, None] + u * a - v * b
    out[:] = np.sqrt(np.min(np.sum(apart * apart, 0), 0))


@functools.cache
def _compiled():
    """`passes_np` compiled, its input and its output."""
    import numpy as np
    from tools.cores import bodied
    return bodied.on_args(passes_np, 'heliquad_crossed', (0, 1)), np.zeros(TOLD), np.zeros(len(PAIRS))


def passes(motors, shafts, spots, tips):
    """[m] for each of PAIRS: the least air between their blades' middles as both go round, the `motors` at so many rad, each rotor's shaft and hub as its arm has them (`arms.Arms.stands`), its
    tips as high off its disc as `tips` (`blades.Blades.told`)."""
    step, inp, out = _compiled()
    inp[0:I_SHAFTS], inp[I_SHAFTS:I_SPOTS], inp[I_SPOTS:I_TIPS], inp[I_TIPS:] = motors, [v for row in shafts for v in row], [v for row in spots for v in row], tips.reshape(-1)
    step(inp, out)
    return out.tolist()


def met(air):
    """The rotors whose blades touch another's, by the `air` each pair has (`passes`)."""
    return [k for pair, least in zip(PAIRS, air) if least < TOUCH_M for k in pair]
