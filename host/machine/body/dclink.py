"""The robot's DC link: its packs and boards' capacitance under its drives' power, bled by its boards.

    link = dclink.laid()                       # at the robot's packs' open-circuit volts (`drives.PACK_V`)
    dclink.step(link, tau, qvel, vadr, dt)     # its drives' torques at their speeds a step on: link['v']
    dclink.stepped(world, dt)                  # the world's, its step `compiled`; the robot's boards' buses driven

Each step the robot's drives' electrical power - the work they do, braking negative, their copper, each
board's housekeeping and switching - is drawn from its packs through their resistance; what comes
back they take no faster than their BMS's charge, the rest charges its boards' DC link. Solved
implicit in the link's volts (its RC, 0.52 ms, is under a step): the packs' linear share or their
charge's limit, whichever leaves the link higher. Past the text's bleed onset
(`shunt-regenerative-bus-overvoltage`) each board drives its d axis in proportion to its clamp, at
the current its drive's peak leaves its torque's - copper heat, no torque: the text's sinks,
unloaded, have the most. The sinks alone (880 W) let a hop down's landing to 60.78 V. The bleed's
share is solved with the link's volts at the step's end, its boards' current loops far under a step:
read at the step's start it fed back 22 A/V on the link's 6.9 a step and rang 60.0 -> 51.5 -> 57.8 V.
"""
import math

from machine.body import drives, mechatronics
from machine.texts import kernel
from machine.body.figure import JOINTS

_PACK, _INVS = mechatronics.robot()['pack'], mechatronics.library()['inverters']
_SHUNT = kernel.node('shunt-regenerative-bus-overvoltage', 'dc-bus')
#: The robot's packs: their resistance, ohm, their BMS's most charge, A; its boards' DC link, F.
PACK_OHM = _PACK['series'] * _PACK['cell_ohm'] / _PACK['parallel'] / len(_PACK['mounts'])
CHARGE_A = _PACK['cell_charge_a'] * _PACK['parallel'] * len(_PACK['mounts'])
DRIVEN = [j for j in JOINTS if not drives.passive(j)]
LINK_F = _PACK['board_link_f'] * len(DRIVEN)
#: The bleed's onset and clamp, V, scaled to its packs and its boards' ceilings.
_V_CEIL = min(float(_INVS[drives.STACKS[drives.kind(j)][2]]['volts']) for j in DRIVEN)
CLAMP_V = min(_V_CEIL, round(float(_SHUNT['max-voltage-v']) * drives.PACK_V / float(_SHUNT['nominal-voltage-v']), 4))
ONSET_V = round(CLAMP_V * float(_SHUNT['bleed-threshold-v']) / float(_SHUNT['max-voltage-v']), 4)


def laid():
    """The link at rest at the robot's packs' open-circuit volts: {v, peak, bled (J), id (A, JOINTS order)},
    each written in place - v, peak and bled 0-d."""
    import numpy as np
    driven = np.array([not drives.passive(j) for j in JOINTS])
    kt = np.array([drives.kt(j) if d else 1.0 for j, d in zip(JOINTS, driven)])
    ohm = np.array([drives.motors(j) * drives.r_ohm(j) if d else 0.0 for j, d in zip(JOINTS, driven)])
    house_w = math.fsum(float(_INVS[drives.STACKS[drives.kind(j)][2]]['housekeeping_w'])
                        + mechatronics.dry_loss(_INVS[drives.STACKS[drives.kind(j)][2]], drives.PACK_V)
                        for j in DRIVEN)
    return {'v': np.array(drives.PACK_V, float), 'peak': np.array(drives.PACK_V, float), 'bled': np.zeros(()),
            'id': np.zeros(len(JOINTS)), 'kt': kt, 'ohm': ohm,
            'amps': np.array([drives.peak(j) / drives.kt(j) if d else 0.0 for j, d in zip(JOINTS, driven)]),
            'loss': ohm / (kt * kt), 'house_w': house_w}


def compiled():
    """`step` compiled on the robot's arrays (`tools.cores.bodied`), its `vadr` and `dt` constants: a world's
    own."""
    from tools.cores import bodied
    return bodied.on_args(step, 'dclink', (0, 1, 2))


def step(link, tau, qvel, vadr, dt):
    """`link` `dt` s on under the robot's drives' torques `tau` at their speeds `qvel[vadr]`."""
    import numpy as np
    speed, v = qvel[vadr], link['v'][()]
    spare = np.sqrt(np.maximum(link['amps'] ** 2 - (tau / link['kt']) ** 2, 0.0))
    sink = (link['ohm'] @ (spare * spare)) / v
    load = (tau @ speed + link['loss'] @ (tau * tau) + link['house_w']) / v
    held = LINK_F / dt
    linear = _settled(held + 1.0 / PACK_OHM, held * v + drives.PACK_V / PACK_OHM - load, sink)
    limited = _settled(held, held * v - CHARGE_A - load, sink)
    np.maximum(linear, limited, out=link['v'])
    np.multiply(spare, np.clip((link['v'] - ONSET_V) / (CLAMP_V - ONSET_V), 0.0, 1.0), out=link['id'])
    bleed = link['ohm'] @ (link['id'] * link['id'])
    np.maximum(link['peak'], link['v'], out=link['peak'])
    link['bled'] += bleed * dt


def _settled(a, r, sink):
    """The link's volts a step on along one of its packs' branches: `a v + sink c(v)^2 = r`, `a` its A/V a step,
    `r` its A held with no bleed, `sink` the bleed's A at its clamp, c its share of the clamp past its onset."""
    import numpy as np
    band = a * (CLAMP_V - ONSET_V)
    past = np.maximum(r - a * ONSET_V, 0.0)
    share = np.minimum(2.0 * past / (band + np.sqrt(band * band + 4.0 * sink * past)), 1.0)
    return (r - sink * share * share) / a


def stepped(world, dt):
    """`world`'s link `dt` s on under the robot's drives' torques and speeds (`world.linked`, `compiled`); the
    robot's boards' current loops on their buses driven from it (their back-EMF's headroom, `buses`)."""
    world.linked(world.link, world.motor, world.data.qvel, world.vadr, dt)
    if world.buses is not None:
        world.block.volts[0] = world.link['v'] / math.sqrt(3.0)
