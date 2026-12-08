"""The robot's DC link: its packs and boards' capacitance under its drives' power, bled by its boards.

    link = dclink.laid()                       # at the robot's packs' rest volts as charged (REST_V)
    dclink.step(link, tau, qvel, vadr, dt)     # its drives' torques at their speeds a step on: link['v']
    dclink.stepped(world, dt)                  # the world's, its step `compiled`; the robot's boards' buses driven

Each step the robot's drives' electrical power - the work they do, braking negative, their copper, each
board's housekeeping and switching - is drawn from its packs through their resistance, their rest volts their
cells' curve at the charge left in them (`battery`), which goes with their amps; what comes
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

from machine.body import battery, drives, mechatronics
from machine.texts import kernel
from machine.body.figure import JOINTS

_PACK, _INVS = mechatronics.robot()['pack'], mechatronics.library()['inverters']
_SHUNT = kernel.node('shunt-regenerative-bus-overvoltage', 'dc-bus')
#: The robot's packs: their resistance, ohm, their BMS's most charge, A (`battery`); its boards' DC link, F.
PACK_OHM, CHARGE_A = battery.OHM, battery.CHARGE_A
DRIVEN = [j for j in JOINTS if not drives.passive(j)]
LINK_F = _PACK['board_link_f'] * len(DRIVEN)
#: The packs' rest volts by the charge left, as the step sums them: the curve's foot, V, each of its pieces' start,
#: span and slope, V a share (`battery.pieces`), and the share of their charge an amp takes a second - a pack that
#: names no cell one flat piece at its least volts, no charge taken. REST_V their rest volts as charged.
FOOT_V, KNOT, SPAN, SLOPE = battery.pieces() if battery.CURVE else (drives.PACK_V, (0.0,), (1.0,), (0.0,))
PER_AS = 1.0 / (3600.0 * battery.AH) if battery.CURVE else 0.0
REST_V = battery.rest_volts(battery.CHARGED) if battery.CURVE else drives.PACK_V
#: The bleed's clamp, V, the kernel's over its packs' rest volts and no higher than its boards' ceilings; its onset
#: as far from their rest volts to the clamp as the kernel's is from its nominal to its most.
_V_CEIL = min(float(_INVS[drives.STACKS[drives.kind(j)][2]]['volts']) for j in DRIVEN)
_NOMINAL_V, _MOST_V, _BLEED_V = (float(_SHUNT[k]) for k in ('nominal-voltage-v', 'max-voltage-v', 'bleed-threshold-v'))
CLAMP_V = min(_V_CEIL, round(_MOST_V * REST_V / _NOMINAL_V, 4))
ONSET_V = round(REST_V + (_BLEED_V - _NOMINAL_V) / (_MOST_V - _NOMINAL_V) * (CLAMP_V - REST_V), 4)


def laid():
    """The link at rest at the robot's packs' volts as charged: {v, peak, bled (J), id (A, JOINTS order), left (the
    share of their charge in them)}, each written in place - v, peak, bled and left 0-d."""
    import numpy as np
    driven = np.array([not drives.passive(j) for j in JOINTS])
    kt = np.array([drives.kt(j) if d else 1.0 for j, d in zip(JOINTS, driven)])
    ohm = np.array([drives.motors(j) * drives.r_ohm(j) if d else 0.0 for j, d in zip(JOINTS, driven)])
    house_w = math.fsum(float(_INVS[drives.STACKS[drives.kind(j)][2]]['housekeeping_w'])
                        + mechatronics.dry_loss(_INVS[drives.STACKS[drives.kind(j)][2]], REST_V)
                        for j in DRIVEN)
    return {'v': np.array(REST_V, float), 'peak': np.array(REST_V, float), 'bled': np.zeros(()),
            'left': np.array(battery.CHARGED, float), 'knot': np.array(KNOT), 'span': np.array(SPAN), 'slope': np.array(SLOPE),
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
    speed, v, left = qvel[vadr], link['v'][()], link['left'][()]
    rest = FOOT_V + link['slope'] @ np.minimum(np.maximum(left - link['knot'], 0.0), link['span'])
    spare = np.sqrt(np.maximum(link['amps'] ** 2 - (tau / link['kt']) ** 2, 0.0))
    sink = (link['ohm'] @ (spare * spare)) / v
    load = (tau @ speed + link['loss'] @ (tau * tau) + link['house_w']) / v
    held = LINK_F / dt
    linear = _settled(held + 1.0 / PACK_OHM, held * v + rest / PACK_OHM - load, sink)
    limited = _settled(held, held * v - CHARGE_A - load, sink)
    np.maximum(linear, limited, out=link['v'])
    drawn = np.maximum((rest - link['v']) / PACK_OHM, -CHARGE_A)
    np.maximum(np.minimum(left - drawn * (PER_AS * dt), 1.0), 0.0, out=link['left'])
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
