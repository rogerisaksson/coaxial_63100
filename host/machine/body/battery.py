"""The robot's pack as its cells are: its rest volts by its charge, its bus under its drives' draw.

    cells = battery.pack(0.95)                  # a pack with 0.95 of its charge left, at rest
    volts = battery.drawn(cells, watts, dt)     # its bus `dt` s on with `watts` taken at it, braked into negative
    battery.OHM, battery.CHARGE_A, battery.WH   # its cells' resistance, the most it is charged with, what it holds

A cell's rest volts follow the charge left in it along its maker's curve (`library/cells.toml`, the `[pack]`'s
`cell`), and what goes through its resistance drops the bus or lifts it: taken, the bus sags; braked into, it
rises over its rest by the amps' ohms alone - a pack this size takes what the robot's drives give back as a large
capacitor would, and the robot stops and goes, no mass kept in motion. The robot's packs side by side are one of
their strings together. A build whose pack names no cell has no curve: `rest_volts` refuses it by name.
"""
import math

from machine.body import mechatronics
from machine.errors import MachineError

_PACK = mechatronics.robot()['pack']
#: The robot's packs: SERIES cells a string, STRINGS strings side by side; their resistance, ohm, and their BMS's
#: most charge, A (`dclink`); their charge, A h; a cell's rest volts by the share of its charge left, empty first.
SERIES, STRINGS = int(_PACK['series']), int(_PACK['parallel']) * len(_PACK['mounts'])
OHM = _PACK['series'] * _PACK['cell_ohm'] / _PACK['parallel'] / len(_PACK['mounts'])
CHARGE_A = _PACK['cell_charge_a'] * _PACK['parallel'] * len(_PACK['mounts'])
AH = float(_PACK.get('cell_ah', 0.0)) * STRINGS
CURVE = tuple((float(left), float(volts)) for left, volts in _PACK.get('cell_v', ()))
#: What the packs hold full, W h: their charge under their cells' rest curve.
WH = SERIES * AH * sum(0.5 * (low + high) * (b - a) for (a, low), (b, high) in zip(CURVE, CURVE[1:]))


def rest_volts(left):
    """The packs' volts at rest with `left` of their charge in them: their cells' curve, held at its ends."""
    if not CURVE:
        raise MachineError('%s: its pack names no cell, so no rest curve (library/cells.toml)' % mechatronics.ROBOT)
    left = max(CURVE[0][0], min(CURVE[-1][0], left))
    for (a, low), (b, high) in zip(CURVE, CURVE[1:]):
        if left <= b:
            return SERIES * (low + (high - low) * (left - a) / (b - a))
    return SERIES * CURVE[-1][1]


def pack(left=1.0):
    """Packs with `left` of their charge in them, at rest: {left, volts, amps given - taken back negative -, watts}."""
    return {'left': left, 'volts': rest_volts(left), 'amps': 0.0, 'watts': 0.0}


def loaded(volts, watts):
    """The bus with `watts` taken at it, V - braked into where negative -: the rest `volts` less the amps' ohms."""
    return 0.5 * (volts + math.sqrt(max(0.0, volts * volts - 4.0 * OHM * watts)))


def drawn(cells, watts, dt):
    """The packs `cells` `dt` s on with `watts` taken at their bus: its volts (`loaded`), their charge less what
    their amps took - more where they were braked into."""
    rest = rest_volts(cells['left'])
    bus = loaded(rest, watts)
    amps = (rest - bus) / OHM
    cells.update(left=max(0.0, min(1.0, cells['left'] - amps * dt / (3600.0 * AH))), volts=bus, amps=amps, watts=watts)
    return bus
