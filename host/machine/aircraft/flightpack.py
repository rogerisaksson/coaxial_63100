"""A craft's flight pack: its cells' volts by the charge left, its bus under what its drives take.

    cells = flightpack.pack()                     # a fresh pack, the crafts' shared one
    cells = flightpack.pack(flightpack.carried('helicopter'))       # the craft's own
    volts = flightpack.drawn(cells, watts, dt)    # its bus under what they take
"""
import math
from typing import NamedTuple

from machine.aircraft import compile as aircraft_compile

_PACK = aircraft_compile.part('pack')

#: The pack: PACK_CELLS in series, a cell's open volts by the share of its charge left - a LiPo's
#: curve, 63 V full -, its charge, A h - a racer's, a few flights -, and its and its leads'
#: resistance, ohm, the bus drooping that much a link amp: assumptions with a name each. Spent
#: at RESERVE of its charge. At 0.12 ohm the four's 8 kW at their clamps took the bus to half.
PACK_CELLS, PACK_AH, PACK_OHM, RESERVE = _PACK['cells'], _PACK['ah'], _PACK['ohm'], _PACK['reserve']
CELL_V = _PACK['cell_v']


class Pack(NamedTuple):

    """A pack: its cells in series, its charge, A h, its and its leads' resistance, ohm."""

    cells: int
    ah: float
    ohm: float


#: The packs of the crafts that carry their own (`crafts.toml`).
OWN = {name: Pack(**row) for name, row in _PACK['own'].items()}


def carried(craft):
    """The pack the `craft` of that name carries: its own, or the crafts' shared one."""
    return OWN.get(craft) or Pack(PACK_CELLS, PACK_AH, PACK_OHM)


def open_volts(left, of=None):
    """The volts unloaded of a pack `of` its craft's, the shared one's where none is told, with `left` of its charge in it."""
    left, cells = max(0.0, min(1.0, left)), of.cells if of else PACK_CELLS
    for (a, low), (b, high) in zip(CELL_V, CELL_V[1:]):
        if left <= b:
            return cells * (low + (high - low) * (left - a) / (b - a))
    return cells * CELL_V[-1][1]


def pack(of=None):
    """A fresh pack `of` its craft's: the share of its charge left, its bus's volts, the amps and watts it gave
    last."""
    return {'left': 1.0, 'volts': open_volts(1.0, of), 'amps': 0.0, 'watts': 0.0, 'of': of}


def sagged(volts, watts, of=None):
    """The pack's bus with `watts` taken at it, V: its open `volts` less its resistance a link amp."""
    return 0.5 * (volts + math.sqrt(max(0.0, volts * volts - 4.0 * (of.ohm if of else PACK_OHM) * watts)))


def drawn(cells, watts, dt):
    """The pack `cells` `dt` s on with `watts` taken at its bus - given, braked into: the bus's
    volts (`sagged`), its charge less what its link's amps took."""
    of = cells.get('of') or Pack(PACK_CELLS, PACK_AH, PACK_OHM)
    volts = open_volts(cells['left'], of)
    bus = sagged(volts, watts, of)
    amps = (volts - bus) / of.ohm
    cells.update(left=max(0.0, min(1.0, cells['left'] - amps * dt / (3600.0 * of.ah))),
                 volts=bus, amps=amps, watts=watts)
    return bus
