#!/usr/bin/env python3
"""The air the heliquad's scoops take in, on its way over the boards and the motors, solved.

    python -X utf8 host/tools/render/heliquad_air.py FL RR --lean 10     # a line a drive: what comes in, along the board and its fins, onto the can
    air = heliquad_air.solved('FL', 10.0)                             # heliquad_air.Solved: the air, what is solid, where the cells lie

A box of the craft round one drive, through its own solids (`tools.render.heliquad_solid`), in a wind at cruise: the scoop's mouth, the shroud over the
heatsink's fins, the motor's can, the way out under the belly. The hull is shut where the box ends in it. The fins, thinner than a cell is wide, are told
by what they do (`ducted.finned`).
"""
import argparse
import collections
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

import numpy as np  # noqa: E402
from typing import Any

from machine.aircraft import heliquad_form as form  # noqa: E402
from tools.dev import background, heavy  # noqa: E402
from tools.render import ducted, ducted_wgsl  # noqa: E402

#: A cell's width; the box: how far out to either side, how high, how far behind the scoop's lip and ahead of it, mm.
CELL, OUT, HIGH, LONG = 1.25, 70.0, (-112.0, 128.0), (-125.0, 38.0)
#: The wind told by, m/s, 40 km/h: cruise; how far the craft leans into it there, deg (`flight`'s own: 3 at rest in it, 10 as it hurries).
WIND_M_S, LEAN_DEG = 11.0, 10.0
#: What stands in the air, by the first of its name; what is told of by itself.
STANDS = ('canopy nose', 'canopy tail', 'tub', 'barrel', 'dome', 'bezel', 'scoop', 'grille', 'pack scoop', 'shroud', 'collar', 'sink', 'board', 'can', 'base', 'stator', 'outer plate', 'clamp',
          'hatch', 'eye plate', 'eye tray', 'eye mask', 'eye pan', 'eye tilt', 'eye dome', 'boot', 'phase boot', 'pack cells', 'boom', 'servo case', 'servo plate', 'panes', 'coils', 'plugs', 'terminals', 'mouth')
#: The widest gap between two fins as cells lie, and the narrowest of what is no fin, in cells: a fin is 1 mm, the gaps 2 mm, a cell 1.25 mm.
GAPS, PLATE = 5, 5
#: What a litre of air a second carries off, W for each degree it is warmed; the least of that a board is to get at cruise, and a motor: twenty watts then warm the air 20 degrees.
CARRIES, LEAST_W_K = 1.2, 1.0
#: What goes down between the board's own bare face and the shroud's lid is the board's air; a motor's, what goes down into its bay past its top, from its board to its
#: bulkhead - its foot takes its windings' heat as its can does -, this far out to either side, mm.
ASIDE = 52.0
#: Where a scoop's mouth is looked at: how far ahead of its lip, half its width, how high over the back it opens and to where, mm.
AHEAD, HALF, OPENS = 9.0, 27.0, (4.0, 22.0)
#: The heights the board's air is told at, shares of its fins: near their top, half way, near their foot. How far past a motor's can its bay's air is told, over it and off
#: its wall to there, mm.
HEIGHTS, PAST, ROUND = (0.85, 0.5, 0.15), 3.0, (0.6, 5.0)
#: A metre a second in km/h.
KM_H = 3.6

Solved = collections.namedtuple('Solved', 'air solid fins can sink at name')


def _grid(name):
    """(the box's corner, its cells' count) round the drive `name`, mm."""
    from tools.render import heliquad_scoops
    lip = heliquad_scoops.INTAKES[name]
    lo, hi = np.array([-OUT, HIGH[0], lip + LONG[0]]), np.array([OUT, HIGH[1], lip + LONG[1]])
    return lo, tuple(np.ceil((hi - lo) / CELL).astype(int).tolist())


def _stood(name, lo, shape):
    """({what is told by itself: its cells}, what is solid) of the craft in the box round `name`."""
    from tools.render import heliquad_solid
    k, solid = [row[0] for row in form.ROTORS].index(name), np.zeros(shape, bool)
    told, hi = {'can%d' % k: np.zeros(shape, bool), 'sink%d' % k: np.zeros(shape, bool)}, lo + CELL * np.array(shape)
    stands = ((row[0], 1e3 * row[3][row[5]]) for row in heliquad_solid.told() if row[0].startswith(STANDS))
    near = ((piece, faces) for piece, faces in stands if ((faces.max(axis=1) >= lo) & (faces.min(axis=1) <= hi)).any(axis=0).all())
    for piece, faces in near:
        cells = ducted.filled(faces, lo, shape, CELL)
        solid |= cells
        told[piece] = told.get(piece, cells) | cells
    return {piece: told['%s%d' % (piece, k)] for piece in ('can', 'sink')}, solid


def _finned(sink):
    """The cells a heatsink's fins stand in, the gaps between them too, off its own cells `sink`: its plate, as deep as it goes, is no fin."""
    from scipy.ndimage import binary_closing, binary_opening
    across = lambda n: np.ones((n, 1, 1), bool)
    plate = binary_opening(sink, across(PLATE)) & (sink.sum(axis=0) > 0.5 * sink.sum(axis=0).max())
    return binary_closing(np.pad(sink, ((GAPS, GAPS), (0, 0), (0, 0))), across(GAPS))[GAPS:-GAPS] & ~plate, plate


def solved(name, lean_deg=LEAN_DEG, steps=ducted.STEPS):
    """The air round the drive `name`, the craft leaning `lean_deg` into the wind; its `air` None where no card answers."""
    from tools.render import board_sink
    lo, shape = _grid(name)
    told, solid = _stood(name, lo, shape)
    fins, plate = _finned(told['sink'])
    solid = solid & ~fins | plate
    at = [lo[k] + (np.arange(n) + 0.5) * CELL for k, n in enumerate(shape)]
    for end in (0, -1):                                  # the hull goes on where the box ends in it
        inner = np.array([form.half_at(at[2][end], y, 1.0) for y in at[1]])
        solid[:, :, end] |= np.abs(at[0])[:, None] < inner
    kinds = ducted.ended(solid)
    kinds[fins & (kinds == ducted_wgsl.AIR)] = ducted_wgsl.FINS
    held = ducted.finned(board_sink.FIN_PITCH - board_sink.FIN_M, 1.0 - board_sink.FIN_M / board_sink.FIN_PITCH, WIND_M_S, 1e-3 * CELL)
    lean = math.radians(lean_deg)
    air = ducted.blown(kinds, (0.0, -math.sin(lean), -math.cos(lean)), steps=steps, fins=(ducted.ACROSS, held, held))
    return Solved(air, solid, fins, told['can'], told['sink'], at, name)


def told(got):
    """{what is told of the air `got`}, a flow as mm2 of the wind: 'mouth' what comes in; 'board' what goes down between the shroud's lid and the board, near the fins' top, half way and
    near their foot; 'fast' how fast between them there, of the wind; 'motor' what goes down into the motor's bay; 'round' how fast it goes along its can."""
    from tools.render import board_sink, heliquad_scoops
    x, y, z = got.at
    lip, face = heliquad_scoops.INTAKES[got.name], CELL * CELL
    at = int(np.searchsorted(z, lip - AHEAD))
    back = form.rib(z[at])[2]
    way_in = ~got.solid[:, :, at] & (np.abs(x)[:, None] < HALF) & (y[None] > back + OPENS[0]) & (y[None] < back + OPENS[1])
    mouth = -face * float((got.air[:, :, at, 2] * way_in).sum())
    row = next(row for row in form.ROTORS if row[0] == got.name)
    rows = np.flatnonzero(got.fins.any(axis=(0, 2)))
    board, fast = [], []
    for share in HEIGHTS:
        k = int(rows[0] + share * (rows[-1] - rows[0]))
        cells = got.fins[:, k] & ~got.solid[:, k]
        near, lid = sorted((form.drive_z(row[2], row[3], form.BOARD_Z), heliquad_scoops.walls(row, y[k])[1]))
        between = ~got.solid[:, k] & (z > near) & (z < lid) & (np.abs(x)[:, None] < form.BOARD_R)
        board.append(-face * float((got.air[:, k, :, 1] * between).sum()))
        fast.append(-float(got.air[:, k, :, 1][cells].mean()) / (1.0 - board_sink.FIN_M / board_sink.FIN_PITCH))
    low, high = sorted(form.drive_z(row[2], row[3], off) for off in (form.BULK[1], form.BOARD_Z))
    bay = slice(*np.searchsorted(z, (low, high)))
    over = int(np.searchsorted(y, form.BOOM_Y + form.CAN_R + PAST))
    motor = -face * float((got.air[:, over, bay, 1] * (~got.solid[:, over, bay] & (np.abs(x)[:, None] < ASIDE))).sum())
    along = np.flatnonzero(got.can.any(axis=(0, 1)))
    along = slice(along[0], along[-1] + 1)
    off = np.hypot(x[:, None], y[None] - form.BOOM_Y)
    near = ((off > form.CAN_R + ROUND[0]) & (off < form.CAN_R + ROUND[1]))[..., None] & ~got.solid[:, :, along]
    return {'mouth': mouth, 'board': board, 'fast': fast, 'motor': motor, 'round': float(np.linalg.norm(got.air[:, :, along], axis=-1)[near].mean())}


def main(argv=None):
    names = [row[0] for row in form.ROTORS]
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('drives', nargs='*', default=names, choices=[*names, []], help='the drives, by their rotors')
    parser.add_argument('--lean', type=float, default=LEAN_DEG, help='how far the craft leans into the wind, deg')
    args = parser.parse_args(argv)
    heavy.turn(ducted.MOST_GB, 'heliquad_air')
    background.held(ducted.MOST_GB)
    least = math.inf
    carried = lambda mm2: 1e-3 * mm2 * WIND_M_S * CARRIES                # litres a second, W a degree
    for name in args.drives:
        got = solved(name, args.lean)
        if got.air is None:
            print('no card answers: not solved')
            return 0
        says: dict[str, Any] = told(got)
        board, motor = carried(says['board'][1]), carried(says['motor'])
        least = min(least, board, motor)
        print('%s: %.1f l/s in at %.0f km/h; along the board %s %% of it, %.1f W/K, between its fins at %s of the wind; past the motor %.0f %%, %.1f W/K' % (
            name, 1e-3 * says['mouth'] * WIND_M_S, KM_H * WIND_M_S, ' '.join('%.0f' % (100.0 * q / says['mouth']) for q in says['board']), board,
            ' '.join('%.2f' % q for q in says['fast']), 100.0 * says['motor'] / says['mouth'], motor), flush=True)
    return 0 if least >= LEAST_W_K else 1


if __name__ == '__main__':
    sys.exit(main())
