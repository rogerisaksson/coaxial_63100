"""A dock at its map's resolution, for `test_docks`.

A seat between two walls: docked as told from a corridor's width on, with a cell's slack a cell narrower, no more.
"""
import numpy as np

#: The seat's middle (x, z), its half sizes and its top's height, m; the robot's place in the corridor before it.
SEAT_AT, SEAT, TOP_M, FROM = (2.0, 2.0), (0.24, 0.025, 0.24), 0.45, (2.0, 0.0)
#: A wall's half thickness and half length, m, and the corridor's half widths tried: half a cell apart.
WALL, WIDTHS = (0.15, 2.5), 15
NARROWEST_M = 0.30


def corridor(half_m):
    """(the seat, [the seat and a wall either side of it, their faces `half_m` m from its middle])."""
    turn = tuple(map(tuple, np.eye(3)))
    seat = ('chair', (SEAT_AT[0], TOP_M - SEAT[1], SEAT_AT[1]), SEAT, turn, 3, 1.0, 0.0)
    walls = [('wall', (SEAT_AT[0] + side * (half_m + WALL[0]), 1.0, SEAT_AT[1]), (WALL[0], 1.0, WALL[1]), turn, 4 + k, 0.0, 0.0)
             for k, side in enumerate((-1.0, 1.0))]
    return seat, [seat] + walls


def test_a_seats_dock_at_its_maps_resolution(report, _c=None):
    """A seat in a corridor: docked as told from a width on; with a cell's slack one cell narrower, no more, and where it
    docks as told the same dock."""
    from machine.eyes import voxels
    from machine.way import dock
    cell, standoff = voxels.CELL_M, dock.standoff('sit_chair')
    widths = [NARROWEST_M + 0.5 * cell * k for k in range(WIDTHS)]
    laid = []
    for half_m in widths:
        seat, things = corridor(half_m)
        laid.append([dock.docked(FROM, things, 0.0, 'sit_chair', seat, standoff, slack=slack) for slack in (0.0, cell)])
    told = [w for w, (a, _b) in zip(widths, laid) if a is not None]
    eased = [w for w, (_a, b) in zip(widths, laid) if b is not None]
    same = all(a['stage'] == b['stage'] and a['hn'] == b['hn'] for a, b in laid if a is not None)
    whole = all(got == widths[len(widths) - len(got):] for got in (told, eased))
    report.check("a seat between two walls: docked as told from a corridor's width on, with a cell's slack a cell "
                 'narrower and no more, the dock as told kept where there is one',
                 bool(told) and whole and same and min(told) > widths[0] + cell
                 and abs(min(eased) - (min(told) - cell)) < 1e-9,
                 (told[:1], eased[:1], round(cell, 3), same))
