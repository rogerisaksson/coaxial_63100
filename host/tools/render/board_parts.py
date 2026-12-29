"""The coaxial 63100 board's parts by its own pick-and-place list, mm.

    from tools.render import board_parts as parts
    for x, z in parts.PHASES: ...                         # a terminal's middle: x to the right, z ahead, the phases aft
    for x, z, across, along, high in parts.rows(): ...    # every part that stands on it, over the laminate
    for x, z, across, along, high in parts.blocks(3.0): ...            # what its heatsink stands on, 3 mm off its terminals

What the board's solid (`board_solid`) and its heatsink (`board_sink`) stand on. x and z are the list's
(`electronics/Coaxial 63100 Pick-Place.csv`) from the board's middle, its y turned aft; the heights are its model's
(docs/HARDWARE.md).
"""
from machine.body import mechatronics

#: The laminate's radius, its thickness and its bore's radius; a terminal's side and height over the laminate; what the parts and
#: the heatsink's fins reach over it.
RADIUS, LAMINATE, BORE = 500.0 * float(mechatronics.library()['inverters']['coaxial_63100']['disc_m']), 1.6, 5.0
TERMINAL, HIGHEST = (11.5, 7.1), 11.1
#: The middles (x, z) of the phases' three terminals, U, V and W, of the supply's two, + and -, and of the bus's two plugs, in
#: and out.
PHASES, SUPPLY, SERIAL = ((-14.6, -37.3), (0.0, -43.3), (14.6, -37.3)), ((40.5, -2.6), (38.9, 9.6)), ((39.9, 24.9), (33.8, 24.9))
#: The switches: the bridges' six, two a phase, and the hot-swap's two; the shunts beside the phases' terminals; the capacitors,
#: those that lie across and those that lie along: a package's sides and height each.
SWITCHES, PACKAGE = ((-32.3, -17.3), (-25.5, -17.3), (-3.8, -18.7), (2.9, -18.7), (24.3, -17.3), (31.1, -17.3), (14.0, 6.7), (15.3, 0.0)), (5.5, 5.2, 1.0)
SHUNTS, SHUNT = ((-31.5, -31.7), (-23.6, -35.8), (-4.5, -33.5), (4.5, -33.5), (23.6, -35.8), (31.5, -31.7)), (4.6, 6.8, 1.75)
ACROSS = ((-45.1, -2.8), (-45.1, 0.2), (-43.7, 11.7), (-43.7, 14.7), (-37.2, 3.9), (-35.7, 17.5), (-28.9, -8.5), (-24.8, -9.0), (-20.7, -9.1),
          (-17.1, -12.6), (-12.4, -20.8), (-12.4, -17.8), (0.1, -9.8), (4.6, -10.0), (9.1, -10.1), (14.8, -19.7), (14.8, -16.7), (36.4, -25.8),
          (43.2, -17.5), (43.2, -14.5), (45.6, -10.3))
ALONG = ((-19.4, -22.0), (-16.3, -22.0), (-14.9, -9.0), (8.5, -23.6), (10.4, -13.8), (11.6, -23.6), (29.1, -7.6), (32.1, -7.6), (37.1, -21.9),
         (38.7, -12.6), (40.2, -21.9), (41.8, -9.8))
CAPACITORS = tuple((x, z, *sides, 2.7) for at, sides in ((ACROSS, (3.2, 2.5)), (ALONG, (2.5, 3.2))) for x, z in at)
#: The other parts a drawing shows, (x, z, across, along, high): the processor, the sensors and the drivers; the coils; the plugs.
CHIPS = ((-17.0, 10.7, 14.0, 14.0, 1.4), (0.0, 14.2, 5.2, 3.8, 1.2), (0.0, 8.3, 5.0, 6.4, 1.0), (-36.3, -10.8, 3.9, 4.9, 1.75), (-7.5, -12.1, 3.9, 4.9, 1.75),
         (20.3, -10.9, 3.9, 4.9, 1.75), (22.8, 2.1, 3.0, 4.9, 1.1), (-37.6, 11.4, 4.9, 6.0, 1.6), (-38.9, -2.1, 4.9, 6.0, 1.6))
COILS = ((-41.6, 18.9, 5.0, 5.0, 3.5), (-45.9, 4.5, 5.0, 5.0, 3.5), (22.9, 14.7, 10.4, 13.7, 10.8), (30.6, -1.0, 6.6, 8.8, 6.7))
PLUGS = ((-12.5, -2.8, 8.9, 5.1, 6.1), (0.0, 21.4, 8.9, 4.6, 9.3), (37.0, 18.9, 10.0, 6.4, 5.0), (-37.3, 25.4, 2.9, 6.0, 4.25), (-30.9, 25.5, 2.9, 6.0, 4.25),
         *((x, z, 2.9, 4.0, 4.25) for x, z in SERIAL))


def _off(box, post, clear):
    """`box` (x0, x1, z0, z1) cut back to keep `clear` off what stands at `post` (x, z, across, along), on the side where it loses least."""
    (x, z, across, along), (x0, x1, z0, z1) = post, box
    wide, deep = clear + 0.5 * across, clear + 0.5 * along
    cuts = {(x0, x1, max(z0, z + deep), z1): z + deep - z0, (x0, x1, z0, min(z1, z - deep)): z1 - z + deep,
            (max(x0, x + wide), x1, z0, z1): x + wide - x0, (x0, min(x1, x - wide), z0, z1): x1 - x + wide}
    return box if min(cuts.values()) <= 0.0 else min(cuts, key=lambda cut: cuts[cut])


def blocks(clear):
    """What the heatsink stands on, (x, z, across, along, the part's height): a block a half bridge, on its two switches side by side, one
    on each of the hot swap's two and one on each shunt, cut back `clear` off the terminals and the coils beside them."""
    pairs = [(a, b) for a, b in zip(SWITCHES[::2], SWITCHES[1::2]) if a[1] < 0.0]
    out = [(0.5 * (a[0] + b[0]), a[1], abs(b[0] - a[0]) + PACKAGE[0], *PACKAGE[1:]) for a, b in pairs]
    beside = [(x, z, TERMINAL[0], TERMINAL[0]) for x, z in PHASES] + [coil[:4] for coil in COILS]
    for spots, (across, along, high) in (([at for at in SWITCHES if at[1] >= 0.0], PACKAGE), (SHUNTS, SHUNT)):
        for x, z in spots:
            box = (x - 0.5 * across, x + 0.5 * across, z - 0.5 * along, z + 0.5 * along)
            for post in beside:
                box = _off(box, post, clear)
            out.append((0.5 * (box[0] + box[1]), 0.5 * (box[2] + box[3]), box[1] - box[0], box[3] - box[2], high))
    return out


def standing():
    """What stands up past the heatsink's base, (x, z, across, along, high): its terminals, its coils and its plugs."""
    side, high = TERMINAL
    return [(x, z, side, side, high) for x, z in PHASES + SUPPLY] + [*COILS, *PLUGS]


def rows():
    """Every part the lists have, (x, z, across, along, high)."""
    return [(*at, *PACKAGE) for at in SWITCHES] + [(*at, *SHUNT) for at in SHUNTS] + [*CAPACITORS, *CHIPS] + standing()
