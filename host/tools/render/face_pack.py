"""A print's pieces packed onto plates, the free room told as its greatest rectangles (MaxRects).

    plates = face_pack.pack_plates_maxrects(items, printer)      # [[(name, triangles, x, z, across, deep, tall, turned, its own across)]]

A piece takes the rectangle whose shorter side it leaves the least of, as it lies or turned a quarter, on the first plate
that has room; the biggest pieces are laid first.
"""
from typing import Any


def _apart(free, used):
    """Whether the rectangles `free` and `used` (x, y, wide, deep) share no room."""
    (fx, fy, fw, fh), (ux, uy, uw, uh) = free, used
    return ux >= fx + fw - 1e-9 or ux + uw <= fx + 1e-9 or uy >= fy + fh - 1e-9 or uy + uh <= fy + 1e-9


def _left(free, used):
    """What `used` leaves of `free`: the greatest rectangle on each side of it that has any."""
    (fx, fy, fw, fh), (ux, uy, uw, uh) = free, used
    sides = ((ux > fx + 1e-7, (fx, fy, ux - fx, fh)), (ux + uw < fx + fw - 1e-7, (ux + uw, fy, fx + fw - ux - uw, fh)),
             (uy > fy + 1e-7, (fx, fy, fw, uy - fy)), (uy + uh < fy + fh - 1e-7, (fx, uy + uh, fw, fy + fh - uy - uh)))
    return [room for there, room in sides if there]


def _within(one, other):
    """Whether the rectangle `one` lies within `other`."""
    return (one[0] >= other[0] - 1e-9 and one[1] >= other[1] - 1e-9
            and one[0] + one[2] <= other[0] + other[2] + 1e-9 and one[1] + one[3] <= other[1] + other[3] + 1e-9)


def split_free_rects(free_rects, used):
    """The greatest rectangles `used` leaves of `free_rects`, none within another."""
    rooms = [room for free in free_rects for room in ([free] if _apart(free, used) else _left(free, used))]
    keep = [r for r in rooms if r[2] > 1e-6 and r[3] > 1e-6]
    return [r for i, r in enumerate(keep) if not any(i != j and _within(r, o) for j, o in enumerate(keep))]


def _fits(frees, across, deep):
    """(plate, room, across, deep, turned) of every room of the plates' `frees` that holds a piece, as it lies or turned."""
    return [(p_i, room, a, d, turned) for p_i, rooms in enumerate(frees) for room in rooms
            for a, d, turned in ((across, deep, False), (deep, across, True)) if a <= room[2] + 1e-9 and d <= room[3] + 1e-9]


def _snug(fit):
    """What a fit is chosen by: the first plate, the shorter side it leaves, the longer, the room's y and x."""
    p_i, (fx, fy, fw, fh), a, d, _turned = fit
    return p_i, min(fw - a, fh - d), max(fw - a, fh - d), fy, fx


def _snug_fresh(fit):
    """What a fit on an empty plate is chosen by: the shorter side it leaves, the room's y and x."""
    _p_i, short, _long, fy, fx = _snug(fit)
    return short, fy, fx


def pack_plates_maxrects(items, printer):
    """`items` [(name, its triangles as it stands, m, (across, deep, tall) m)] laid on as many of `printer`'s plates as they
    take, off the corner no plate may use; a piece no plate holds is laid at a new one's margin, past its bed."""
    bx, by, _bz = (1e-3 * float(v) for v in printer['bed_mm'])
    ex, ey = (1e-3 * float(v) for v in printer['exclude_mm'])
    gap, mar = 1e-3 * float(printer['gap_mm']), 1e-3 * float(printer['margin_mm'])
    fresh = [(mar, mar, max(0.0, bx - 2.0 * mar), max(0.0, by - 2.0 * mar))]
    if ex > 1e-6 and ey > 1e-6:
        fresh = split_free_rects(fresh, (0.0, 0.0, ex + gap, ey + gap))
    plates: list[list[Any]] = []
    frees: list[list[tuple[float, float, float, float]]] = []
    for name, tris, (ac, dp, tl) in sorted(items, key=lambda it: (-it[2][0] * it[2][1], -max(it[2][0], it[2][1]))):
        fit = min(_fits(frees, ac, dp), key=_snug, default=None)
        if fit is None:
            alone = (0, (mar, mar, 0.0, 0.0), ac, dp, False)
            _p_i, room, a, d, turned = min(_fits([fresh], ac, dp), key=_snug_fresh, default=alone)
            fit = (len(plates), room, a, d, turned)
            plates.append([])
            frees.append(fresh)
        p_i, (x, z, *_room), a, d, turned = fit
        plates[p_i].append((name, tris, x, z, a, d, tl, turned, ac))
        frees[p_i] = split_free_rects(frees[p_i], (x, z, a + gap, d + gap))
    return plates
