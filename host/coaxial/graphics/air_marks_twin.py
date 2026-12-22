"""The air's marks in NumPy alone, matching `raster_air.c` dot for dot: run where no C is built."""
from coaxial.graphics import scenery

#: The inks' planes, the style bits over a kind's plane, and the places of a frame's `air` (`raster_air.c`'s).
PLANES, PLANE, DASHED, DOTTED, BOLD = 4, 3, 4, 8, 16
ABOUT, REACH, WAY, STEP, WIND, LEAN, GONE, BLOWS, CLOCK = 0, 3, 4, 7, 8, 11, 14, 17, 18


def boxed_twin(law, air, sown, gone):
    """(n, 3): the `sown` points in the box about the frame's centre, gone `gone` with the air (`rs_air_boxed`)."""
    from coaxial.model.blocks import numpy as np
    across, up = law[0] * air[REACH], law[1] * air[REACH]
    span = np.array((across, up, across))
    low = np.array((air[ABOUT] - 0.5 * across, max(law[2], air[ABOUT + 1] - 0.5 * up), air[ABOUT + 2] - 0.5 * across))
    v = (sown * span + np.asarray(gone, float)) - low
    return low + (v - np.floor(v / span) * span)


def lines_twin(law, air, sown, kinds6):
    """(ends, kinds): the speed's lines of the `sown` points, a head and a tail segment each (`rs_air_lines`)."""
    from coaxial.model.blocks import numpy as np
    way, about = np.array(air[WAY:WAY + 3]), np.array(air[ABOUT:ABOUT + 3])
    at = boxed_twin(law, air, sown, (0.0, 0.0, 0.0))
    layer = np.arange(len(at)) % 3
    long_ = ((air[STEP] * law[3]) * air[REACH] * np.array(law[6:9])[layer])[:, None]
    off = at - about
    along = ((off[:, 0] * way[0] + off[:, 1] * way[1]) + off[:, 2] * way[2])[:, None]
    beside = off - along * way
    clear = (beside[:, 0] * beside[:, 0] + beside[:, 1] * beside[:, 1]) + beside[:, 2] * beside[:, 2] >= (law[4] * air[REACH]) ** 2
    mid = at + way * (law[5] * long_)
    ends = np.stack([at, mid, mid, at + way * long_], axis=1)[clear].reshape(-1, 3)
    return ends, np.array(kinds6, int).reshape(3, 2)[layer[clear]].reshape(-1)


def gusts_twin(law, air, sown, packet, kind):
    """(ends, kinds): the gusts' packets of the `sown` points, each `packet`'s segments (`rs_air_gusts`)."""
    from coaxial.model.blocks import numpy as np
    turn = air[CLOCK] / law[10] + sown[:, 1]
    life = (turn - np.floor(turn)) / law[11]
    eased = lambda u: (lambda c: (c * c) * (3.0 - 2.0 * c))(np.minimum(np.maximum(u, 0.0), 1.0))
    swell = (eased(life / law[12]) * eased((1.0 - life) / law[13])) * (life < 1.0)
    seen = swell > law[14]
    at = boxed_twin(law, air, sown, air[GONE:GONE + 3])[seen]
    long_ = (((air[BLOWS] * law[9]) * air[REACH]) * swell[seen])[:, None, None]
    laid = packet[None, :, 0:1] * np.array(air[WIND:WIND + 3]) + packet[None, :, 1:2] * np.array(air[LEAN:LEAN + 3])
    ends = (at[:, None, :] + long_ * laid).reshape(-1, 3)
    return ends, np.full(len(ends) // 2, kind)


def stamped_twin(ends, kinds, view, dash):
    """(planes, dots): the segments `ends` of `kinds` stepped as `scenery.strokes_twin` and stamped (`rs_air_stamp`)."""
    from coaxial.model.blocks import numpy as np
    m, cam, centre, _near_m = view
    high, wide = int(cam['height']), int(cam['width'])
    planes = np.zeros((PLANES, high, wide), np.bool_)
    if not len(ends):
        return planes, (0,) * PLANES
    ys, xs, _w, which = scenery.strokes_twin(ends, m, cam, centre)
    kind = np.asarray(kinds)[which]
    plane, both = kind & PLANE, xs + ys
    on = ~((((kind & DASHED) != 0) & ((both // dash) % 2 == 1)) | (((kind & DOTTED) != 0) & (both % 2 == 1)))
    bold = on & ((kind & BOLD) != 0)
    planes[plane[on], ys[on], xs[on]] = True
    planes[plane[bold], ys[bold], np.minimum(xs[bold] + 1, wide - 1)] = True
    planes[plane[bold], np.minimum(ys[bold] + 1, high - 1), xs[bold]] = True
    return planes, tuple(int(c) for c in np.bincount(plane[on], minlength=PLANES))


def marks_twin(law, air, tables, counts, view, dash):
    """(planes, dots): `tools.cores.raster_air.marks` in NumPy alone."""
    from coaxial.model.blocks import numpy as np
    (sown, packet, kinds6, kind), (nlines, ngusts, _nchords) = tables, counts
    lines, gusts = lines_twin(law, air, sown[:nlines], kinds6), gusts_twin(law, air, sown[len(sown) - ngusts:], packet, kind)
    return stamped_twin(np.concatenate([lines[0], gusts[0]]), np.concatenate([lines[1], gusts[1]]), view, dash)
