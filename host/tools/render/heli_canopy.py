"""The 700 class helicopter's canopy: one skin from nose to boom, cut open and painted along lines.

    faces, inks = skin()                    # (n, 3, 3) m, the outside's, and each one's ink
    split(faces, value)                     # faces cut where `value` is nought: (the pieces, whether each is over it)
    room(at), off(at), covered(at)          # how far points are within the skin, how far from it, which of them it goes past
    pieces()                                # its three prints' skins and which way each stands; `hangs` and `edges` tell how they lean

The form's sections (`form.CANOPY`) are laid through by a cubic that keeps to them (`_through`), each a superellipse; the skin is a
grid of them, cut where the belly's line, the collar about the mast and the paint's lines cross it - an edge a line, whatever the
grid. CAD weighs the shell by the skin's area; the page draws the same faces.
"""
import functools
import math

from machine.aircraft.heli700 import form

#: The grid: sections along, corners round.
ALONG, ROUND = 72, 56
#: The paint: white, petrol from the belly swept up aft, orange between, the glass over the nose.
WHITE, PETROL, ORANGE, GLASS = (232, 236, 238), (14, 84, 104), (240, 116, 28), (22, 30, 40)
#: The orange line: half its width, m; the glass's edge off it, and how much further off for each metre ahead of GLASS_FROM.
LINE, EDGE, GLASS_FROM, WIDENS = 0.0028, 0.0085, 0.100, 0.08
#: How the sections lie closer at the nose, the share of their way that goes by its square; how much shorter an inner skin's nose is, its own offsets:
#: its end is a roof within the nose's print, no broader than one bridges.
NOSEWARD, SHORTER = 0.35, 4.0
#: How many times finer a grid `off` looks for the skin on.
FINER = 4
#: What an edge that only goes along its face is, a share of the face; how far over the bed an edge is off it, m; the least face told, m2.
ALONGSIDE, OFF_BED, LEAST = 0.02, 1e-4, 1e-12


def _through(at, table):
    """The rows of `table` (its first column falling) at `at`, by a cubic through them whose slopes are their neighbours'."""
    import numpy as np
    rows = np.array(table, float)[::-1]
    x, y = rows[:, 0], rows[:, 1:]
    slope = np.gradient(y, x, axis=0)
    k = np.clip(np.searchsorted(x, at) - 1, 0, len(x) - 2)
    h = (x[k + 1] - x[k])[:, None]
    t = ((at - x[k]) / h[:, 0])[:, None]
    return (y[k] * (2.0 * t ** 3 - 3.0 * t ** 2 + 1.0) + h * slope[k] * (t ** 3 - 2.0 * t ** 2 + t)
            + y[k + 1] * (3.0 * t ** 2 - 2.0 * t ** 3) + h * slope[k + 1] * (t ** 3 - t ** 2))


def split(faces, value):
    """(the `faces` cut where `value` - of corners (k, 3) - is nought, whether each piece lies over it)."""
    import numpy as np
    v = value(faces.reshape(-1, 3)).reshape(-1, 3)
    over = v > 0.0
    count = over.sum(axis=1)
    whole = (count == 0) | (count == 3)
    out, side = [faces[whole]], [count[whole] == 3]
    for lone in (1, 2):                                          # one corner over, or one under: it is brought first
        mine = count == lone
        f, w, o = faces[mine], v[mine], over[mine] if lone == 1 else ~over[mine]
        first = np.argmax(o, axis=1)[:, None]
        turn = (first + np.arange(3)) % 3
        f, w = np.take_along_axis(f, turn[..., None], axis=1), np.take_along_axis(w, turn, axis=1)
        a, b, c = f.transpose(1, 0, 2)
        ab, ac = (a + (p - a) * (w[:, 0] / (w[:, 0] - q))[:, None] for p, q in ((b, w[:, 1]), (c, w[:, 2])))
        out += [np.stack([a, ab, ac], 1), np.stack([ab, b, c], 1), np.stack([ab, c, ac], 1)]
        side += [np.full(len(f), lone == 1)] + [np.full(len(f), lone == 2)] * 2
    return np.concatenate(out), np.concatenate(side)


def section(z, within=0.0, around=ROUND):
    """(..., around, 3) m: the canopy's section at each of `z`, m, `within` m inside its skin."""
    import numpy as np
    z = np.asarray(z, float)
    low, high, half = _through(np.clip(z.ravel(), form.CANOPY[-1].z, form.CANOPY[0].z), form.CANOPY).T
    a = np.arange(around) * (math.tau / around)
    c, s = (np.sign(v) * np.abs(v) ** (2.0 / form.SQUARE) for v in (np.cos(a), np.sin(a)))
    out = np.stack([(half - within)[:, None] * c, 0.5 * (low + high)[:, None] + (0.5 * (high - low) - within)[:, None] * s,
                    np.broadcast_to(z.reshape(-1, 1), (z.size, around))], 2)
    return out.reshape(*z.shape, around, 3)


def sections(along=ALONG, around=ROUND, within=0.0):
    """(along, around, 3) m: the canopy's sections nose to back, closer at the nose, where it turns; `within` m inside its skin."""
    import numpy as np
    back, nose = form.CANOPY[-1].z, form.CANOPY[0].z - SHORTER * within
    u = np.linspace(0.0, 1.0, along)
    return section(nose - (nose - back) * (NOSEWARD * u ** 2 + (1.0 - NOSEWARD) * u), within, around)


def _grid(along, around):
    """(n, 3, 3) m: the sections' skin whole, its faces' outside out."""
    import numpy as np
    p = sections(along, around)
    z, low, high = p[:, 0, 2], p[..., 1].min(axis=1), p[..., 1].max(axis=1)
    q = np.roll(p, -1, axis=1)
    faces = np.concatenate([np.stack([p[:-1], p[1:], q[:-1]], 2).reshape(-1, 3, 3), np.stack([q[:-1], p[1:], q[1:]], 2).reshape(-1, 3, 3)])
    n = np.cross(faces[:, 1] - faces[:, 0], faces[:, 2] - faces[:, 0])
    out = faces.mean(axis=1) - np.stack([np.zeros(len(faces)), np.interp(faces[:, :, 2].mean(axis=1), z[::-1], 0.5 * (low + high)[::-1]), faces[:, :, 2].mean(axis=1)], 1)
    back = (n * out).sum(axis=1) < 0.0
    faces[back] = faces[back][:, ::-1]
    return faces[np.linalg.norm(n, axis=1) > LEAST]


def room(at):
    """How far each of the points `at` (n, 3) m is within the skin, m, as its section has it: under nought it is out."""
    import numpy as np
    low, high, half = _through(np.clip(at[:, 2], form.CANOPY[-1].z, form.CANOPY[0].z), form.CANOPY).T
    x, y = at[:, 0], at[:, 1] - 0.5 * (low + high)
    r = (np.abs(x / half) ** form.SQUARE + np.abs(y / (0.5 * (high - low))) ** form.SQUARE) ** (1.0 / form.SQUARE)
    return np.hypot(x, y) * (1.0 / np.maximum(r, 1e-9) - 1.0)


@functools.lru_cache(maxsize=1)
def _corners():
    """The skin's corners on a fine grid, each once, sorted to be asked for the nearest."""
    import numpy as np
    from scipy.spatial import KDTree
    return KDTree(np.unique(skin(FINER * ALONG, FINER * ROUND)[0].reshape(-1, 3), axis=0))


def off(at):
    """How far each of the points `at` (n, 3) m is from the canopy's skin, m: the nearest corner of a fine grid of it."""
    return _corners().query(at)[0]


def covered(at):
    """Which of the points `at` the canopy goes past: between its ends, over its belly's line, out of its collar."""
    return (at[:, 2] < form.CANOPY[0].z) & (at[:, 2] > form.CANOPY[-1].z) & (_belly(at) > 0.0) & (_collar(at) > 0.0)


def _belly(at):
    """Over the belly's line, or out of the arch its opening closes in ahead."""
    import numpy as np
    line, (point, slope) = np.array(form.BELLY)[::-1], form.ARCH
    return np.maximum(at[:, 1] - np.interp(at[:, 2], line[:, 0], line[:, 1]), np.abs(at[:, 0]) - slope * (point - at[:, 2]))


def pieces():
    """[(a piece's name, its faces (n, 3, 3) m, which way it is printed: up)]: the nose stood on its cut, the middle on the same plane head
    down, the tail on its end - so the opening about the mast is a notch in the top of two prints, no arch in one."""
    import numpy as np
    faces, nose = split(skin()[0], lambda at: at[:, 2] - form.CUT_AHEAD)
    rest, middle = split(faces[~nose], lambda at: at[:, 2] - form.CUT_MAST)
    return [('nose', faces[nose], np.array((0.0, 0.0, 1.0))), ('middle', rest[middle], np.array((0.0, 0.0, -1.0))),
            ('tail', rest[~middle], np.array((0.0, 0.0, 1.0)))]


def hangs(faces, up):
    """How far off upright each of the `faces` leans, deg, printed with `up` up: a shell hangs over on its one side whichever way."""
    import numpy as np
    n = np.cross(faces[:, 1] - faces[:, 0], faces[:, 2] - faces[:, 0])
    return np.degrees(np.arcsin(np.clip(np.abs(n @ up) / np.linalg.norm(n, axis=1), 0.0, 1.0)))


def edges(faces, up):
    """[(how far off upright an open edge leans, deg, where its middle is (3,) m)] of those a piece's skin begins at over the bed: a layer's
    first line there has the last one's under it no further off than this."""
    import numpy as np
    key = np.round(1e6 * faces.reshape(-1, 3)).astype(np.int64)
    corners, index = np.unique(key, axis=0, return_inverse=True)
    index = index.reshape(-1, 3)
    pairs = np.concatenate([index[:, [0, 1]], index[:, [1, 2]], index[:, [2, 0]]])
    apex = np.concatenate([index[:, 2], index[:, 0], index[:, 1]])
    _same, first, count = np.unique(np.sort(pairs, axis=1), axis=0, return_index=True, return_counts=True)
    open_, at = first[count == 1], 1e-6 * corners
    a, b, c = at[pairs[open_, 0]], at[pairs[open_, 1]], at[apex[open_]]
    way, middle = b - a, 0.5 * (a + b)
    way = way / np.maximum(np.linalg.norm(way, axis=1), 1e-12)[:, None]
    into = (c - a) - ((c - a) * way).sum(axis=1)[:, None] * way                        # into its face, square to it
    begins = (into @ up > ALONGSIDE * np.linalg.norm(into, axis=1)) & (middle @ up > (at @ up).min() + OFF_BED)     # its face goes up from it, off the bed
    lean = np.degrees(np.arccos(np.clip(np.abs(way @ up), 0.0, 1.0)))
    return lean[begins], middle[begins]


def _collar(at):
    """Out of the opening about the mast."""
    import numpy as np
    r, y = form.COLLAR
    return np.maximum(np.hypot(at[:, 0], at[:, 2]) - r, y - at[:, 1])


def stripe(z):
    """The height of the orange line at `z`, m: low along the nose, up over the boom's root."""
    import numpy as np
    return _through(np.clip(z, form.STRIPE[-1][0], form.STRIPE[0][0]), form.STRIPE)[:, 0]


def _glass(at):
    """Within the glass: between a raked back edge, the line's and the nose's."""
    import numpy as np
    y, z = at[:, 1], at[:, 2]
    back, ahead = (z - z0 - leans * (y - y0) for z0, y0, leans in (form.GLASS_BACK, form.GLASS_AHEAD))
    return np.minimum.reduce([back, y - stripe(z) - EDGE - WIDENS * np.maximum(z - GLASS_FROM, 0.0), -ahead])


def skin(along=ALONG, around=ROUND):
    """((n, 3, 3) m: the canopy's outside's faces, (n, 3) their inks) on a grid of `along` sections, `around` corners each."""
    import numpy as np
    faces = _grid(along, around)
    for value in (_belly, _collar):
        faces, over = split(faces, value)
        faces = faces[over]
    faces, white = split(faces, lambda at: at[:, 1] - stripe(at[:, 2]) - LINE)
    inks = np.where(white[:, None], np.array(WHITE), np.array(ORANGE))
    top, rest = faces[white], faces[~white]
    rest, line = split(rest, lambda at: at[:, 1] - stripe(at[:, 2]) + LINE)
    top, glass = split(top, _glass)
    faces = np.concatenate([top, rest])
    inks = np.concatenate([np.where(glass[:, None], np.array(GLASS), np.array(WHITE)), np.where(line[:, None], np.array(ORANGE), np.array(PETROL))])
    told = np.linalg.norm(np.cross(faces[:, 1] - faces[:, 0], faces[:, 2] - faces[:, 0]), axis=1) > LEAST
    return faces[told], inks[told]
