"""The 700 class helicopter's canopy: one skin from its nose's ball to its boom, parted along lines.

    faces, inks = skin()                    # (n, 3, 3) m, the outside's, and each one's ink
    split(faces, value)                     # faces cut where `value` is nought: (the pieces, whether each is over it)
    room(at), off(at), covered(at)          # how far points are within the skin, how far from it, which of them it goes past
    ahead(at)                               # how far ahead of the plane it parts on they are
    pieces()                                # its two prints' skins and which way each stands; `hangs` and `edges` tell how they lean

The form's sections (`form.CANOPY`) have eight straight sides, and it goes straight from each to the next: every side of it between two of them is flat,
so that what one sees through it is cut of flat panes (`heli_glass`). The skin is a grid of them, cut where the belly's line, the collar about the mast, and the ball's
mouth cross it - an edge a line, whatever the grid.
"""
import functools
import math

from machine.aircraft.heli_form import form

#: The grid: how many steps to each stretch along between two sections, and to each of a section's eight sides.
ALONG, ROUND = 9, 6
SIDES = 8
#: The inks: the hood's and the frame's grey ASA, the mouth's ring's orange PETG, the panes' amber polyetherimide, as they are sold.
HULL, ORANGE, CLEAR = (138, 148, 158), (255, 145, 26), (232, 158, 44)
#: How many times finer a grid `off` looks for the skin on.
FINER = 4
#: What an edge that only goes along its face is, a share of the face; how far over the bed an edge is off it, m; the least face told, m2.
ALONGSIDE, OFF_BED, LEAST = 0.02, 1e-4, 1e-12


def _through(at, table):
    """The rows of `table` (its first column falling) at `at`, straight from one to the next."""
    import numpy as np
    rows = np.array(table, float)[::-1]
    return np.stack([np.interp(at, rows[:, 0], rows[:, k]) for k in range(1, rows.shape[1])], 1)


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


def corners(z, within=0.0):
    """(n, SIDES, 2) m: the corners (x, y) of the canopy's section at each of `z`, m, every side `within` m in from its skin's; from its right side's top round by its
    top."""
    import numpy as np
    low, high, half, cut, under = _through(np.clip(np.ravel(np.asarray(z, float)), form.CANOPY[-1].z, form.CANOPY[0].z), form.CANOPY).T
    slant = within * (2.0 - math.sqrt(2.0))                       # a cut corner's own side in by as much: its cut that much less
    low, high, half, cut, under = low + within, high - within, half - within, cut - slant, under - slant
    right = [(half, high - cut), (half - cut, high)], [(half - under, low), (half, low + under)]
    ring = [*right[0], *((-x, y) for x, y in right[0][::-1]), *((-x, y) for x, y in right[1][::-1]), *right[1]]
    return np.stack([np.stack(p, 1) for p in ring], 1)


def section(z, within=0.0, around=ROUND):
    """(..., SIDES * around, 3) m: the canopy's section at each of `z`, m, `within` m inside its skin, `around` steps to a side."""
    import numpy as np
    z = np.asarray(z, float)
    p = corners(z, within)
    share = (np.arange(around) / around)[None, None, :, None]
    ring = (p[:, :, None] + share * (np.roll(p, -1, axis=1) - p)[:, :, None]).reshape(z.size, SIDES * around, 2)
    out = np.concatenate([ring, np.broadcast_to(z.reshape(-1, 1, 1), (z.size, SIDES * around, 1))], 2)
    return out.reshape(*z.shape, SIDES * around, 3)


def sections(along=ALONG, around=ROUND, within=0.0):
    """(n, SIDES * around, 3) m: the canopy's sections nose to back, `along` steps to a stretch; `within` m inside its skin."""
    import numpy as np
    ends = [row.z for row in form.CANOPY]
    z = np.concatenate([np.linspace(a, b, along, endpoint=False) for a, b in zip(ends, ends[1:])] + [ends[-1:]])
    return section(z, within, around)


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
    """How far each of the points `at` (n, 3) m is within the skin, m, as its section has it, off the nearest of its sides: under nought it is out."""
    import numpy as np
    p = corners(at[:, 2])
    way = np.roll(p, -1, axis=1) - p
    size = np.maximum(np.hypot(way[..., 0], way[..., 1]), LEAST)
    off = at[:, None, :2] - p
    return ((way[..., 0] * off[..., 1] - way[..., 1] * off[..., 0]) / size).min(axis=1)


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
    """Which of the points `at` the canopy goes past: from its mouth to its other end, over its belly's line, out of its collar."""
    return (_mouth(at) > 0.0) & (at[:, 2] > form.CANOPY[-1].z) & (_belly(at) > 0.0) & (_collar(at) > 0.0)


def ahead(at):
    """How far ahead of where the canopy parts the points `at` are, m."""
    return at[:, 2] - form.PART


def _mouth(at):
    """Behind the plane of the canopy's face."""
    return (form.FACE.z + form.RAKED * (form.FACE.y - at[:, 1]) - at[:, 2]) / math.hypot(1.0, form.RAKED)


def _belly(at):
    """Over the belly's line, or out of the arch its opening closes in ahead: out and up the skin by no more than its slope, so its edge hangs over no more
    where the skin turns up."""
    import numpy as np
    line, (point, foot, slope) = np.array(form.BELLY)[::-1], form.ARCH
    return np.maximum(at[:, 1] - np.interp(at[:, 2], line[:, 0], line[:, 1]), np.abs(at[:, 0]) + at[:, 1] - foot - slope * (point - at[:, 2]))


def pieces():
    """[(a piece's name, its faces (n, 3, 3) m, which way it is printed: up)]: the bubble stood on the rim it parts at, that the opening about the mast is
    an arch in, closed to a point; the hood on its other end, its opening a notch in its top."""
    import numpy as np
    faces, nose = split(skin()[0], ahead)
    return [('bubble', faces[nose], np.array((0.0, 0.0, 1.0))), ('hood', faces[~nose], np.array((0.0, 0.0, 1.0)))]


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


def collar():
    """The opening about the mast ahead of where the canopy parts: [(z, half its breadth)] m, there and at its point's blunt end."""
    _r, _foot, rim, slope, blunt = form.COLLAR
    return (form.PART, rim), (form.PART + rim / slope - blunt, slope * blunt)


def _collar(at):
    """Out of the opening about the mast: round, as broad as it all is up to where the canopy parts, two lines ahead of there to its point."""
    import numpy as np
    (near, wide), (far, end) = collar()
    x, z = np.abs(at[:, 0]), at[:, 2]
    slope = (wide - end) / (far - near)
    ahead = np.maximum.reduce([(x - end - slope * (far - z)) / math.hypot(1.0, slope), near - z, z - far])
    return np.maximum(np.minimum.reduce([np.hypot(x, z) - form.COLLAR.r, ahead, np.maximum(-z, z - near)]), form.COLLAR.foot - at[:, 1])


def skin(along=ALONG, around=ROUND):
    """((n, 3, 3) m: the canopy's outside's faces, (n, 3) their inks) on a grid of `along` sections, `around` corners each."""
    import numpy as np
    faces = _grid(along, around)
    for value in (_belly, _collar, _mouth):
        faces, over = split(faces, value)
        faces = faces[over]
    inks = np.broadcast_to(np.array(HULL), (len(faces), 3))
    told = np.linalg.norm(np.cross(faces[:, 1] - faces[:, 0], faces[:, 2] - faces[:, 0]), axis=1) > LEAST
    return faces[told], inks[told]
