"""A print's voxels for the FE: laid on its bed, and which of them the parts round it bear on.

    turn = fe_rooms.bed(way)                                     # 3x3: a piece's bed's frame, up along `way`
    h, corners, room, middles, skin = fe_rooms.filled(tris, turn, cells)
    bears = fe_rooms.bearing(others, turn, h, corners, middles, skin)    # {part: the skin's voxels it bears on}

What `fe_prints` reads a piece on: its faces filled to voxels, its layers up; the parts that stand against its skin; and the drives'
housings its bands grip, mounted in it.
"""
from typing import Any

from tools.render import primitives

#: The least voxel, mm; how near another part's face a voxel's middle bears on it, in voxels.
LEAST_MM, CONTACT = 0.8, 1.0
#: How many cells a voxel's side is parted in to tell how much of it is the piece's.
FINE = 3
#: How many times over the voxels are doubled till a print hangs together on them, and the share of them that may lie loose: a face's own noise.
FINER, WHOLE = 4, 2e-3


def bed(way):
    """3x3: the turn laying a piece on its bed - its rows (across, up, deep), up along `way`."""
    import numpy as np
    up = np.asarray(way, float) / np.linalg.norm(way)
    side = np.cross(up, (1.0, 0.0, 0.0) if abs(up[0]) < primitives.ALONG else (0.0, 1.0, 0.0))
    side /= np.linalg.norm(side)
    return np.array([side, up, np.cross(side, up)])


def axis_of(tris):
    """(middle (3,), axis (3,)) of a drive drawn as a can: its box's middle, the way its spread stands apart - wrong for
    a part that is no plain can (an ankle drive drawn with its board and leads read y, laid along x): the readings it
    serves are ENVELOPE or a peak's, never a change's ground."""
    import numpy as np
    pts = tris.reshape(-1, 3)
    middle = 0.5 * (pts.min(axis=0) + pts.max(axis=0))
    spread, ways = np.linalg.eigh(np.cov((pts - middle).T))
    odd = int(np.argmax([abs(spread[k] - np.mean(np.delete(spread, k))) for k in range(3)]))
    return middle, ways[:, odd]


def housings(others, parts, middles, room, h, knee_frame):
    """{drive part: [across, up, deep] MPa}: each drive the piece grips, its housing mounted in the band's bore
    (`topo.housed`: its wall's stretch) - a clamped housing carries across the piece's bore as the piece put together
    does. A housing's axis lies along the knee's frame's x where the sketch's loads are laid in that frame
    (`knee_frame`: its drives all coaxial with x, measured), else along its spread's (`axis_of`); its radius and its
    length are its drawing's."""
    import numpy as np
    from tools.render import topo
    out = {}
    for part in parts:
        got = others[part]
        middle, axis = axis_of(got)
        if knee_frame:
            axis = np.array((1.0, 0.0, 0.0))
        rel = got.reshape(-1, 3) - middle
        along = rel @ axis
        radius = float(np.linalg.norm(rel - np.outer(along, axis), axis=1).max())
        vox = middles - middle
        on = vox @ axis
        off = np.linalg.norm(vox - on[..., None] * axis, axis=-1)
        out[part] = topo.housed(1e3 * off, 1e3 * radius, (on >= along.min()) & (on <= along.max()), room, 1e3 * h)
    return out


def filled(tris, turn, cells):
    """(a voxel's side m, the box's (low, high) corner, the room [across, up, deep], its voxels' middles, which of it are
    its skin) of a piece's closed faces `tris` on its bed (`turn`), `cells` voxels to its box at the most: a voxel the piece's where half
    its cells are, FINE to its side, inside those faces (`insided.within`). A honeycomb's struts, thinner than a voxel, fall apart that
    were one in the solid: read again on twice the voxels, FINER times at the most, till all but WHOLE of them hang together."""
    import numpy as np
    from scipy import ndimage
    from machine.errors import MachineError
    from tools.render import insided, roomed
    pts = tris.reshape(-1, 3) @ turn.T
    low, high = pts.min(axis=0), pts.max(axis=0)
    for finer in range(FINER + 1):
        h = max(LEAST_MM * 1e-3 / 2.0 ** (finer / 3.0), (float(np.prod(high - low)) / (cells * 2.0 ** finer)) ** (1.0 / 3.0))
        lo, hi = low - 2.0 * h, high + 2.0 * h
        grid = roomed.Grid(lo, hi, h)
        n = grid.shape
        solid = insided.within(tris @ turn.T - lo, h / FINE, tuple(FINE * k for k in n))
        labelled: Any = ndimage.label(solid.reshape(n[0], FINE, n[1], FINE, n[2], FINE).mean(axis=(1, 3, 5)) >= 0.5)
        many = np.bincount(np.asarray(labelled[0]).ravel())[1:]
        if len(many) and many.max() >= (1.0 - WHOLE) * many.sum():
            break
    else:
        raise MachineError('refused: a solid that is one falls in %d parts on voxels of %.2f mm' % (len(many), 1e3 * h))
    room = np.asarray(labelled[0]) == 1 + int(np.argmax(many))
    skin = room & ~np.all([np.roll(room, s, axis=a) for a in range(3) for s in (-1, 1)], axis=0)
    return h, (lo, hi), room, np.stack(grid.centres(), axis=-1), skin


def bearing(others, turn, h, corners, middles, skin):
    """{part: [across, up, deep]}: the skin's voxels each of `others` {part: tris} bears on, CONTACT off at the most: only
    what stands within reach of the piece's box (its `corners`) can."""
    import numpy as np
    from scipy.spatial import KDTree
    from tools.render import knee_mount as km
    bears, reach, (lo, hi) = {}, (CONTACT + 0.5) * h, corners
    for part, got in others.items():
        laid = got @ turn.T
        close = laid[np.all((laid.max(axis=1) >= lo - reach) & (laid.min(axis=1) <= hi + reach), axis=1)]
        if not len(close):
            continue
        near = KDTree(km.points([(t, None) for t in close], 0.5 * h))
        d, _i = near.query(middles[skin], distance_upper_bound=reach)
        mask = np.zeros(skin.shape, bool)
        mask[skin] = np.isfinite(d)
        if mask.any():
            bears[part] = mask
    return bears
