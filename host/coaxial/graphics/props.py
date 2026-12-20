"""The robot's world's props drawn as lines over it.

A box each - a sill, a chair, a wall -, a round one a wire cylinder in its box - a stool -, a lace from shoe
to shoe, a bed's mattress a grid sagging where the robot presses it.

    layers = props.lines(props, m, cam, centre, travel, dents, rounds)   # [(dots, ink)] for `lit.braille`
"""
import itertools

from coaxial.graphics import callouts

#: Each prop's ink by its kind.
PROP_INK = {'hole': (255, 96, 128), 'sill': (255, 184, 80), 'slip': (96, 214, 255),
            'rug': (200, 160, 110), 'lace': (230, 90, 230), 'stairs': (220, 225, 235),
            'brick': (205, 92, 70), 'board': (214, 178, 120), 'chair': (220, 165, 80),
            'bed': (130, 160, 230), 'slope': (120, 210, 140), 'ice': (170, 235, 255),
            'snow': (240, 245, 255), 'wall': (180, 180, 195), 'tree': (90, 170, 90),
            'glass': (110, 160, 210), 'wood': (176, 120, 70),
            'door': (205, 150, 90), 'lamp': (110, 100, 80), 'lit': (255, 220, 120),
            'switch': (200, 200, 200), 'timber': (128, 104, 88), 'roof': (236, 240, 248),
            'stone': (168, 162, 150), 'rail': (188, 194, 204)}
#: ... and one's of no kind told there.
OTHER_INK = (200, 200, 200)

_BOX_SIGNS = tuple((float(i), float(j), float(k)) for i in (-1, 1) for j in (-1, 1) for k in (-1, 1))
_BOX_EDGES = tuple((a, b) for a in range(8) for b in range(a + 1, 8) if bin(a ^ b).count('1') == 1)
_BOX_ARR = None
#: A mattress's top drawn GRID lines each way, its give spread SAG_M about each press: a foam's.
GRID, SAG_M = 9, 0.12
#: A round prop's two rims RIM points round, four sides between them; edges clip NEAR_M ahead.
RIM, NEAR_M = 24, 0.2


def _round(pos, half, turn, shift):
    """(corners, edges) of the upright wire cylinder in a box: its rims at its top and bottom, four sides."""
    from coaxial.model.blocks import numpy as np
    a = np.linspace(0.0, 2.0 * np.pi, RIM, endpoint=False)
    rim = np.stack([half[0] * np.cos(a), np.zeros(RIM), half[2] * np.sin(a)], axis=1)
    local = np.vstack([rim - (0.0, half[1], 0.0), rim + (0.0, half[1], 0.0)])
    corners = local @ np.asarray(turn, float).T + np.asarray(pos, float) - shift
    return corners, ([(k, (k + 1) % RIM) for k in range(RIM)] + [(RIM + k, RIM + (k + 1) % RIM) for k in range(RIM)]
                     + [(k, RIM + k) for k in range(0, RIM, RIM // 4)])


def _sagged(pos, half, turn, dents, shift):
    """(corners, edges) of a box whose top is a grid sagging over `dents` [(x, y, z, depth)], its
    sides and bottom as a box's."""
    from coaxial.model.blocks import numpy as np
    rot, centre = np.asarray(turn, float), np.asarray(pos, float)
    u = np.linspace(-1.0, 1.0, GRID)
    local = np.array([(a * half[0], half[1], b * half[2]) for a in u for b in u])
    top = local @ rot.T + centre
    if dents:
        press = np.asarray(dents, float)
        near = np.exp(-((top[:, None, 0] - press[None, :, 0]) ** 2 + (top[:, None, 2] - press[None, :, 2]) ** 2)
                      / (2.0 * SAG_M ** 2))
        top[:, 1] -= (near * press[None, :, 3]).max(axis=1)
    box = (np.asarray(_BOX_SIGNS) * np.asarray(half)) @ rot.T + centre
    corners = np.vstack([top, box]) - shift
    n = GRID * GRID
    edges = ([(i * GRID + j, i * GRID + j + 1) for i in range(GRID) for j in range(GRID - 1)]
             + [(i * GRID + j, (i + 1) * GRID + j) for i in range(GRID - 1) for j in range(GRID)]
             + [(n + a, n + b) for a, b in _BOX_EDGES if _BOX_SIGNS[a][1] < 0.0 or _BOX_SIGNS[b][1] < 0.0])
    return corners, edges


def _clip_project(pa, pb, cam, limit, aspect):
    """Clip 3D view-space segment arrays `(pa, pb)` against `z < limit` and project to screen dots."""
    seen = (pa[:, 2] < limit) | (pb[:, 2] < limit)
    if not seen.any():
        return None
    pa, pb = pa[seen].copy(), pb[seen].copy()
    for p, o in ((pa, pb), (pb, pa)):
        cut = p[:, 2] > limit
        if cut.any():
            t = (limit - p[cut, 2]) / (o[cut, 2] - p[cut, 2])
            p[cut] += (o[cut] - p[cut]) * t[:, None]
    wa = cam['scale'] / (cam['distance'] - pa[:, 2])
    wb = cam['scale'] / (cam['distance'] - pb[:, 2])
    return (seen, cam['cx'] + wa * pa[:, 0], cam['cy'] - wa * aspect * pa[:, 1],
            cam['cx'] + wb * pb[:, 0], cam['cy'] - wb * aspect * pb[:, 1])


def _inked(by_ink, ink, ends):
    """`ends` (x0, y0, x1, y1) with the `ink`'s others in `by_ink`."""
    for into, values in zip(by_ink.setdefault(ink, ([], [], [], [])), ends):
        into.append(values)


def _boxes(by_ink, boxes, seen):
    """`boxes` [(kind, place, half sizes, turn)], their edges in view by ink into `by_ink`: all projected in one go, `seen`
    (the view's matrix, its middle, the floor's shift, the camera, its near limit, its aspect)."""
    global _BOX_ARR
    from coaxial.model.blocks import numpy as np
    if _BOX_ARR is None:
        ea, eb = np.asarray(_BOX_EDGES, int).T
        _BOX_ARR = (np.asarray(_BOX_SIGNS, float), ea, eb)
    signs, box_ea, box_eb = _BOX_ARR
    m3, ctr, shift, cam, limit, aspect = seen
    kinds, places, halves, turns = zip(*boxes)
    local = signs[None, :, :] * np.asarray(halves, float)[:, None, :]
    world = np.einsum('mni,mji->mnj', local, np.asarray(turns, float)) + (np.asarray(places, float) - shift)[:, None, :]
    q = (world - ctr) @ m3.T
    proj = _clip_project(q[:, box_ea, :].reshape(-1, 3), q[:, box_eb, :].reshape(-1, 3), cam, limit, aspect)
    if proj is None:
        return
    within, *ends = proj
    inks = [PROP_INK.get(kind, OTHER_INK) for kind in kinds]
    told = list(dict.fromkeys(inks))
    edge_ink = np.repeat(np.asarray([told.index(ink) for ink in inks], np.int32), len(box_ea))[within]
    for idx, ink in enumerate(told):
        mask = edge_ink == idx
        if mask.any():
            _inked(by_ink, ink, [values[mask] for values in ends])


def _shaped(kind, shape, round_, dents, shift):
    """(corners, edges) of a prop that is no plain box: a lace's line, one `round_`, a bed's sagging over `dents`."""
    from coaxial.model.blocks import numpy as np
    if kind == 'lace':
        return np.array(shape, float) - shift, ((0, 1),)
    pos, half, turn = shape[:3]
    return _round(pos, half, turn, np.asarray(shift)) if round_ else _sagged(pos, half, turn, dents or (), np.asarray(shift))


def lines(props, m, cam, centre, travel, dents=None, rounds=None):
    """[(dots, ink)] of `props` (`shown.props`) seen by `cam`, a bed's top sagging over `dents`, each one
    `rounds` says round a wire cylinder: their edges in view gathered by ink, an ink's drawn in one call
    (`callouts.lines`)."""
    if not props:
        return []
    from coaxial.model.blocks import numpy as np
    by_ink, shift = {}, (travel[0], 0.0, travel[1])
    m3, ctr = np.asarray(m, float).reshape(3, 3), np.asarray(centre, float)
    limit, aspect = cam['distance'] - NEAR_M, cam.get('aspect', 0.5)
    boxes, special = [], []
    for (kind, *shape), round_ in zip(props, itertools.chain(rounds or (), itertools.repeat(False))):
        if kind == 'lace' or round_ or (kind == 'bed' and min(shape[1][0], shape[1][2]) > 0.1):
            special.append((kind, shape, round_))
        else:
            boxes.append((kind, *shape))
    if boxes:
        _boxes(by_ink, boxes, (m3, ctr, shift, cam, limit, aspect))
    for kind, shape, round_ in special:
        corners, edges = _shaped(kind, shape, round_, dents, shift)
        q = (corners - ctr) @ m3.T
        a, b = np.asarray(edges, int).T
        proj = _clip_project(q[a], q[b], cam, limit, aspect)
        if proj is not None:
            _inked(by_ink, PROP_INK.get(kind, OTHER_INK), proj[1:])
    drawn = []
    for ink, ends in by_ink.items():
        dots = np.zeros((cam['height'], cam['width']), bool)
        callouts.lines(dots, *(np.concatenate(values) for values in ends))
        drawn.append((dots, ink))
    return drawn
