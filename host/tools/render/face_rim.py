"""The faceted plates' soft rims: along a seam each leaves its planes to meet its neighbour.

robot_face_1's plates step at their seams (its brow stands millimetres proud of its outer cheek); held flush there in
their planes' solve, the facets flatten. So the planes are solved on what the pictures show (face_creases), and only a
narrow band along each seam bends, and only down: the plate that stands higher there falls to the lower one's planes,
which keep theirs; a plate beside one that holds still (the tiara) falls to that one where it stands over it. No rim
rises: a plate convex in its planes stays convex to its edge, no lip turned up at the tiara or beside the eye (the
user's reading). Round the eye the cheeks leave their planes too, and roll softly into the socket.
"""
from collections.abc import Callable
import functools

import numpy as np
from scipy.spatial import KDTree

#: A plate is at the meeting height on its seam's line and back on its planes RIM_MM in, in one straight chamfer (a
#: plane carried on from anywhere on it reads the seam flush; eased in an S with a flat lip it read 58 % of the step
#: over); the meeting height runs smooth along the seam, taken over RIM_ALONG_MM (taken point by point the band stood
#: in lumps where a neighbour's crease reaches the seam); the band's inner line is laid in points RIM_STEP_MM apart.
RIM_MM, RIM_ALONG_MM, RIM_STEP_MM = 4.0, 3.0, 2.0
#: Per plate, what it meets: another faceted plate (the higher falls to the lower) or a loop whose plate holds still.
#: The inner cheek's arm does not meet the brow: robot_face_1's stands 3 to 4 mm under it there, the eye socket's rim.
#: Along the nose the inner cheek meets the line a seam's step under the nose's (face_nose.cheek_line).
MEETS = {'brow': ('ocheek', 'TIARA_LOOP'), 'ocheek': ('brow', 'icheek'), 'icheek': ('ocheek', 'NOSE_LOOP')}
#: The plates that meet the eye's opening roll softly into the socket there, no facet and no crease (the user's reading
#: of the 3/4 picture, face_cells.MARKED): each leaves its planes LID_MM off the opening (over the eye, under it: the
#: border marked plain lies 6.7 mm off it above, the stroke drawn round 4.3 mm under) and dips LID_DEEP of that width
#: at the opening, in one parabola, so nothing creases where the roll starts: robot_face_1's outer cheek's edge under
#: the eye lies 1.2 mm under the cheek's planes (face_seen's reading), 0.28 of the width there. Our own pictures read
#: the same way lie 0.5 mm over the planes with no roll and 0.4 mm under with this one; twice as deep they read no
#: deeper (the lid, turned up to the light, is then read as the edge), stand in streaks, and the eyes' openings in
#: front overlap robot_face_1's 0.89 for 0.92. The width turns
#: from the one to the other round the eye's corners, and is never more than the plate has there: the roll is spent
#: where the plate ends (the inner cheek's strip between the eye's inner corner and the nose is 1 mm). The opening
#: is the eye's cup less what of it is narrower than twice LID_PX (front px, drawn LID_SS to the px); an outline point
#: within LID_PX of it is on it. The roll is laid no lines of its own: the caps' triangles, a millimetre across, carry
#: it (lines across it, tried, ended in needles on the gap between the cheeks, 301 long to 1 high).
LIDS, LID_MM, LID_DEEP, LID_PX, LID_SS = ('ocheek', 'icheek'), (6.7, 4.3), 0.28, 8.0, 4


def _still(loop, cache_tok):
    """What a plate meets beside the plate `loop` that holds still, z(x, y): the tiara's own surface, the nose's outer
    line less its seam's step. (The mouth display is no such neighbour yet: met on its law before its arch the cheek
    read 1.3 mm low, on it as built 1.2 high.)"""
    from tools.render import face_creases as fcr, face_nose as fnose
    if loop == 'NOSE_LOOP':
        line = fnose.cheek_line()
        return lambda _x, y: line(y)
    return {'TIARA_LOOP': fcr.tiara_z}[loop](cache_tok)


@functools.lru_cache(maxsize=8)
def _seams(cache_tok, plate):
    """(the seams' points (|x|, y), their tree, how far `plate`'s planes lie under its neighbour's at each (mm, signed):
    the other plate's planes there, or the still neighbour's surface; only what lies over them falls (lift); which of
    the plate's facets, by its place among them, each point lies on)."""
    from tools.render import face_creases as fcr
    at = lambda p, x, y: float(np.dot(fcr.planes(cache_tok, p)[fcr.facet(p, x, y)], (x, y, 1.0)))
    pts, up, face, names = [], [], [], list(fcr.FACETS[plate])
    for other in MEETS[plate]:
        still = None if other in fcr.FACETS else _still(other, cache_tok)
        for x, y in fcr.lift(cache_tok, plate, fcr.seam_px(cache_tok, fcr.LOOPS[plate], fcr.LOOPS.get(other, other))):
            own = at(plate, x, y)
            pts.append((x, y))
            up.append((at(other, x, y) if still is None else float(still(x, y))) - own)
            face.append(names.index(fcr.facet(plate, x, y)))
    q = np.array(pts, float).reshape(-1, 2)
    return q, (KDTree(q) if len(q) else None), np.array(up, float), np.array(face, int)


#: The seam's points weighed about the nearest one.
WEIGHED = 48


def _band(q, tree, up, x, y, same=None):
    """The band's fall at (x, y) off the seam points `q` (`tree`), the neighbour `up` over the plate at each: where the
    plate stands over its neighbour about the nearest point (weighed over RIM_ALONG_MM along the seam, the one height
    both sides of a seam read) all of the way down on the seam's line, none of it RIM_MM in; never a rise. `same`
    marks the seam's points on the facet (x, y) lies on: the height is weighed over those alone, so where a crease of
    the plate runs out into its seam the band breaks along the crease as the facets do (weighed across it the band
    fell half a millimetre too far on one side and too little on the other)."""
    d, i = (np.atleast_1d(v) for v in tree.query((abs(float(x)), float(y)), k=min(WEIGHED, len(q))))
    if d[0] >= RIM_MM:
        return 0.0
    w = np.exp(-0.5 * (d * d - d[0] * d[0]) / RIM_ALONG_MM ** 2)
    if same is not None and same[i].any():
        w = w * same[i]
    return min(float(w @ up[i] / w.sum()), 0.0) * (1.0 - d[0] / RIM_MM)


def _reach(q, r) -> Callable[[float, float], bool]:
    """near(|x|, y): whether (|x|, y) may lie within `r` mm of the points `q`, by the millimetre cell it falls in (a
    cell counts when a point lies within r and the cell's own half diagonal of its centre): off those cells nothing
    does, and a plate's surface, asked point by point, is spared the neighbour search over most of itself."""
    lo = np.floor(q.min(0) - r - 1.0)
    nx, ny = (int(v) for v in np.ceil(q.max(0) + r + 1.0 - lo) + 1)
    gx, gy = np.meshgrid(np.arange(nx) + 0.5, np.arange(ny) + 0.5, indexing='ij')
    rows = [bytes(row) for row in (KDTree(q).query(np.c_[gx.ravel(), gy.ravel()] + lo)[0] < r + 0.75).reshape(nx, ny).astype(np.uint8)]
    x0, y0 = float(lo[0]), float(lo[1])

    def near(x, y):
        i, j = int(x - x0), int(y - y0)
        return 0 <= i < nx and 0 <= j < ny and x >= x0 and y >= y0 and rows[i][j] == 1

    return near


@functools.lru_cache(maxsize=8)
def _near(cache_tok, plate) -> Callable[[float, float], bool] | None:
    """_reach of `plate`'s bands: its seams' points within RIM_MM ('tiara': its seam with the brows; 'eye': the eye's
    opening within the widest roll); None for a plate with no seam."""
    q, r = ((_tiara_seam(cache_tok)[0], RIM_MM) if plate == 'tiara' else (_eye(cache_tok)[0], max(LID_MM)) if plate == 'eye'
            else (_seams(cache_tok, plate)[0], RIM_MM))
    return _reach(q, r) if len(q) else None


@functools.lru_cache(maxsize=2)
def _tiara_seam(cache_tok) -> tuple[np.ndarray, KDTree, np.ndarray]:
    """(the tiara's seam with the brow, points (|x|, y); their tree; how far the brow's planes lie over the tiara at
    each, mm, signed)."""
    from tools.render import face_creases as fcr
    still, pl = _still('TIARA_LOOP', cache_tok), fcr.planes(cache_tok, 'brow')
    q = np.array(fcr.lift(cache_tok, 'brow', fcr.seam_px(cache_tok, fcr.LOOPS['brow'], 'TIARA_LOOP')), float).reshape(-1, 2)
    own = np.array([float(still(x, y)) for x, y in q])
    return q, KDTree(q), np.array([float(np.dot(pl[fcr.facet('brow', x, y)], (x, y, 1.0))) for x, y in q]) - own


def tiara(cache_tok):
    """The tiara's surface z(x, y) as built: face_creases.tiara_z, fallen along its seam with the brows to their planes
    where it stands over them, in the band the brows fall to it in where they stand over it: neither rises."""
    still, seam, band = _still('TIARA_LOOP', cache_tok), _tiara_seam(cache_tok), _near(cache_tok, 'tiara')
    return lambda x, y: float(still(x, y)) + (_band(*seam, x, y) if band is not None and band(abs(float(x)), float(y)) else 0.0)


@functools.lru_cache(maxsize=2)
def tiara_line(cache_tok) -> tuple[tuple[float, float], ...]:
    """The inner line of the tiara's band, (|x|, y) points RIM_STEP_MM apart: RIM_MM off its seam with the brows on its
    own side, over them: where it leaves its surface, the line its triangulation follows (with none the band lay
    across the cap's triangles as they fell, crumpled)."""
    q = _tiara_seam(cache_tok)[0]
    q = q[np.argsort(q[:, 0])]
    arc = np.r_[0.0, np.cumsum(np.hypot(*np.diff(q, axis=0).T))]
    s = np.linspace(0.0, arc[-1], int(arc[-1] // RIM_STEP_MM) + 2)
    line = np.c_[np.interp(s, arc, q[:, 0]), np.interp(s, arc, q[:, 1])]
    along = np.gradient(line, axis=0)
    out = np.c_[-along[:, 1], along[:, 0]] / np.maximum(np.hypot(*along.T), 1e-9)[:, None]
    return tuple((float(x), float(y)) for x, y in line + RIM_MM * out * np.sign(out[:, 1:2]))


def opening():
    """The eye's opening in the front picture, points 2 px apart: its cup's outline with what is narrower than twice
    LID_PX opened off, the notches that run up the gaps between the plates and the spikes at the eye's corners."""
    from tools.render import face_contours as fcon, face_facets as ff
    return _opened(tuple(map(tuple, ff.round_eye_loop('EYE_CUP_L_LOOP', fcon.traced_loop('EYE_CUP_L_LOOP')))))


@functools.lru_cache(maxsize=2)
def _opened(cup_loop):
    """_opening of the eye's cup `cup_loop` (front px), laid once a cup."""
    import contourpy
    from PIL import Image, ImageDraw
    from scipy import ndimage as nd

    from tools.render import face_flush as fflush
    cup = np.asarray(cup_loop, float)
    low, r = cup.min(0) - 2.0 * LID_PX, int(LID_PX * LID_SS)
    wide, high = (int(v) for v in (np.ptp(cup, axis=0) + 4.0 * LID_PX) * LID_SS)
    im = Image.new('L', (wide, high), 0)
    ImageDraw.Draw(im).polygon([tuple(v) for v in (cup - low) * LID_SS], fill=1)
    yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
    body = np.asarray(nd.binary_opening(np.asarray(im, bool), structure=xx * xx + yy * yy <= r * r), float)
    line = max(contourpy.contour_generator(z=body).lines(0.5), key=len)
    return fflush.resample(np.asarray(line, float)[:-1] / LID_SS + low, 2.0)


@functools.lru_cache(maxsize=2)
def _eye(cache_tok):
    """(the eye's opening on the plates of LIDS, points (|x|, y), each lifted onto the plate nearest it; their tree; the
    roll's width at each: LID_MM's upper over the eye's middle, its lower under it, turning with the sine of the
    point's bearing off the middle, and no more than the plates have there: how far their outlines lie off the point
    where they are neither on the opening nor on a seam between two plates of LIDS, across which the roll runs on)."""
    from tools.render import face_creases as fcr, face_flush as fflush, face_partition as fpart
    rim = opening()
    loops = {plate: fflush.resample(fpart.input_loops(cache_tok)[fcr.LOOPS[plate]], 2.0) for plate in LIDS}
    near = np.argmin([KDTree(own).query(rim)[0] for own in loops.values()], axis=0)
    q, free = np.zeros((len(rim), 2)), []
    for k, (plate, own) in enumerate(loops.items()):
        q[near == k] = np.array(fcr.lift(cache_tok, plate, rim[near == k])).reshape(-1, 2)
        off = KDTree(rim).query(own)[0] >= LID_PX
        for other, theirs in loops.items():
            if other != plate:
                off &= KDTree(fflush.resample(theirs, 0.5)).query(own)[0] >= fpart.ADJ_PX + fpart.BAND_PX
        free.append(np.array(fcr.lift(cache_tok, plate, own[off])))
    mid = q - q.mean(0)
    over = 0.5 * (1.0 + mid[:, 1] / np.maximum(np.hypot(mid[:, 0], mid[:, 1]), 1e-9))
    return q, KDTree(q), np.minimum(LID_MM[1] + (LID_MM[0] - LID_MM[1]) * over, KDTree(np.vstack(free)).query(q)[0])


def _roll(cache_tok, x, y):
    """(how far off the eye's opening (x, y) lies, the roll's width there): the width that of the opening's points
    about the nearest, weighed over RIM_ALONG_MM along the opening."""
    q, tree, wide = _eye(cache_tok)
    d, i = (np.atleast_1d(v) for v in tree.query((abs(float(x)), float(y)), k=min(WEIGHED, len(q))))
    w = np.exp(-0.5 * (d * d - d[0] * d[0]) / RIM_ALONG_MM ** 2)
    return float(d[0]), float(w @ wide[i] / w.sum())


#: lift's answers, by the plates' shape (face_cranium.shape_key), plate and point: the head's build and its print set's,
#: screw-free, ask the same points; held up to LIFTS of them.
_LIFTS: dict = {}
LIFTS = 1 << 19


def lift(cache_tok, plate, x, y):
    """_lift, each point's answer kept (_LIFTS)."""
    from tools.render import face_cranium as fc
    key = (fc.shape_key(cache_tok), plate, float(x), float(y))
    got = _LIFTS.get(key)
    if got is not None:
        return got
    if len(_LIFTS) >= LIFTS:
        _LIFTS.clear()
    got = _LIFTS[key] = _lift(cache_tok, plate, x, y)
    return got


def _lift(cache_tok, plate, x, y):
    """How far (mm) `plate` stands over its planes at (x, y): on a seam's line all of the way to the meeting height,
    none of it RIM_MM in, straight between; the height that of the seam's points about the nearest, weighed over
    RIM_ALONG_MM along the seam. A plate of LIDS dips beside the eye's opening besides: LID_DEEP of the roll's width
    on the opening, none of it that width off, a parabola between."""
    from tools.render import face_creases as fcr
    q, tree, up, face = _seams(cache_tok, plate)
    at, band, eye = (abs(float(x)), float(y)), _near(cache_tok, plate), _near(cache_tok, 'eye')
    rim = 0.0
    if band is not None and band(*at):
        rim = _band(q, tree, up, x, y, face == list(fcr.FACETS[plate]).index(fcr.facet(plate, *at)))
    if plate not in LIDS or eye is None or not eye(*at):
        return rim
    off, wide = _roll(cache_tok, x, y)
    return rim - LID_DEEP * wide * max(0.0, 1.0 - off / wide) ** 2


#: A contour's point this far (mm) off the band's width is the outline's own cut through the field, not the band's line.
OFF_LINE_MM = 0.3


@functools.lru_cache(maxsize=8)
def lines(cache_tok, plate):
    """The bands' inner lines on `plate`, (|x|, y) polylines inside its outline: where it leaves its planes, RIM_MM off
    its seams: the lines its triangulation follows (a second line at the lip's end, tried, parted the seams further)."""
    import contourpy
    from matplotlib.path import Path

    from tools.render import face_creases as fcr
    _q, tree = _seams(cache_tok, plate)[:2]
    if tree is None:
        return ()
    ol = np.asarray(fcr.outline(cache_tok, plate))
    xs, ys = np.arange(ol[:, 0].min(), ol[:, 0].max(), 0.5), np.arange(ol[:, 1].min(), ol[:, 1].max(), 0.5)
    gx, gy = np.meshgrid(xs, ys)
    grid = np.c_[gx.ravel(), gy.ravel()]
    field = np.where(Path(ol).contains_points(grid), tree.query(grid)[0], -1.0).reshape(gx.shape)
    out = []
    for off, raw in ((RIM_MM, raw) for raw in contourpy.contour_generator(xs, ys, field).lines(RIM_MM)):
        whole = np.asarray(raw, float)
        on = np.abs(tree.query(whole)[0] - off) < OFF_LINE_MM              # the outline's own cut through the field left out
        for run in np.split(np.arange(len(whole)), np.nonzero(np.diff(on.astype(int)))[0] + 1):
            line = whole[run]
            arc = np.r_[0.0, np.cumsum(np.hypot(*np.diff(line, axis=0).T))] if len(line) > 1 else np.zeros(1)
            if not on[run[0]] or arc[-1] < 2.0 * RIM_STEP_MM:
                continue
            s = np.linspace(0.0, arc[-1], int(arc[-1] // RIM_STEP_MM) + 2)
            out.append(tuple((float(np.interp(v, arc, line[:, 0])), float(np.interp(v, arc, line[:, 1]))) for v in s))
    return tuple(out)
