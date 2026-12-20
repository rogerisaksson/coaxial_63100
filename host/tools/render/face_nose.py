"""The nose's surface: ruled rows over the inner cheek, the dorsum laid under them by the eyes."""
import functools

from tools.render import face_facet_specs as ffs, face_facets as ff, face_hull as fhull, face_ray as fr
from tools.render.face_cranium import cache_key
from tools.render.face_honeycomb import np_mod
from tools.render.face_surfaces import eval_icheek_z

#: The nose's underside turns into its lip band (each ROUNDED pair's shared row) in a round reaching NOSE_LIP_ROUND_MM
#: (mm) down into the lip and up the underside, not in a crisp edge: robot_face_1's turns softly there (the user's
#: ask); the round lies in the lip band, the columella above it straight (its angle held).
NOSE_LIP_ROUND_MM, ROUNDED = (1.75, 0.75), (('col', 'col_lip'), ('ala', 'ala_lip'))


def _qstep(a, b, v):
    """C2 quintic smootherstep between `a` and `b` at `v` (zero first and second derivatives at both endpoints)."""
    s = min(max((float(v) - float(a)) / (float(b) - float(a)), 0.0), 1.0)
    return s * s * s * (10.0 - 15.0 * s + 6.0 * s * s)


def _bands(rows):
    """{region: (y0, y2, ((v0, s0, v2, s2) for the inner and outer z))} of every ROUNDED pair: the rows' heights
    between y0 and y2 about the shared row laid on one cubic in y each, tangent to the rows' lines outside, so every
    ruling across the band joins its edges at the same point of the turn (its ends stay on the facets' straight
    edges)."""
    out = {}
    for up, lo in ROUNDED:
        yj = rows[lo][0][0]
        line = sorted({r[0]: r for r in rows[up] + rows[lo]}.values())
        ys = [r[0] for r in line]
        i0 = min(range(len(ys)), key=lambda i: abs(ys[i] - (yj - NOSE_LIP_ROUND_MM[0])))
        i2 = min(range(len(ys)), key=lambda i: abs(ys[i] - (yj + NOSE_LIP_ROUND_MM[1])))
        cols = tuple((line[i0][j], (line[i0][j] - line[i0 - 1][j]) / (ys[i0] - ys[i0 - 1]),
                      line[i2][j], (line[i2 + 1][j] - line[i2][j]) / (ys[i2 + 1] - ys[i2])) for j in (2, 4))
        out[up] = out[lo] = (ys[i0], ys[i2], cols)
    return out


#: The root's rows that bend across its width lie between these heights (canonical mm).
BENT_FROM_Y, BENT_TO_Y = 138.5, 143.5


def _nose_ruled(seam, ck, laid=False):
    """The nose's surface and crease lines on its regions (the reference polygon's faces): flat regions on their facets,
    the ruled ones (flank, ala) straight across between their inner and outer lines at every height; creases along
    every line where two regions meet plus the root's width-bend rows."""
    np = np_mod()
    from matplotlib.tri import Triangulation
    _ax, pts3, tris, _ti = ff.poly_data('nose', seam, ck, (), laid)
    tags, p3 = ffs.NOSE_REGIONS, np.asarray(pts3, float)
    find = Triangulation(p3[:, 0], p3[:, 1], np.asarray(tris, int)).get_trifinder()
    rows = {k: [(y, xi, seam(xi, y) + di, xo, seam(xo, y) + do)
                for y, xi, di, xo, do in v] for k, v in ffs.NOSE_RULED.items()}
    bands = _bands(rows)
    tri_a = np.asarray(tris, int)
    va, vb, vc = p3[tri_a[:, 0]], p3[tri_a[:, 1]], p3[tri_a[:, 2]]
    nrm = np.cross(vb - va, vc - va)
    planes = np.c_[-nrm[:, 0] / nrm[:, 2], -nrm[:, 1] / nrm[:, 2], (nrm * va).sum(1) / nrm[:, 2]]   # z = a x + b y + c

    def nearest(ax, fy):
        # the triangle nearest to a point outside the network: least distance to its three edges
        q = np.array([ax, fy])
        best = np.full(len(tri_a), np.inf)
        for e0, e1 in ((va, vb), (vb, vc), (vc, va)):
            d = e1[:, :2] - e0[:, :2]
            tt = np.clip(((q - e0[:, :2]) * d).sum(1) / np.maximum((d * d).sum(1), 1e-12), 0.0, 1.0)
            best = np.minimum(best, np.hypot(*(e0[:, :2] + tt[:, None] * d - q).T))
        return int(np.argmin(best))

    def ez(x, y):
        ax, fy = abs(float(x)), float(y)
        ti = int(np.asarray(find(ax, fy)).item())
        if ti < 0:                                   # beyond the network (the plate's rim): its nearest face carried out
            ti = nearest(ax, fy)
        r = rows.get(tags[ti])
        if r is not None:
            for (y0, xi0, zi0, xo0, zo0), (y1, xi1, zi1, xo1, zo1) in zip(r[:-1], r[1:]):
                if y1 - 1e-9 <= fy <= y0 + 1e-9:
                    s = (y0 - fy) / (y0 - y1) if y0 > y1 else 0.0
                    xi, zi, xo, zo = xi0 + s * (xi1 - xi0), zi0 + s * (zi1 - zi0), xo0 + s * (xo1 - xo0), zo0 + s * (zo1 - zo0)
                    b = bands.get(tags[ti])
                    if b is not None and b[0] - 1e-9 <= fy <= b[1] + 1e-9:
                        h = b[1] - b[0]
                        t = (fy - b[0]) / h
                        w = ((2.0 * t - 3.0) * t * t + 1.0, ((t - 2.0) * t + 1.0) * t * h, (3.0 - 2.0 * t) * t * t, (t - 1.0) * t * t * h)
                        zi, zo = (w[0] * v0 + w[1] * s0 + w[2] * v2 + w[3] * s2 for v0, s0, v2, s2 in b[2])
                    return zi if xo - xi < 1e-6 else zi + (ax - xi) / (xo - xi) * (zo - zi)    # the ruling carried on past its ends
        a, b, c = planes[ti]
        return float(a * ax + b * fy + c)

    em: dict[tuple[int, int], list[int]] = {}
    for ti, (a, b, c) in enumerate(tris):
        for u, v in ((a, b), (b, c), (c, a)):
            em.setdefault((min(u, v), max(u, v)), []).append(ti)
    keep = [e for e, adj in em.items() if len(adj) == 2 and (
        tags[adj[0]] != tags[adj[1]]
        or (tags[adj[0]] == 'root' and abs(p3[e[0]][1] - p3[e[1]][1]) < 1e-3 and BENT_FROM_Y <= p3[e[0]][1] <= BENT_TO_Y)
    )]
    segs = []
    for sgn in (1.0, -1.0):
        us, vs, _w, _h = fr.project_uv_batch(np.array([(sgn * x, y, ez(sgn * x, y)) for x, y, _z in pts3], float), 'front')
        segs += [((float(us[a]), -float(vs[a])), (float(us[b]), -float(vs[b]))) for a, b in keep]
    return ez, tuple(segs)


#: The nose's dorsum lies under its rows, its outer lines (where it meets the inner cheeks) held, its flanks ruled
#: between: nothing at its tip (BRIDGE_HINGE_Y), deepening in one straight line up its straight bridge (to
#: BRIDGE_LINE_Y), easing in to BRIDGE_DROP_MM by the eyes (BRIDGE_FULL_Y) and back via a C2 quintic to BRIDGE_ROOT_Y.
BRIDGE_HINGE_Y, BRIDGE_LINE_Y, BRIDGE_FULL_Y, BRIDGE_ROOT_Y = 113.0, 131.5, 137.5, 149.5
BRIDGE_DROP_MM, NOSE_PLANE_STEP_MM = 3.5, 0.42


def _dorsum_drop(y):
    """The dorsum's drop (mm) at height y: straight from the tip, its slope eased out to the plateau, C2-eased back."""
    fy, k = float(y), BRIDGE_DROP_MM / (BRIDGE_LINE_Y - BRIDGE_HINGE_Y + 0.5 * (BRIDGE_FULL_Y - BRIDGE_LINE_Y))
    if fy <= BRIDGE_HINGE_Y or fy >= BRIDGE_ROOT_Y:
        return 0.0
    if fy <= BRIDGE_LINE_Y:
        return k * (fy - BRIDGE_HINGE_Y)
    if fy <= BRIDGE_FULL_Y:
        t = fy - BRIDGE_LINE_Y
        return k * (BRIDGE_LINE_Y - BRIDGE_HINGE_Y + t - 0.5 * t * t / (BRIDGE_FULL_Y - BRIDGE_LINE_Y))
    return BRIDGE_DROP_MM * (1.0 - _qstep(BRIDGE_FULL_Y, BRIDGE_ROOT_Y, fy))


@functools.lru_cache(maxsize=1)
def _flank_lines():
    rows = sorted({r[0]: r for k in ('flank_stem', 'flank_arm') for r in ffs.NOSE_RULED[k]}.values())
    return tuple(r[0] for r in rows), tuple(r[1] for r in rows), tuple(r[3] for r in rows)


@functools.lru_cache(maxsize=1)
def _still_line():
    """(y, |x|) of the line that keeps its height as the nose's outer lines rise: the ridge's edge along the bridge (the
    flank's inner line), the columella's under the tip (the ala's inner line). The flank's own inner line runs out
    into the outer one at the wing's top: held still there, it tore the wing off the flank."""
    rows = {r[0]: r[1] for k in ('ala_lip', 'ala') for r in ffs.NOSE_RULED[k] if r[0] < BRIDGE_HINGE_Y}
    rows.update({r[0]: r[1] for k in ('flank_stem', 'flank_arm') for r in ffs.NOSE_RULED[k] if r[0] >= BRIDGE_HINGE_Y})
    return tuple(sorted(rows)), tuple(rows[y] for y in sorted(rows))


def _bridge_drop(x, y):
    """How far (mm) the nose lies under its rows at (x, y): the dorsum's drop, carried across the flank from the ridge
    line (all of it) to the outer line (none of it)."""
    d = _dorsum_drop(y)
    if d == 0.0:
        return 0.0
    np, (ys, xi, xo) = np_mod(), _flank_lines()
    a, b = float(np.interp(float(y), ys, xi)), float(np.interp(float(y), ys, xo))
    return d if b - a < 1e-6 else d * min(max((b - abs(float(x))) / (b - a), 0.0), 1.0)


#: The nose's outer lines stand this far over the inner cheek's plane 1 mm outside them (mm; the form audit reads the
#: step from the cheek's fold to 2 px up the nose's flank, 1.2 mm more: 1.42 with this, the flank steep now the cheek
#: lies under the bridge and the root stands on its own line): the seam shows from the side, the nose never towers; never
#: nearer than NOSE_RIDGE_OVER_MM under the ridge's own line, so the nose stays a ridge between the eyes; the rise
#: that takes them there fades out over NOSE_RISE_FADE_Y (y mm) to none at the flank's top, where its inner and outer
#: lines meet. (Faded out past it, over 148 to 156, the rise had no flank left to run out across and moved the
#: root's whole rows, a step across the nose: 35 of its 57 crumpled edges.)
NOSE_SEAM_STEP_MM, NOSE_RIDGE_OVER_MM, NOSE_RISE_FADE_Y = 0.2, 0.5, (139.0, 147.0)


#: The outer lines' step over the cheek as laid fades out between these heights (canonical mm); the nose is read this far
#: inside its outer line (mm).
STEP_FROM_Y, STEP_TO_Y, INSIDE_MM = 136.0, 150.0, 0.05


def _seam_laid():
    """(the nose's seam surface z(x, y) as laid, its outer line's |x| by y)."""
    np = np_mod()
    e_ir = lambda x, y: eval_icheek_z(x, y) + fhull.panel_offset('face-inner-cheeks', float(x), float(y))
    edge: dict[float, float] = {}
    for vx, vy, _dz in ffs.FACET_SPECS['nose'][1]:
        edge[float(vy)] = max(edge.get(float(vy), 0.0), float(vx))
    eys = np.array(sorted(edge))
    exs = np.array([edge[y] for y in eys])
    row_x = lambda y: float(np.interp(float(y), eys, exs))
    return (lambda x, y: e_ir(row_x(y), y) + NOSE_PLANE_STEP_MM * (1.0 - _qstep(STEP_FROM_Y, STEP_TO_Y, y)) - _bridge_drop(x, y)), row_x


def _seam_rise(laid, row_x):
    """How far the nose's seam surface rises over itself as laid, z(x, y): its outer lines to NOSE_SEAM_STEP_MM over the
    inner cheek's solved planes, none of it at the line that holds still (_still_line), straight between; along the
    bridge never nearer the ridge than NOSE_RIDGE_OVER_MM, under its tip (BRIDGE_HINGE_Y), where there is no ridge
    line, all of the way: the wings come with the cheeks."""
    from tools.render import face_surfaces as fs
    np = np_mod()
    planes, (ys, xi), built = fs.icheek_planes(), _still_line(), _nose_ruled(laid, cache_key(), True)[0]

    def over(y):
        """How far the outer line rises at height y to stand over the cheek (along the bridge under the ridge's line)."""
        a, b = float(np.interp(float(y), ys, xi)), row_x(y)
        top = fs.icheek_plane(b + 1.0, float(y), planes) + NOSE_SEAM_STEP_MM
        if float(y) >= BRIDGE_HINGE_Y:
            top = min(top, built(a, y) - NOSE_RIDGE_OVER_MM)
        return top - built(b - INSIDE_MM, y)

    def rise(x, y):
        a, b = float(np.interp(float(y), ys, xi)), row_x(y)
        if b - a < 1e-6 or float(y) >= NOSE_RISE_FADE_Y[1]:      # no flank to carry a rise across: none
            return 0.0
        return over(y) * min(max((abs(float(x)) - a) / (b - a), 0.0), 1.0) * (1.0 - _qstep(*NOSE_RISE_FADE_Y, y))

    return rise


def nose_surface(solved=True):
    """(z(x, y), creases) of the nose: smooth edge interpolation, C2 dorsum drop, and step relief over flat plane P;
    `solved`, its outer lines stood NOSE_SEAM_STEP_MM over the inner cheek as face_creases solves it (robot_face_1's
    cheeks stand higher beside its nose than the law it was laid on), carried across the flank to none at the ridge,
    which keeps its line; else as laid."""
    laid, row_x = _seam_laid()
    if not solved:
        return _nose_ruled(laid, cache_key(), True)
    rise = _seam_rise(laid, row_x)
    return _nose_ruled(lambda x, y: laid(x, y) + rise(x, y), cache_key())


def bridge_line():
    """(z(y), (y from, y to)): the height the inner cheek stands under along the bridge, and the bridge's rows: the
    ridge's own line as laid less NOSE_RIDGE_OVER_MM and the seam's step. Over it the cheek would hold the nose's outer
    line at the ridge, or stand past the ridge itself, and the nose be no ridge from the side (the user's reading)."""
    np, (laid, _row_x), (ys, xi) = np_mod(), _seam_laid(), _still_line()
    built = _nose_ruled(laid, cache_key(), True)[0]
    return (lambda y: float(built(float(np.interp(float(y), ys, xi)), float(y))) - NOSE_RIDGE_OVER_MM - NOSE_SEAM_STEP_MM,
            (BRIDGE_HINGE_Y, NOSE_RISE_FADE_Y[1]))


def cheek_line():
    """z(y) the inner cheek may stand at along the nose's seam: the nose's outer line as built, less the seam's step.
    Where the ridge holds that line under the cheek's planes (at the nose's root and its base) the cheek falls to it
    (face_rim), so the nose stands over the cheek all the way."""
    built, row_x = nose_surface()[0], _seam_laid()[1]
    return lambda y: float(built(row_x(y) - INSIDE_MM, y)) - NOSE_SEAM_STEP_MM
