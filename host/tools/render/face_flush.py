"""Seam targets for faceted plates: edge points beside a neighbour plate, with that neighbour's height.

A faceted plate is planar between its facet vertices, while neighbours such as the amber diamond and tiara are
smooth; facet heights taken from the plate's own surface alone leave steps at the seams. These targets let
`face_facets` solve the vertex heights that meet the neighbours flush.
"""
import numpy as np

from tools.render import face_contours as fcon, face_facets as ff, face_hull as fhull, face_lids as flid, face_ray as fr, face_surfaces as fsurf

FRONT = fr.CANONICAL_CAMERAS['front']
#: Loop resampling (front px), and the front-picture distance under which two loops share a seam (robot_face_1's
#: white seams are 7.5-10 px).
SPACING, SEAM = 2.0, 16.0
_CACHE: dict = {}
_PLANE: dict = {}


def forget():
    """Drop the brows' seam targets and plane: face_partition's cut lays them from the traced outlines while it runs,
    and the plates are built from its cut ones."""
    _CACHE.clear()
    _PLANE.clear()


def resample(loop, spacing):
    """Closed loop points every `spacing` px along its perimeter."""
    a = np.asarray(loop, float)
    seg = np.r_[a[1:], a[:1]] - a
    ln = np.linalg.norm(seg, axis=1)
    s = np.r_[0.0, np.cumsum(ln)]
    t = np.arange(0.0, s[-1], spacing)
    i = np.clip(np.searchsorted(s, t, side='right') - 1, 0, len(a) - 1)
    return a[i] + seg[i] * ((t - s[i]) / np.maximum(ln[i], 1e-9))[:, None]


def seam_targets(loop, zfn, neighbours, own=()):
    """`((|x|, y), z)` per edge sample of `loop` (surface `zfn`) beside a neighbour loop: the neighbour's height at its
    nearest edge point, or the plate's own surface beside an `own` loop (one that takes this plate's surface there)."""
    nbs = [(resample(fcon.active_loop(ln), SPACING), f) for ln, f in neighbours] + [(resample(fcon.active_loop(ln), SPACING), None) for ln in own]
    out = []
    for q in resample(fcon.active_loop(loop), SPACING):
        best = None
        for pts, f in nbs:
            d = np.hypot(pts[:, 0] - q[0], pts[:, 1] - q[1])
            j = int(np.argmin(d))
            if d[j] < SEAM and (best is None or d[j] < best[0]):
                best = (float(d[j]), pts[j], f)
        if best is not None:
            x, y, z = fr.project_ray_z(q[0], q[1], FRONT, zfn)[0]
            zt = z if best[2] is None else fr.project_ray_z(best[1][0], best[1][1], FRONT, best[2])[0][2]
            out.append(((round(abs(x), 3), round(y, 3)), round(float(zt), 3)))
    return tuple(out)


def brow_surface(cache_tok):
    """The brows' surface z(x, y): their law on the plane (least squares over |x| and y) through their grid's offsets
    along the stretches where they meet the diamond, the tiara and the outer cheek, the depth and tilt their neighbours
    hold them at. The law is convex, so the brows span their edges convex; their grid inside, fitted while the fit saw
    no facets, no longer dents them."""
    if cache_tok not in _PLANE:
        nbs = (('DIAMOND_LOOP', fsurf.plate_z('forehead-diamond')), ('TIARA_LOOP', fsurf.plate_z('forehead-wings')),
               ('OCHEEK_L_LOOP', fsurf.plate_z('face-outer-cheeks')))
        pts = np.array([q for q, _z in seam_targets('BROW_L_LOOP', fsurf.plate_z('face-brows'), nbs)], float)
        g = np.array([fhull.panel_offset('face-brows', x, y) for x, y in pts])
        _PLANE.clear()
        _PLANE[cache_tok] = np.linalg.lstsq(np.c_[np.ones(len(pts)), pts], g, rcond=None)[0]
    c = _PLANE[cache_tok]
    return lambda x, y: fsurf._eval_brow_z(x, y) + float(c[0] + c[1] * abs(float(x)) + c[2] * float(y))


def brow_seams(cache_tok):
    """Seam targets of the brows (their facets mirror, so one side serves both): the diamond, the tiara, the outer
    cheek as built (faceted, lidded), and the nose root, whose edge takes the brows' own surface, so the brows keep
    their own height beside the nose's flat root. The inner cheek is no flush neighbour: beside the brows its edge is
    the eye socket's rim, 16 mm deeper."""
    if cache_tok not in _CACHE:
        eb = fsurf.plate_z('face-brows')
        eoc = flid.lidded('OCHEEK_L_LOOP', *ff.faceted_args('ocheek', 1.0, fsurf.plate_z('face-outer-cheeks'), fr.project_uv_batch, fr.HEAD_SX, cache_tok))[0]
        nbs = (('DIAMOND_LOOP', fsurf.plate_z('forehead-diamond')), ('TIARA_LOOP', fsurf.plate_z('forehead-wings')), ('OCHEEK_L_LOOP', eoc))
        _CACHE.clear()
        _CACHE[cache_tok] = seam_targets('BROW_L_LOOP', eb, nbs, own=('NOSE_LOOP',))
    return _CACHE[cache_tok]
