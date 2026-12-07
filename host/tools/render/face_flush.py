"""Seam targets for faceted plates: edge points beside a neighbour plate, with that neighbour's height.

A faceted plate is planar between its facet vertices, while neighbours such as the amber diamond and tiara are
smooth; facet heights taken from the plate's own surface alone leave steps at the seams. These targets let
`face_facets` solve the vertex heights that meet the neighbours flush.
"""
import numpy as np

from tools.render import face_contours as fcon, face_facets as ff, face_lids as flid, face_ray as fr, face_surfaces as fsurf

FRONT = fr.CANONICAL_CAMERAS['front']
#: Loop resampling (front px), and the front-picture distance under which two loops share a seam (robot_face_1's
#: white seams are 7.5-10 px).
SPACING, SEAM = 2.0, 16.0
_CACHE: dict = {}


def resample(loop, spacing):
    """Closed loop points every `spacing` px along its perimeter."""
    a = np.asarray(loop, float)
    seg = np.r_[a[1:], a[:1]] - a
    ln = np.linalg.norm(seg, axis=1)
    s = np.r_[0.0, np.cumsum(ln)]
    t = np.arange(0.0, s[-1], spacing)
    i = np.clip(np.searchsorted(s, t, side='right') - 1, 0, len(a) - 1)
    return a[i] + seg[i] * ((t - s[i]) / np.maximum(ln[i], 1e-9))[:, None]


def seam_targets(loop, zfn, neighbours, own=(), ceiling=lambda y: np.inf):
    """`((|x|, y), z)` per edge sample of `loop` (surface `zfn`) beside a neighbour loop: the neighbour's height at its
    nearest edge point, or the plate's own surface beside an `own` loop (one that takes this plate's surface there),
    no higher there than `ceiling(y)`."""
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
            zt = min(z, ceiling(y)) if best[2] is None else fr.project_ray_z(best[1][0], best[1][1], FRONT, best[2])[0][2]
            out.append(((round(abs(x), 3), round(y, 3)), round(float(zt), 3)))
    return tuple(out)


def brow_seams(cache_tok):
    """Seam targets of the brows (their facets mirror, so one side serves both): the diamond, the tiara, the outer
    cheek as built (faceted, lidded), and the nose root, whose edge takes the brows' own surface, no higher than the
    nose's ridge: the ridge ends flat on the diamond's tip, and the brows lie level with the root there instead of
    folding up to the ridge. The inner cheek is no flush neighbour: beside the brows its edge is the eye socket's rim,
    16 mm deeper."""
    if cache_tok not in _CACHE:
        eb = fsurf.plate_z('face-brows')
        eoc = flid.lidded('OCHEEK_L_LOOP', *ff.faceted_args('ocheek', 1.0, fsurf.plate_z('face-outer-cheeks'), fr.project_uv_batch, fr.HEAD_SX, cache_tok))[0]
        nbs = (('DIAMOND_LOOP', fsurf.plate_z('forehead-diamond')), ('TIARA_LOOP', fsurf.plate_z('forehead-wings')), ('OCHEEK_L_LOOP', eoc))
        _CACHE.clear()
        _CACHE[cache_tok] = seam_targets('BROW_L_LOOP', eb, nbs, own=('NOSE_LOOP',), ceiling=fsurf.nose_ridge_z)
    return _CACHE[cache_tok]
