"""The bosses the head's shell is screwed to: one under every shell screw, stood on the frame.

A shell panel carries its screws' seats, and the frame under it carried nothing to take them: a screw ended in the air
between shell and liner. Here every screw of the head's shell is followed down its own axis: a ring of rays the boss's
width about the axis finds the shell's underside and, past it, a standing part of the frame (STANDS). A post is stood
between the two, a CAD solid (cad.py): on the screw's axis, sunk into the frame so the print fuses it, flared at its
root so no notch stands there, bored from its top for a heat-set insert. Where no frame lies under the screw, or
another part stands in the post's way, the screw gets a sleeve of its own under the shell and a strut from the sleeve
to the nearest spot of the frame the strut reaches free, the knee between them rounded. Laid from the screws where
the shell stands, the bosses follow a shell rebuilt from pictures by themselves. Lengths are real millimetres, the
printed head's.
"""
from typing import Any

import numpy as np

#: A heat-set insert for a screw's thread, by the screw's size: its bore, its depth in the boss, the short insert's
#: depth (taken where a sleeve as deep as the first finds no room under the shell) and the boss's width about it, mm:
#: four 0.4 mm walls a side, what a printed boss needs to hold the insert's knurls.
INSERTS = {'M2': (3.2, 4.0, 3.0, 6.4), 'M3': (4.0, 5.7, 4.0, 7.2)}
#: A screw cut straight into the print where no insert's boss finds room, in the same form: its pilot bore, the
#: depth it bites (the insert's) and the boss's width, mm; known(form: a thread formed in a plastic boss: the pilot
#: 0.8 of the thread, the boss twice the thread wide).
TAPPED = {'M2': (1.6, 4.0, 4.0, 4.0), 'M3': (2.4, 5.7, 5.7, 6.0)}
#: How far a screw no boss stands under is moved along its panel at a time, mm (to half its insert's boss wide).
SLIDE_MM = 0.5
#: How far a boss is sunk into the frame for the print to fuse it, how far its root flares out (at 45 deg), and the
#: floor left under the insert's bore, mm.
SUNK_MM, FLARE_MM, FLOOR_MM = 1.0, 1.2, 1.0
#: How far down a screw's axis a frame is looked for, mm; the rays of the ring; the share of them that must find it.
REACH_MM, RAYS, FOUND = 30.0, 12, 0.5
#: The most a boss is tall for its root's width: a taller one is given a wider root (solid()).
SLENDER = 3.0
#: The parts of the frame a boss may stand on: the printed structure that stays still (parts of their names).
STANDS = ('liner', 'chassis', 'carrier', 'xbrace', 'yoke', 'pillar')
#: A strut: how far from its sleeve the frame is looked for (mm), how densely the frame is strewn with landing spots
#: (a square mm), how many spots are tried, nearest first, and the least a strut meets the frame's face squarely
#: (the cosine of the angle between the strut and the face's normal: 60 deg).
SEARCH_MM, SPOTS_MM2, TRIES, SQUARE = 90.0, 0.05, 60, 0.5
#: Of the landing spots about a sleeve, nearest first, every STRIDE-th is tried: neighbours a few mm apart fail alike.
#: The shares a spread of lengths is told at (least, median, most). A screw's way counts as lying along x past
#: ALONG_X of its length there, and the ring about it is then laid from y.
STRIDE, SPREAD, ALONG_X = 40, (0, 50, 100), 0.9
#: A ray starts this far outside the screw's seat, mm: the seat itself lies in the shell's skin; and the shell's
#: underside is looked for no deeper than this under the seat, mm: past it lies another wall of a curved panel.
_OUT_MM, _SKIN_MM = 2.0, 10.0


def struck(origins, way, tris):
    """How far along `way` (a unit vector) each ray from `origins` (k, 3) meets each triangle of `tris` (n, 3, 3):
    (k, n) distances, inf where a ray misses a triangle."""
    a, e1, e2 = tris[:, 0], tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]
    p = np.cross(way, e2)
    det = np.einsum('ij,ij->i', e1, p)
    ok = np.abs(det) > 1e-12
    inv = np.where(ok, 1.0 / np.where(ok, det, 1.0), 0.0)
    s = origins[:, None, :] - a[None, :, :]
    u = np.einsum('kni,ni->kn', s, p) * inv
    q = np.cross(s, e1[None, :, :])
    v = np.einsum('kni,i->kn', q, way) * inv
    t = np.einsum('kni,ni->kn', q, e2) * inv
    return np.where(ok[None, :] & (u >= 0.0) & (v >= 0.0) & (u + v <= 1.0) & (t > 0.0), t, np.inf)


def _ring(at, way, wide):
    """RAYS points half a boss's width `wide` about the axis through `at` along `way`, _OUT_MM outside `at`."""
    side = np.cross(way, [1.0, 0.0, 0.0] if abs(way[0]) < ALONG_X else [0.0, 1.0, 0.0])
    side /= np.linalg.norm(side)
    turn = np.linspace(0.0, 2.0 * np.pi, RAYS, endpoint=False)
    return at + way * _OUT_MM + 0.5 * wide * (np.cos(turn)[:, None] * side + np.sin(turn)[:, None] * np.cross(way, side))


def solid(foot, way, tall, size):
    """A post as a CAD solid, mm, for the insert `size` (bore, depth, short depth, width of INSERTS): as wide as
    the insert asks at its top, `tall` high from `foot` along `way`, bored from its top. A post taller than SLENDER
    widths widens evenly to its root, a SLENDER-th of its height wide there, and one no taller keeps its width and
    flares FLARE_MM at the root. The post is sunk SUNK_MM below `foot`, or as far as leaves FLOOR_MM under the bore
    where the post is shorter than the bore is deep: it then passes through the frame and stands out behind it."""
    import cadquery as cq
    bore, deep, _short, wide = size
    foot, way = np.asarray(foot, float), np.asarray(way, float)
    sunk, axis = max(SUNK_MM, deep + FLOOR_MM - tall), cq.Vector(*way)
    root = max(wide, tall / SLENDER)
    body = cq.Solid.makeCylinder(0.5 * root, sunk, cq.Vector(*(foot - sunk * way)), axis)
    if root > wide:
        body = body.fuse(cq.Solid.makeCone(0.5 * root, 0.5 * wide, tall, cq.Vector(*foot), axis))
        return body.cut(cq.Solid.makeCylinder(0.5 * bore, deep, cq.Vector(*(foot + (tall - deep) * way)), axis))
    body = body.fuse(cq.Solid.makeCylinder(0.5 * wide, tall, cq.Vector(*foot), axis))
    if tall > FLARE_MM:
        body = body.fuse(cq.Solid.makeCone(0.5 * wide + FLARE_MM, 0.5 * wide, FLARE_MM, cq.Vector(*foot), axis))
    return body.cut(cq.Solid.makeCylinder(0.5 * bore, deep, cq.Vector(*(foot + (tall - deep) * way)), axis))


def strutted(top, way, land, size, short=False):
    """A sleeve on a strut as a CAD solid, mm, for the insert `size` (its short depth with `short`): the sleeve as
    wide as the insert asks under the shell at `top`, the bore's depth + FLOOR_MM long against `way` (the screw's
    way out) and bored for the insert; the strut from the sleeve's middle to `land` on the frame, as wide at the
    sleeve as the sleeve is long (the sleeve's width at the most) and a SLENDER-th of its length at its root where
    that is more, sunk SUNK_MM into the frame; a ball of the strut's width at the joint, so no notch stands there
    and nothing of the joint reaches past the sleeve's own ends."""
    import cadquery as cq
    bore, deep, wide = size[0], size[2] if short else size[1], size[3]
    top, way, land = np.asarray(top, float), np.asarray(way, float), np.asarray(land, float)
    long, joint = deep + FLOOR_MM, top - 0.5 * (deep + FLOOR_MM) * way
    neck = min(wide, long)
    run = joint - land
    length = float(np.linalg.norm(run))
    run = run / length
    body = cq.Solid.makeCylinder(0.5 * wide, long, cq.Vector(*(top - long * way)), cq.Vector(*way))
    body = body.fuse(cq.Solid.makeSphere(0.5 * neck, cq.Vector(*joint)))
    root, low, along = max(neck, length / SLENDER), cq.Vector(*(land - SUNK_MM * run)), cq.Vector(*run)
    body = body.fuse(cq.Solid.makeCone(0.5 * root, 0.5 * neck, length + SUNK_MM, low, along) if root > neck
                     else cq.Solid.makeCylinder(0.5 * neck, length + SUNK_MM, low, along))
    return body.cut(cq.Solid.makeCylinder(0.5 * bore, deep, cq.Vector(*(top - deep * way)), cq.Vector(*way)))


def _along(tris, ring, way, far):
    """Which of `tris` (n, 3, 3) lie about the rays from `ring` along `way` as far as `far`: their boxes meet the
    rays' own."""
    ends = np.concatenate([ring, ring + way * far])
    return (tris.min(1) <= ends.max(0)).all(1) & (tris.max(1) >= ends.min(0)).all(1)


def _corners(panels, names):
    """((n, 3, 3) mm, each triangle's index into `names`) of the panels `names`."""
    tris = [np.array([t for t, _c in panels[n][0]], float).reshape(-1, 3, 3) * 1e3 for n in names]
    return np.concatenate(tris), np.concatenate([np.full(len(t), k) for k, t in enumerate(tris)])


def _scene(panels, groups):
    """What every screw is laid against: the names and triangles (mm) of the head's shell, of the frame's standing
    parts, of both together (a boss's bases) and of all panels, the standing parts strewn with landing spots and
    a tree over those."""
    from scipy.spatial import KDTree

    from tools.render import face_points
    shell = list(groups['head'])
    stands = [n for n in groups['frame'] if any(part in n for part in STANDS)]
    sc: dict[str, Any] = {'panels': panels, 'shell': shell, 'stands': stands, 'bases': stands + shell, 'every': list(panels)}
    for key, names in (('shell', shell), ('stand', stands), ('base', sc['bases']), ('all', sc['every'])):
        sc[key + '_tris'], sc[key + '_of'] = _corners(panels, names)
    sc['middle'] = sc['all_tris'].mean(1)
    sc['strewn'] = face_points.sampled(sc['stand_tris'], sc['stand_of'], stands, SPOTS_MM2)
    sc['spots_at'] = KDTree(sc['strewn']['pts'])
    return sc


def _free(sc, body, stand, stack, about):
    """The boss `body`'s triangles (m) where none crosses a panel but `stand` and the screw's own `stack` of shell
    panels, which the boss meets at its top, else None."""
    from tools.render import cad, clips
    tris = [(t, sc['panels'][stand][0][0][1]) for t in cad.told(body)]
    near = (~np.isin(sc['all_of'], [sc['every'].index(n) for n in (stand, *stack)])
            & (np.linalg.norm(sc['middle'] - about, axis=1) < SEARCH_MM + REACH_MM))
    return None if clips.crossed(tris, [(t * 1e-3, None) for t in sc['all_tris'][near]]) else tris


def _seated(sc, at, way, size):
    """Where the screw at `at` (mm) going in along `way` sits: (its own panel, or None where the rays meet none;
    its ring of rays; how far along them the shell's underside lies, None where none is found; the stack of shell
    panels the screw clamps). The ring meets the screw's own panel first; the underside is the deepest of the
    shell's within _SKIN_MM under that seat, of every panel lapped there."""
    ring = _ring(at, -way, size[3])
    seat = _along(sc['all_tris'], ring, way, _OUT_MM + REACH_MM)
    met = struck(ring, way, sc['all_tris'][seat]) if seat.any() else np.full((RAYS, 1), np.inf)
    met[met > _OUT_MM + REACH_MM] = np.inf
    if not np.isfinite(met).any():
        return None, ring, None, []
    owner = sc['every'][int(np.bincount(sc['all_of'][seat][met.argmin(1)][np.isfinite(met.min(1))]).argmax())]
    if owner not in sc['shell']:
        return owner, ring, None, []
    about = _along(sc['shell_tris'], ring, way, float(met.min()) + REACH_MM)
    through = struck(ring, way, sc['shell_tris'][about])
    under = np.where(through <= float(met.min()) + _SKIN_MM, through, -np.inf).max(1)
    if not np.isfinite(under).any():
        return owner, ring, None, [owner]
    top = float(under[np.isfinite(under)].max())
    lapped = {sc['shell'][j] for j in np.unique(sc['shell_of'][about][(through <= top + 1e-9).any(0)])}
    return owner, ring, top, sorted({owner} | lapped)


def _post(sc, ring, way, top, top_at, stack, size):
    """A post under the screw on its own axis: (solid, triangles m, the base it stands on, its height, 'posts'), or
    None where no base lies under the ring within REACH_MM or another part stands in the post's way."""
    close = _along(sc['base_tris'], ring, way, top + 2.0 * REACH_MM) & ~np.isin(sc['base_of'], [sc['bases'].index(n) for n in stack])
    hit = struck(ring, way, sc['base_tris'][close]) if close.any() else np.full((RAYS, 1), np.inf)
    hit[(hit <= top) | (hit > top + REACH_MM)] = np.inf
    first = hit.min(1)
    found = np.isfinite(first)
    if found.mean() < FOUND:
        return None
    which = sc['base_of'][close][hit.argmin(1)]
    stand = sc['bases'][int(np.bincount(which[found]).argmax())]
    tall = float(first[found & (which == sc['bases'].index(stand))].max()) - top
    if tall <= 0.0:
        return None
    body = solid(top_at + way * tall, -way, tall, size)
    tris = _free(sc, body, stand, stack, top_at)
    into = (*top_at, *way, size[0], size[1]) if tall < size[1] else None   # a bore deeper than the post reaches into its stand
    return None if tris is None else (body, tris, stand, tall, 'posts', into)


def _strut(sc, way, top_at, stack, size):
    """A sleeve on a strut under the screw: (solid, triangles m, the stand it lands on, its length, 'struts' or
    'short'), the long insert's sleeve tried before the short one's and the landing spots nearest first; None
    where no spot within SEARCH_MM is reached free."""
    strewn = sc['strewn']
    for short in (False, True):
        deep = size[2] if short else size[1]
        knee = top_at + way * 0.5 * (deep + FLOOR_MM)
        far, idx = sc['spots_at'].query(knee, k=min(len(strewn['pts']), STRIDE * TRIES), distance_upper_bound=SEARCH_MM)
        for j in idx[np.isfinite(far)][::STRIDE]:
            land, run = strewn['pts'][j].astype(float), knee - strewn['pts'][j]
            length = float(np.linalg.norm(run))
            if length < FLARE_MM or abs(float(run @ strewn['nrm'][j])) / length < SQUARE:
                continue
            stand, body = sc['stands'][int(strewn['label'][j])], strutted(top_at, -way, land, size, short)
            tris = _free(sc, body, stand, stack, knee)
            if tris is not None:
                return body, tris, stand, length + deep + FLOOR_MM, 'short' if short else 'struts', None
    return None


def _stood(sc, axis, depth, stack, spec):
    """A boss under the screw (`axis`: its spot, its ring, its way in; `depth`: how far down its ring the shell's
    underside lies, and the point there on the axis): a post or a strut for the insert of INSERTS, else, where the
    insert's boss finds no room, one for the screw cut straight into the print (TAPPED), told 'tapped'; as _post's
    and _strut's, or None."""
    (at, ring, way), (top, top_at) = axis, depth
    size = INSERTS[spec]
    made = _post(sc, ring, way, top, top_at, stack, size) or _strut(sc, way, top_at, stack, size)
    if made is not None:
        return made
    size = TAPPED[spec]
    made = _post(sc, _ring(at, -way, size[3]), way, top, top_at, stack, size) or _strut(sc, way, top_at, stack, size)
    return None if made is None else (*made[:4], 'tapped', made[5])


def _anchored(sc, at, way, spec, seat):
    """(a boss under the screw at `at` (_stood's), how far the screw was moved for it, mm, or None where it stays)
    of the screw `seat` (_seated's: its panel, ring, underside and stack) tells. Where none stands under the screw
    where it is, it is moved along its own panel SLIDE_MM at a time, up to half its insert's boss wide, every way
    about its axis (_ring's), and stood where the boss is shortest at the least move; (None, None) where none."""
    owner, ring, top, stack = seat
    made = _stood(sc, (at, ring, way), (top, at - way * _OUT_MM + way * top), stack, spec)
    if made is not None:
        return made, None
    for reach in np.arange(SLIDE_MM, 0.5 * INSERTS[spec][3] + 1e-9, SLIDE_MM):
        best = None
        for there in _ring(at, -way, 2.0 * reach) + way * _OUT_MM:
            here, ring, top, stack = _seated(sc, there, way, INSERTS[spec])
            tried = None if here != owner or top is None else _stood(sc, (there, ring, way), (top, there - way * _OUT_MM + way * top), stack, spec)
            tall: Any = None if tried is None else tried[3]
            if tall is not None and (best is None or float(tall) < best[0]):
                best = (float(tall), tried, there - at)
        if best is not None:
            return best[1], best[2]
    return None, None


def _counted(ware, kind, spec):
    """The insert a boss of `kind` takes for a screw of size `spec` counted into `ware` ({item: how many}): the
    short insert's on a short sleeve, none where the screw is cut into the print."""
    if kind != 'tapped':
        size = INSERTS[spec]
        item = 'heat-set insert %s, %.1f mm' % (spec, size[2] if kind == 'short' else size[1])
        ware[item] = ware.get(item, 0) + 1


def laid(panels, spots, groups):
    """({frame panel: [(tri, colour)] of the bosses stood on it, m}, the bosses' CAD solids mm, {'stood': bosses
    stood, 'posts': those of them on the screw's own axis, 'struts': those on a strut, 'short': those on a strut
    whose sleeve takes the short insert, 'tapped': those whose screw is cut into the print (TAPPED), 'tall_mm': the bosses' lengths (least, median, most), 'on': {base: bosses
    on it}, 'left': {screw index: {'panel': its shell panel, 'why': why no boss stands under it}}, 'spots': the
    screws' spots told apart, 'elsewhere': {panel: the screws seated in a panel that is no shell of the head, which
    get none here}, 'moved': {screw index: how far the screw was moved along its panel to where its boss stands, mm
    (x, y, z)}, 'into': {stand: the inserts' bores that reach into it past a short post: (top x, y, z mm, way in,
    bore mm, depth mm) each}, 'hardware': {item: how many}: the inserts}) of the screws `spots` ((point m, way out, size)) that sit in the head's shell of `panels`
    (`groups` as face_rebuilt.sorted_panels; a spot told twice counts once): each is seated (_seated), given a post
    on its own axis where one stands free (_post), else a sleeve on a strut (_strut), for an insert, else for the
    screw cut into the print (_stood); a screw none stands under where it is moved along its panel (_anchored)."""
    sc = _scene(panels, groups)
    grown, solids, left, on, tall_all, kinds = {}, [], {}, {}, [], {'posts': 0, 'struts': 0, 'short': 0, 'tapped': 0}
    done, other, moved, into, ware = np.zeros((0, 3)), {}, {}, {}, {}
    for k, (point, out, spec) in enumerate(spots):
        at, way, size = np.asarray(point, float) * 1e3, -np.asarray(out, float) / np.linalg.norm(out), INSERTS[spec]
        if len(done) and float(np.linalg.norm(done - at, axis=1).min()) < 0.5 * size[0]:
            continue
        done = np.vstack([done, at])
        owner, ring, top, stack = _seated(sc, at, way, size)
        if owner is None or owner not in sc['shell']:
            other[str(owner)] = other.get(str(owner), 0) + 1
            continue
        if top is None:
            left[k] = {'panel': owner, 'why': 'no underside of the shell found about the screw'}
            continue
        made, slid = _anchored(sc, at, way, spec, (owner, ring, top, stack))
        if made is None:
            left[k] = {'panel': owner, 'why': 'no spot of the frame within %.0f mm that a post or a strut reaches free, the screw '
                       'moved up to %.1f mm along its panel' % (SEARCH_MM, 0.5 * size[3])}
            continue
        if slid is not None:
            moved[k] = [float(q) for q in slid]                  # the very move the boss was stood for
        body, tris, stand, tall, kind, bore = made
        _counted(ware, kind, spec)
        if bore is not None:
            into.setdefault(stand, []).append([float(q) for q in bore])
        grown.setdefault(stand, []).extend(tris)
        solids.append(body)
        on[stand] = on.get(stand, 0) + 1
        kinds[kind] += 1
        tall_all.append(tall)
    told = {'stood': len(solids), **kinds, 'tall_mm': [round(float(q), 1) for q in np.percentile(tall_all, SPREAD)] if tall_all else [],
            'on': on, 'left': left, 'spots': len(done), 'elsewhere': other, 'moved': moved, 'into': into, 'hardware': ware}
    return grown, solids, told


def reseated(panels, spots, moved):
    """(panels, spots) as face_prints.assembled_panels returns them, every screw face_bosses moved along its panel
    (`moved`: {spot's index: mm}) moved there: its spot, a spot told at the same place, and its seat in the panel
    (the closed body of the panel's triangles nearest the spot that face_plates tells as a seat)."""
    from tools.render import face_plates
    panels, spots = dict(panels), list(spots)
    for k, shift in moved.items():
        was, by, size = np.asarray(spots[int(k)][0], float), 1e-3 * np.asarray(shift, float), spots[int(k)][2]
        same = 1e-3 * (0.5 * INSERTS[size][0])         # within the insert's bore: the same screw told twice, m
        spots = [(tuple(np.asarray(p, float) + by) if float(np.linalg.norm(np.asarray(p, float) - was)) < same else p, n, s) for p, n, s in spots]
        near = {name: float(np.linalg.norm(np.array([t for t, _c in tris], float).mean(1) - was, axis=1).min()) for name, (tris, _g) in panels.items() if tris}
        name = min(near, key=near.__getitem__)
        tris, group = panels[name]
        corners = np.array([t for t, _c in tris], float)
        keys = np.unique(np.round(corners.reshape(-1, 3) / face_plates.WELD_MM * 1e3), axis=0, return_inverse=True)[1].reshape(-1, 3)
        body = face_plates._linked(int(keys.max()) + 1, np.r_[keys[:, 0], keys[:, 1]], np.r_[keys[:, 1], keys[:, 2]])[keys[:, 0]]  # pyright: ignore[reportPrivateUsage]
        mine = body == body[int(np.argmin(np.linalg.norm(corners.mean(1) - was, axis=1)))]
        if face_plates.seat(1e3 * corners[mine].reshape(-1, 3)) is not None:
            panels[name] = ([(t + by if m else t, c) for (t, c), m in zip(tris, mine)], group)
    return panels, spots
