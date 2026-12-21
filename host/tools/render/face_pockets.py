"""The inserts of the frame's own screws: a pocket in the part each frame screw's thread goes into.

A screw of the head's shell ends in the air over the frame, and face_bosses stands a boss under it. A screw seated
in a printed part of the frame or the neck clamps that part to the one under it: its thread goes into the first
printed part its shank meets past its own (a vertebra's half into its clevis, a hose holder into the collarbone, a
shroud into its sleeve, the nape's yoke into the liner). That part takes the insert: where the two lie apart a post
is stood from the screw's part to it (face_bosses.solid), else a pocket is cut into it where the shank enters, a
sleeve of the insert's boss behind it so a thin wall still holds the insert. Never a strut: a strut lands wherever
it reaches free, and in a neck of moving vertebrae that may be a part the screw does not clamp. A screw with no
printed part under it clamps nothing and is told so. Lengths are real millimetres.
"""
import collections
from typing import Any

import numpy as np


def printed(panels, groups):
    """The panels of the frame and the neck that are printed and stay still: neither bought (face_print_opt.BOUGHT)
    nor a part that moves on its own (face_prints.MOVING, EYES)."""
    from tools.render import face_print_opt as fpo, face_prints
    moving = {name for name, _part, _group in face_prints.MOVING + face_prints.EYES}
    return [n for n in groups['frame'] + groups['neck'] if panels[n][1] != fpo.BOUGHT and n not in moving]


def _scene(panels):
    """face_bosses' scene of every panel: what a boss is told free against."""
    from tools.render import face_bosses as fbs
    every = list(panels)
    tris, of = fbs._corners(panels, every)  # pyright: ignore[reportPrivateUsage]
    return {'panels': panels, 'every': every, 'all_tris': tris, 'all_of': of, 'middle': tris.mean(1)}


def _under(sc, at, way, size, parts):
    """(the printed part the screw sits in, the part its thread goes into, how far down the ring the first lies's
    underside ends and the second begins, mm) of the screw at `at` going in along `way`, its ring the boss `size`
    wide; None where its own part is no printed part of `parts`, (part, None, why) where nothing printed lies under."""
    from tools.render import face_bosses as fbs
    ring = fbs._ring(at, -way, size[3])  # pyright: ignore[reportPrivateUsage]
    hit = fbs.struck(ring, way, sc['all_tris'])
    hit[hit > fbs._OUT_MM + fbs.REACH_MM] = np.inf  # pyright: ignore[reportPrivateUsage]
    met = np.isfinite(hit.min(1))
    if not met.any():
        return None
    owner = sc['every'][int(sc['all_of'][collections.Counter(hit.argmin(1)[met].tolist()).most_common(1)[0][0]])]
    if owner not in parts:
        return None
    mine = sc['all_of'] == sc['every'].index(owner)
    seat = hit[:, mine].min(1)
    own = np.where(mine[None, :] & (hit <= seat[:, None] + fbs._SKIN_MM), hit, -np.inf).max(1)  # pyright: ignore[reportPrivateUsage]
    open_ = np.isin(np.array(sc['every'])[sc['all_of']], parts) & ~mine
    other = np.where(open_[None, :] & (hit >= seat[:, None]), hit, np.inf)
    first, which = other.min(1), sc['all_of'][other.argmin(1)]
    if np.isfinite(first).mean() < fbs.FOUND:
        return owner, None, 'no printed part under it within %.0f mm: the screw clamps nothing' % fbs.REACH_MM
    base = sc['every'][int(collections.Counter(which[np.isfinite(first)].tolist()).most_common(1)[0][0])]
    near = float(first[np.isfinite(first) & (which == sc['every'].index(base))].max())
    return owner, base, (float(own[np.isfinite(own)].max()), near)


def _made(sc, at, way, size, seat):
    """(the boss's solid, its triangles m, its kind, its insert's bore) under the screw: `seat` _under()'s, or None
    where the boss crosses a part but the two the screw joins."""
    import cadquery as cq

    from tools.render import face_bosses as fbs
    owner, base, (top, near) = seat
    start = at - way * fbs._OUT_MM  # pyright: ignore[reportPrivateUsage]
    bore, deep, _short, wide = size
    if near > top:
        tall, top_at = near - top, start + way * top
        body, kind = fbs.solid(top_at + way * tall, -way, tall, size), 'posts'
    else:
        top_at, axis = start + way * near, cq.Vector(*way)
        body = cq.Solid.makeCylinder(0.5 * wide, deep + fbs.FLOOR_MM, cq.Vector(*top_at), axis).cut(
            cq.Solid.makeCylinder(0.5 * bore, deep, cq.Vector(*top_at), axis))
        kind = 'pockets'
    tris = fbs._free(sc, body, base, [owner], top_at)  # pyright: ignore[reportPrivateUsage]
    return None if tris is None else (body, tris, kind, [*map(float, top_at), *map(float, way), bore, deep])


#: A hex nut by the screw's size: its width across the flats and its height, mm; known(form: ISO 4032's M2 and M3).
NUTS = {'M2': (4.0, 1.6), 'M3': (5.5, 2.4)}


def _inserted(sc, at, way, spec, parts):
    """(the boss _made() stands, the seat _under() tells, the insert's size) of the first insert of
    face_bosses.INSERTS, then TAPPED, that stands into the part under the screw; the boss and size None where none."""
    from tools.render import face_bosses as fbs
    seat = None
    for size in (fbs.INSERTS[spec], fbs.TAPPED[spec]):
        seat = _under(sc, at, way, size, parts)
        if seat is None or seat[1] is None:
            return None, seat, None
        made = _made(sc, at, way, size, seat)
        if made is not None:
            return made, seat, size
    return None, seat, None


def _slid(sc, at, way, spec, parts, seat):
    """(boss, seat, size, the move mm) of the screw moved along its own part as face_bosses moves one, SLIDE_MM at
    a time to half its insert's boss wide, every way about its axis, nearest first, its thread still into the
    same part as where it sits (a part it would newly reach may move against its own); None where none stands."""
    from tools.render import face_bosses as fbs
    for reach in np.arange(fbs.SLIDE_MM, 0.5 * fbs.INSERTS[spec][3] + 1e-9, fbs.SLIDE_MM):
        for there in fbs._ring(at, -way, 2.0 * reach) + way * fbs._OUT_MM:  # pyright: ignore[reportPrivateUsage]
            made, now, size = _inserted(sc, there, way, spec, parts)
            if made is not None and now is not None and now[:2] == seat[:2]:
                return made, now, size, there - at
    return None


def _cosmetic(sc, at, way, spec, owner):
    """A screw that clamps nothing held where it sits: ('blind', the insert's bore in its own part, None) where the
    part runs deep enough along the axis for the insert under the head's seat, else ('nuts', None, a nut's solid)
    on its tail where the tail reaches the nut's height past the part and the nut lies free; None where neither."""
    import cadquery as cq

    from tools.render import face_bosses as fbs, face_honeycomb as fh, face_prints
    bore, deep, _short, wide = fbs.INSERTS[spec]
    start, sink = at - way * fbs._OUT_MM, 1e3 * fh.SEAT_M  # pyright: ignore[reportPrivateUsage]
    mine = sc['all_of'] == sc['every'].index(owner)
    hit = np.sort(fbs.struck(fbs._ring(at, -way, wide), way, sc['all_tris'][mine]), axis=1)  # pyright: ignore[reportPrivateUsage]
    thick = float(np.median(hit[:, 1] - hit[:, 0])) if np.isfinite(hit[:, :2]).all() else 0.0
    if thick >= sink + deep + fbs.FLOOR_MM:
        return 'blind', [*map(float, start + way * (float(np.median(hit[:, 0])) + sink)), *map(float, way), bore, deep], None
    flats, tall = NUTS[spec]
    if face_prints.SCREWS[spec][3] - sink - thick < tall:
        return None
    back = start + way * (float(np.median(hit[:, 0])) + thick)
    side = np.cross(way, [1.0, 0.0, 0.0] if abs(way[0]) < fbs.ALONG_X else [0.0, 1.0, 0.0])
    plane = cq.Plane(origin=cq.Vector(*map(float, back)), xDir=cq.Vector(*map(float, side / np.linalg.norm(side))), normal=cq.Vector(*map(float, way)))
    nut = cq.Workplane(plane).polygon(6, flats / np.cos(np.pi / 6.0)).extrude(tall).val()
    return None if fbs._free(sc, nut, owner, [owner], back) is None else ('nuts', None, nut)  # pyright: ignore[reportPrivateUsage]


def _fastened(sc, at, way, spec, parts):
    """How the screw at `at` is held: ('boss', boss, seat, size, its move mm or None), ('held', _cosmetic()'s, its
    part), ('left', its part, why), or None where it sits in no printed part of `parts`."""
    made, seat, size = _inserted(sc, at, way, spec, parts)
    if seat is None:
        return None
    if made is not None:
        return 'boss', made, seat, size, None
    if seat[1] is not None:
        found = _slid(sc, at, way, spec, parts, seat)
        return ('boss', *found) if found is not None else ('left', seat[0], 'every boss into %s crosses another part' % seat[1])
    held = _cosmetic(sc, at, way, spec, seat[0])
    return ('held', held, seat[0]) if held is not None else ('left', seat[0], str(seat[2]) + ', and no insert or nut holds it')


def laid(panels, spots, groups):
    """({part: [(tri, colour)] of the bosses grown on it, m}, the bosses' CAD solids mm, the nuts' solids mm,
    {'stood', 'posts', 'pockets', 'tapped', 'blind', 'nuts': how many screws are held each way, 'on': {part: bosses
    on it}, 'left': {screw index: {'panel', 'why'}}, 'into': {part: the inserts' bores cut into it, face_bosses'
    form}, 'moved': {screw index: its move along its part, mm}, 'hardware': {item: how many}}) of the screws `spots`
    ((point m, way out, size)) seated in a printed part of the frame or the neck (printed()): each given the insert
    of face_bosses.INSERTS, else of TAPPED, in the part its thread goes into (_fastened); one that clamps nothing is
    held where it sits (_cosmetic)."""
    from tools.render import face_bosses as fbs
    sc, parts = _scene(panels), printed(panels, groups)
    grown: dict[str, list[Any]] = {}
    solids, nuts, left, on, into, moved, ware, done = [], [], {}, {}, {}, {}, {}, np.zeros((0, 3))
    kinds = {'posts': 0, 'pockets': 0, 'tapped': 0, 'blind': 0, 'nuts': 0}
    for k, (point, out, spec) in enumerate(spots):
        at, way = np.asarray(point, float) * 1e3, -np.asarray(out, float) / np.linalg.norm(out)
        if len(done) and float(np.linalg.norm(done - at, axis=1).min()) < 0.5 * fbs.INSERTS[spec][0]:
            continue
        done = np.vstack([done, at])
        how = _fastened(sc, at, way, spec, parts)
        if how is None:
            continue
        if how[0] == 'left':
            left[k] = {'panel': how[1], 'why': how[2]}
            continue
        if how[0] == 'held':
            (kind, bore, nut), part = how[1], how[2]
            into.setdefault(part, []).extend([bore] if bore is not None else [])
            nuts += [nut] if nut is not None else []
            kinds[kind] += 1
            item = 'hex nut %s' % spec if nut is not None else 'heat-set insert %s, %.1f mm' % (spec, fbs.INSERTS[spec][1])
            ware[item] = ware.get(item, 0) + 1
            continue
        how_: Any = how
        (body, tris, kind, bore), seat, size, shift = how_[1:]
        base = str(seat[1])
        solids.append(body)
        grown.setdefault(base, []).extend((t, panels[base][0][0][1]) for t, _c in tris)
        into.setdefault(base, []).append(bore)
        on[base] = on.get(base, 0) + 1
        kinds['tapped' if size is fbs.TAPPED[spec] else kind] += 1
        if size is not fbs.TAPPED[spec]:
            ware['heat-set insert %s, %.1f mm' % (spec, size[1])] = ware.get('heat-set insert %s, %.1f mm' % (spec, size[1]), 0) + 1
        moved.update({k: [float(q) for q in shift]} if shift is not None else {})
    return grown, solids, nuts, {'stood': len(solids), **kinds, 'on': on, 'left': left, 'into': into, 'moved': moved, 'hardware': ware}
