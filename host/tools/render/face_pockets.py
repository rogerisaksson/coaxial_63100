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


def laid(panels, spots, groups):
    """({part: [(tri, colour)] of the bosses grown on it, m}, the bosses' CAD solids mm, {'stood', 'posts',
    'pockets', 'tapped': as face_bosses tells them, 'on': {part: bosses on it}, 'left': {screw index: {'panel',
    'why'}}, 'into': {part: the inserts' bores cut into it, face_bosses' form}}) of the screws `spots` ((point m,
    way out, size)) seated in a printed part of the frame or the neck (printed()), each given the insert of
    face_bosses.INSERTS, else of TAPPED, in the part its thread goes into."""
    from tools.render import face_bosses as fbs
    sc, parts = _scene(panels), printed(panels, groups)
    grown: dict[str, list[Any]] = {}
    solids, left, on, into, done = [], {}, {}, {}, np.zeros((0, 3))
    kinds = {'posts': 0, 'pockets': 0, 'tapped': 0}
    for k, (point, out, spec) in enumerate(spots):
        at, way = np.asarray(point, float) * 1e3, -np.asarray(out, float) / np.linalg.norm(out)
        if len(done) and float(np.linalg.norm(done - at, axis=1).min()) < 0.5 * fbs.INSERTS[spec][0]:
            continue
        done = np.vstack([done, at])
        made, why, owner = None, '', None
        for size in (fbs.INSERTS[spec], fbs.TAPPED[spec]):
            seat = _under(sc, at, way, size, parts)
            if seat is None or seat[1] is None:
                owner, why = (None, '') if seat is None else (seat[0], str(seat[2]))
                break
            owner, made = seat[0], _made(sc, at, way, size, seat)
            if made is not None:
                kinds['tapped'] += size is fbs.TAPPED[spec]
                break
            why = 'every boss into %s crosses another part' % seat[1]
        if made is None:
            left.update({k: {'panel': owner, 'why': why}} if owner is not None else {})
            continue
        body, tris, kind, bore = made
        base = str(seat[1]) if seat is not None else ''
        solids.append(body)
        grown.setdefault(base, []).extend((t, panels[base][0][0][1]) for t, _c in tris)
        into.setdefault(base, []).append(bore)
        on[base] = on.get(base, 0) + 1
        kinds[kind] += 1
    return grown, solids, {'stood': len(solids), **kinds, 'on': on, 'left': left, 'into': into}
