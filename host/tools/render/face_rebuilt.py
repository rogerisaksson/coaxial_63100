"""robot_face_1's pictures to printable plates in one run: fitted, moved, checked, laid.

    python -X utf8 -m tools.render.face_rebuilt --ref-dir DIR --out DIR [--printer NAME] [--pinned-camera] [--jobs N]

No hand enters between the pictures and the plates: the 3/4 picture's camera too is solved from the screws found in
the pictures (face_found); --pinned-camera casts it through face_ray's preset instead, read by hand. The head as modelled is strewn with points and the points are
moved to the pictures' outlines, the same on both sides of the head (face_warp.fitted, mirrored): the fit's fields
are the reconstruction. The printed panels, closed solids each, follow those fields corner by corner, so every panel
stays the closed solid it was, and yield where the frame stands in the way (yielding); the frame the shell is screwed to (structure, mechanisms, bought electronics:
sorted_panels) stays where it is. The moved panels are then checked: none turned inside out, none crossing the frame
or the other shell more than the head as built does. Where the neck's panels fail, the neck is left as built and said so; where the head's fail,
nothing is written. Under every screw of the head's shell a boss is stood on the frame
(face_bosses), so the mounts follow the shell. What passes is exported as face_prints does the head as built: a .stl a panel, the assembly, and
the plates of the printer named (its bed, its kept corner, its overhang; the default an enclosed printer with a
heated chamber), and a STEP file a panel beside the bosses' own. The shell's panels are drawn as CAD solids from what
the moved triangles measure (face_solids: fitted surfaces trimmed by the outline, a ruled rim, seats bored), and the
kit is printed from those solids' own faces; a body that is no plate is told by its flat faces (cad.sewn).
"""
import argparse
import json
import pathlib
from typing import Any

import numpy as np

#: The printer the plates are laid for unless another is named (face_printers.PRINTERS).
PRINTER = 'enclosed_256'
#: The panels no fit moves: the frame the shell is screwed to. Material groups (face_printers.GROUP_MATERIALS) of the
#: structure and of the bought electronics, and the parts of names that mark a mechanism or a carrier among the rest.
FRAME_GROUPS = ('carbon_structural', 'electronic_oled')
FRAME_PARTS = ('eyelid', 'brow_hood', 'vertebra', 'hose', 'conduit', 'pillar', 'xbrace', 'yoke')
#: The room a moved shell keeps to the frame (the pictures' mm, 1.292 of the print's: face_ray.SCALE_M; where the head as built keeps less, that) and how densely the frame
#: is strewn to measure the room (points a square mm). A corner's move is tried in steps no longer than the room.
GAP_MM, FRAME_PER_MM2 = 1.0, 1.0
#: The fit kept and the run's report, in the run's folder; the shares a spread is told at (median, ninth decile, most).
FIELDS, REPORT, SPREAD = 'fields.npz', 'rebuilt.json', (50, 90, 100)
#: What is told of the 3/4 camera solved from the screws found in the pictures (face_cast.MASTER's picture).
TOLD = ('pairs', 'twins', 'rms_px', 'turn_deg', 'from_below_deg', 'roll_deg', 'sigma_deg', 'preset_drift_px')
#: The bosses' own STEP file, CAD solids, beside the panels' in the run's step folder.
BOSSES = 'bosses.step'


def sorted_panels(panels, neck):
    """{'head': the shell's panels of the head, 'neck': the shell's of the neck (`neck` names the neck's panels),
    'frame': the panels that stay (FRAME_GROUPS, FRAME_PARTS)} of `panels` as assembled_panels returns them."""
    frame = [n for n, (_t, g) in panels.items() if g in FRAME_GROUPS or any(part in n for part in FRAME_PARTS)]
    return {'head': [n for n in panels if n not in frame and n not in neck], 'neck': [n for n in panels if n not in frame and n in neck],
            'frame': frame}


def _frame():
    """(offset m, scale m a mm) between the torso's frame, the panels', and the true mm the fields are laid in."""
    from tools.render import face_laid as fl, face_ray as fr
    return np.asarray(fr.ORIGIN_HEAD_M, float) + np.asarray(fl.anchors()[2], float), float(fr.SCALE_M)


def pictures(ref_dir, found=True):
    """(face_cast.pictures of `ref_dir`, with `found` the 3/4 picture's camera the one solved from the screws found
    in the pictures (face_found); what that solve told, or why the camera is the preset's)."""
    from tools.render import face_cast, face_found
    shots = face_cast.pictures(ref_dir)
    if not found:
        return shots, {'preset': 'as pinned'}
    try:
        cam = face_found.camera(shots['FRONT'][1], shots[face_cast.MASTER][1])
    except ValueError as err:
        return shots, {'preset': str(err)}
    ways = ('pos', 'right', 'up', 'fwd')
    shots[face_cast.MASTER] = (dict(shots[face_cast.MASTER][0], **{k: cam[k] for k in ways}), shots[face_cast.MASTER][1])
    return shots, {k: v for k, v in cam.items() if k in TOLD}


def fields(ref_dir, master, found=True):
    """(the fit's fields, what the fit did) of robot_face_1's pictures in `ref_dir`: the head as modelled moved to
    their outlines, alike on both sides, `master` holding what it shows."""
    from tools.render import face_points, face_warp
    shots = pictures(ref_dir, found)[0]
    surf = face_points.surface([c for c, _p in shots.values()])
    _moved, told, grids = face_warp.fitted(surf, shots, master, mirror=True)
    return grids, told


def kept(grids, told, path):
    """The fit's fields and what the fit did written to `path` (.npz): the reconstruction itself, laid on any point
    again by face_warp.shifted without a fit."""
    np.savez_compressed(path, told=json.dumps(told), **{'low%02d' % k: low for k, (low, _m) in enumerate(grids)},
                        **{'move%02d' % k: move for k, (_l, move) in enumerate(grids)})


def read(path):
    """(the fields, what the fit did) kept at `path` by kept()."""
    with np.load(path) as z:
        n = sum(k.startswith('low') for k in z.files)
        return [(z['low%02d' % k], z['move%02d' % k]) for k in range(n)], json.loads(str(z['told']))


def follower(grids, yields=None):
    """The move of the fit as a function of points in the torso's frame (n, 3 m): face_warp.shifted through the
    fields `grids`, each point's move times what `yields` ((corner, grid of shares, cell mm) of yielding()) leaves
    of it there."""
    from scipy import ndimage

    from tools.render import face_warp
    off, scale = _frame()

    def follow(points):
        at = (np.asarray(points, float).reshape(-1, 3) - off) / scale
        move = face_warp.shifted(at, grids) - at
        if yields is not None:
            low, share, cell = yields
            move *= ndimage.map_coordinates(share, ((at - low) / cell).T, order=1, mode='constant', cval=1.0)[:, None]
        return (at + move) * scale + off
    return follow


def yielding(panels, shell, frame, follow):
    """(corner, grid of shares, cell mm): how much of the fit's move the frame leaves the shell, over the head. A
    corner of the panels `shell` may come no nearer the panels `frame` than GAP_MM, or than the head as built has
    it where that is nearer still; the share of its move (tried in steps of GAP_MM) that keeps to this is laid on a grid,
    and every cell takes the least share within the fit's reach of it, so that neighbouring panels yield together
    and their seams stay."""
    from scipy import ndimage
    from scipy.spatial import KDTree

    from tools.render import face_points, face_warp
    off, scale = _frame()
    mm = lambda names: (np.array([t for n in names for t, _c in panels[n][0]], float) - off) / scale  # noqa: E731
    rigid = KDTree(face_points.sampled(mm(frame), np.zeros(sum(len(panels[n][0]) for n in frame), int), ['frame'], FRAME_PER_MM2)['pts'])
    at = mm(shell).reshape(-1, 3)
    move = (follow(at * scale + off) - off) / scale - at
    need, share = np.minimum(rigid.query(at)[0], GAP_MM), np.ones(len(at))
    free = np.ones(len(at), bool)
    steps = max(1, int(np.ceil(float(np.linalg.norm(move, axis=1).max()) / GAP_MM)))
    for k in range(1, steps + 1):
        free &= rigid.query(at + move * (k / steps))[0] >= need - 1e-9
        share = np.where(free, k / steps, share if k > 1 else 0.0)
    share = np.where(free, 1.0, share)
    cell, reach = face_warp.CELL_MM, face_warp.REACH_MM
    low = at.min(0) - reach
    shape = tuple(int(n) for n in np.ceil((at.max(0) + reach - low) / cell) + 1)
    grid = np.ones(int(np.prod(shape)))
    np.minimum.at(grid, np.ravel_multi_index(tuple(np.rint((at - low) / cell).astype(np.int64).T), shape), share)
    return low, ndimage.minimum_filter(grid.reshape(shape), 2 * int(np.ceil(reach / cell)) + 1), cell


def moved(panels, spots, follow, keep=()):
    """(panels, spots) as face_prints.assembled_panels returns them, every corner and every screw's spot moved by
    `follow` (follower()); the panels named in `keep` and the screws on them stay."""
    scale = _frame()[1]
    out = {}
    for name, (tris, group) in panels.items():
        if name in keep or not tris:
            out[name] = (tris, group)
            continue
        corners = follow(np.array([t for t, _c in tris], float)).reshape(-1, 3, 3)
        out[name] = ([(corners[k], c) for k, (_t, c) in enumerate(tris)], group)
    held = np.array([t for name in keep for t, _c in panels[name][0]], float).reshape(-1, 3)
    free = np.array([t for name in panels if name not in keep for t, _c in panels[name][0]], float).reshape(-1, 3)
    placed = []
    for pt, nrm, spec in spots:
        to = lambda cloud: float(np.linalg.norm(cloud - np.asarray(pt, float), axis=1).min()) if len(cloud) else np.inf  # noqa: E731
        placed.append((tuple(np.asarray(pt, float) if to(held) < min(to(free), 2.0 * scale) else follow(pt)[0]), nrm, spec))
    return out, placed


def apart(panels, shots):
    """{view: how far the outline of `panels` lies off the picture's over the head's rows (pixels the two part on,
    % of the picture's head there)}: the panels strewn and seen through the cameras of `shots`."""
    from tools.render import face_pixels, face_points, face_warp
    off, scale = _frame()
    tris = (np.array([t for ts, _g in panels.values() for t, _c in ts], float) - off) / scale
    cams = [c for c, _p in shots.values()]
    px = max(c['focal_px'] / c['reach'] for c in cams)
    pts = face_points.sampled(tris, np.zeros(len(tris), int), ['head'], face_points.PER_PX * px * px)['pts']
    out = {}
    for view, (cam, rgba) in shots.items():
        rows = slice(0, int(round(face_pixels.HEAD_ROWS * cam['h'])))
        head, ours = (np.asarray(rgba)[..., 3] > 127)[rows], face_warp.outline(cam, pts)[0][rows]
        out[view] = round(100.0 * float((head ^ ours).sum()) / max(1, int(head.sum())), 3)
    return out


def _normals(tris):
    t = np.array([t for t, _c in tris], float)
    return np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])


def checked(built, shaped, groups):
    """{'turned': {panel: triangles of it turned over by the move}, 'crossing': {pair: [triangle pairs crossing as
    built, after]} for every pair of `groups` ({name: panel names}), 'ok': {group: nothing of it turned and none
    of its pairs crossing more than as built}}."""
    from tools.render import clips
    turned = {}
    for name, (tris, _g) in shaped.items():
        if not tris:
            continue
        flips = int((np.einsum('ij,ij->i', _normals(built[name][0]), _normals(tris)) < 0.0).sum())
        if flips:
            turned[name] = flips
    of = lambda panels, names: [tc for n in names for tc in panels[n][0]]  # noqa: E731
    crossing, names = {}, list(groups)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            crossing[a + '|' + b] = [int(clips.crossed(of(built, groups[a]), of(built, groups[b]))),
                                     int(clips.crossed(of(shaped, groups[a]), of(shaped, groups[b])))]
    ok = {g: not any(n in turned for n in groups[g]) and all(now <= was for pair, (was, now) in crossing.items() if g in pair.split('|'))
          for g in names}
    return {'turned': turned, 'crossing': crossing, 'ok': ok}


def solid(panels, shell, out, jobs):
    """The panels as solids, a STEP file each in `out`/step (mm, the print's frame of the assembly, z up): the
    shell's panels drawn as CAD plates where they are plates (face_solids). ({panel: face_solids' telling},
    `panels` with every panel a plate was drawn of told by its solids' own faces, in its commonest tone)."""
    from tools.render import face_prints, face_solids
    flat = {name: np.array([t for t, _c in face_prints._to_zup_mm(tris)], float) for name, (tris, _g) in panels.items() if tris}  # pyright: ignore[reportPrivateUsage]
    told, meshes = face_solids.written(flat, set(shell), pathlib.Path(out) / 'step', jobs)
    drawn = dict(panels)
    for name, mesh in meshes.items():
        tones = [c for _t, c in panels[name][0]]
        up = 1e-3 * np.stack([mesh[:, :, 0], mesh[:, :, 2], -mesh[:, :, 1]], axis=2)
        drawn[name] = ([(t, max(set(tones), key=tones.count)) for t in up], panels[name][1])
    return told, drawn


def reseated(panels, spots, moved):
    """(panels, spots) as face_prints.assembled_panels returns them, every screw face_bosses moved along its panel
    (`moved`: {spot's index: mm}) moved there: its spot, a spot told at the same place, and its seat in the panel
    (the closed body of the panel's triangles nearest the spot that face_plates tells as a seat)."""
    from tools.render import face_bosses, face_plates
    panels, spots = dict(panels), list(spots)
    for k, shift in moved.items():
        was, by, size = np.asarray(spots[int(k)][0], float), 1e-3 * np.asarray(shift, float), spots[int(k)][2]
        same = 1e-3 * (0.5 * face_bosses.INSERTS[size][0])         # within the insert's bore: the same screw told twice, m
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


def _kit(shaped, placed, groups, out, printer, jobs) -> dict[str, Any]:
    """The bosses stood, the solids drawn and the kit written of the panels `shaped`: {'bosses', 'solids', 'kit'}
    as run() tells them."""
    from tools.render import cad, face_bosses, face_prints
    grown, bosses, stood = face_bosses.laid(shaped, placed, groups)
    shaped, placed = reseated(shaped, placed, stood['moved'])
    told, drawn = solid(shaped, groups['head'] + groups['neck'], out, jobs)
    mounted = {n: (ts + grown.get(n, []), g) for n, (ts, g) in drawn.items()}
    kit = face_prints.build_all(out, printer=printer, jobs=jobs, shaped=(mounted, placed))
    if bosses:
        cad.stepped(bosses, str(pathlib.Path(out) / 'step' / BOSSES))
    return {'bosses': stood, 'solids': told, 'kit': kit}


def run(ref_dir, out, printer=PRINTER, jobs=12, master='PERSP', fitted=None, found=True) -> dict[str, Any]:
    """The whole run (the fit read from the file `fitted` where one is given, else made and kept as fields.npz in
    `out`); rebuilt.json in `out` and its contents: {'camera': pictures()'s telling of the 3/4 camera, 'fit': what the fit did, 'checked': checked(),
    'neck': 'moved' or 'as built', 'written': whether a kit was written, 'follows_pct': the share of the fit's move the head's shell keeps
    where the frame lets it, 'apart': apart() of the head as built and as rebuilt, 'panels': how many panels a group
    (sorted_panels), 'screws_mm': how far the fit moves the screws' spots off the frame's own (median, ninth decile,
    most), which the bosses stood under them follow, 'bosses': face_bosses.laid's telling of the bosses stood under the shell's
    screws and of the screws left without, 'kit': face_prints.build_all's summary,
    'solids': solid()'s telling of the STEP solid a panel}. Every length told is the print's own mm."""
    from tools.render import face_cranium, face_prints
    out = pathlib.Path(out)
    out.mkdir(parents=True, exist_ok=True)
    if fitted:
        grids, fit = read(fitted)
    else:
        grids, fit = fields(ref_dir, master, found)
        kept(grids, fit, out / FIELDS)
    built, spots = face_prints.assembled_panels(screw_free=True)
    groups = sorted_panels(built, [n for n in face_cranium.neck_armor_panels() if n in built])
    follow = follower(grids, yielding(built, groups['head'] + groups['neck'], groups['frame'], follower(grids)))
    shaped, placed = moved(built, spots, follow, keep=groups['frame'])
    seen, neck = checked(built, shaped, groups), 'moved'
    if not seen['ok']['neck'] and seen['ok']['head']:
        shaped, placed = moved(built, spots, follow, keep=groups['frame'] + groups['neck'])
        seen, neck = checked(built, shaped, groups), 'as built'
    far = 1e3 * np.linalg.norm(np.array([p for p, _n, _s in placed], float) - np.array([p for p, _n, _s in spots], float), axis=1)
    free = moved(built, spots, follower(grids), keep=groups['frame'] + (groups['neck'] if neck == 'as built' else []))[0]
    span = lambda a: float(sum(np.linalg.norm(np.array([t for t, _c in a[n][0]], float) - np.array([t for t, _c in built[n][0]], float), axis=2).sum()  # noqa: E731
                               for n in groups['head']))
    shots, camera = pictures(ref_dir, found)
    moves: Any = fit['moved_mm']
    fit = dict(fit, moved_mm={k: [round(1e3 * _frame()[1] * float(q), 2) for q in v] for k, v in moves.items()})
    res: dict[str, Any] = {'camera': camera, 'fit': fit, 'checked': seen, 'neck': neck, 'written': all(seen['ok'].values()),
                           'follows_pct': round(100.0 * span(shaped) / max(span(free), 1e-12), 1),
                           'apart': {'built': apart(built, shots), 'rebuilt': apart(shaped, shots)},
                           'panels': {g: len(n) for g, n in groups.items()},
                           'screws_mm': [round(float(q), 2) for q in np.percentile(far, SPREAD)]}
    if res['written']:
        res.update(_kit(shaped, placed, groups, out, printer, jobs))
    (out / REPORT).write_text(json.dumps(res, indent=1, default=str), encoding='utf-8')
    return res


def _fit_said(res):
    """The fit, the checks and the moves of the run's telling `res` printed."""
    print('the 3/4 camera: %s' % res['camera'])
    print('fitted in %d rounds; outlines apart %%: %s' % (res['fit']['rounds'], ', '.join('%s %.2f -> %.2f' % (v, a, b) for v, (a, b) in res['fit']['misfit'].items())))
    print('checked: %s; neck %s; turned %s; crossing (as built, after) %s' % (res['checked']['ok'], res['neck'], res['checked']['turned'] or 'none',
                                                                             {k: v for k, v in res['checked']['crossing'].items() if any(v)} or 'none'))
    print("the head's shell follows %.1f %% of the fit; its outline off the pictures' over the head %%: %s" % (res['follows_pct'], ', '.join(
        '%s %.2f -> %.2f' % (v, res['apart']['built'][v], res['apart']['rebuilt'][v]) for v in res['apart']['built'])))
    print("panels %s; the screws' spots move %s mm with the shell (median, ninth decile, most)" % (res['panels'], res['screws_mm']))


def _said(res):
    """The run's telling `res` printed; 1 where nothing was written or a screw of the shell is left without a boss."""
    _fit_said(res)
    if not res['written']:
        print("nothing written: the head's panels do not pass")
        return 1
    told = res['bosses']
    print("bosses under the shell's screws: %d stood (%d posts, %d on struts, %d of those with the short insert, %d with the screw cut into the print), "
          '%s mm long (least, median, most); %d of the %d screws in the shell left without; moved along their panels to where a boss stands: %s'
          % (told['stood'], told['posts'], told['struts'] + told['short'], told['short'], told['tapped'], told['tall_mm'], len(told['left']), told['stood'] + len(told['left']),
             {k: round(float(np.linalg.norm(v)), 2) for k, v in told['moved'].items()} or 'none'))
    kit = res['kit']
    print('%d panels, %d left open, %d plates, %.1f g, %.1f h; over the bed: %s' % (kit['panel_count'], len(kit['open_edge_panels']), kit['plate_count'],
                                                                                 kit['total_mass_g'], kit['total_print_hours'], kit['over_bounds'] or 'none'))
    made = res['solids'].values()
    print('STEP: %d panels drawn as CAD plates (%d seats bored; their meshes %.2f mm off the plates at the 99th share, at the most), '
          '%d bodies told by flat faces, %d bodies no solid' % (sum(1 for m in made if m['plates']), sum(m['bores'] for m in made),
                                                               max((m['off_mm'][1] for m in made if m['off_mm']), default=0.0),
                                                               sum(m['faceted'] for m in made), sum(m['left'] for m in made)))
    return 1 if told['left'] else 0



def main(argv=None):
    """Rebuild the head from robot_face_1's pictures and lay its plates; exit 1 where nothing could be written or a
    screw of the shell is left without a boss."""
    from tools.dev import background
    from tools.render import face_printers
    ap = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    ap.add_argument('--ref-dir', required=True, help="robot_face_1's reference pictures")
    ap.add_argument('--out', required=True, help='where the kit and rebuilt.json are written')
    ap.add_argument('--printer', default=PRINTER, choices=sorted(face_printers.PRINTERS), help='the printer the plates are laid for')
    ap.add_argument('--jobs', type=int, default=12, help='processes the panels are turned, checked and sewn in')
    ap.add_argument('--fields', help='fields.npz of an earlier run: its fit is laid again, no pictures read')
    ap.add_argument('--pinned-camera', action='store_true', help="cast the 3/4 picture through face_ray's preset, read by hand, not the camera solved from the screws found")
    args = ap.parse_args(argv)
    background.guarded()                                 # ended before the desk runs out of memory
    res = run(args.ref_dir, args.out, args.printer, args.jobs, fitted=args.fields, found=not args.pinned_camera)
    return _said(res)

if __name__ == '__main__':
    raise SystemExit(main())
