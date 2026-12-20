"""robot_face_1's pictures cast back onto the head: each pixel to the surface point its ray meets.

The other face tools lay the head into the pictures and compare there. Here the pictures go the other way: the head's
surface is strewn with points, each point finds its pixel in every camera that sees it (a depth buffer of the points
themselves tells which), and takes that pixel's colour and class. Three readings come of it. The head painted with
robot_face_1 (paint), seen again through the four cameras and through one no picture was taken from (the 3/4 camera
mirrored; a point no picture shows takes its twin's paint across the midplane): where the head's shape is robot_face_1's the paint lies as in the pictures, where it is not the paint
smears. How far two pictures disagree on the same surface point (face_sweep.apart). And how deep each plate would have to stand
for two pictures to agree on it (face_sweep.sweep): a plate's points carry the front picture's classes along the front rays, and
the depth at which the second picture shows the same classes there (the plate's pixels and the gap round it, lifted) is the depth robot_face_1's plate stands at.
`python -m tools.render.face_cast --ref-dir DIR --out DIR` writes the pictures and prints the plates' depths.
"""
import argparse
import json
import pathlib
from typing import Any

import numpy as np
from PIL import Image
from scipy import ndimage

from tools.render.face_points import cast, camera, cells, rays, seen, surface, visible
from tools.render.face_sweep import PAIRS, apart, plates, sweep

#: The colours the painted head is shown in, by the shade of its paint (SHADES): a shade named here is shown in
#: that colour, its shading kept; a shade left out is shown as painted.
COLOURS: dict[str, tuple[int, int, int]] = {}
#: The master picture: where its camera sees a point, no other picture paints it.
MASTER = 'PERSP'
#: How far a channel of a repainted pixel may lie off the picture's before the pixel counts as off (of 255).
TOL = 16
#: The colour of a point no picture shows.
UNSEEN = (255, 0, 255)
#: The head seen by the 3/4 camera mirrored, which no picture shows, and what was measured.
MIRROR_PNG, CAST_JSON = 'cast_mirror.png', 'cast.json'


def paint(casts, first=()):
    """(each point's colour: that of the first picture of `first` showing the point, else its other pictures'
    colours, each weighed by how squarely its camera sees the point, squared; which points any picture shows)."""
    n = len(next(iter(casts.values()))['w'])
    num, den = np.zeros((n, 3)), np.zeros(n)
    for view, c in casts.items():
        if view not in first:
            w = c['w'].astype(np.float64) ** 2
            num, den = num + w[:, None] * c['rgb'], den + w
    rgb, shown = np.rint(num / np.maximum(den, 1e-12)[:, None]).astype(np.uint8), den > 0.0
    for view in [v for v in first if v in casts][::-1]:
        rgb, shown = np.where(casts[view]['vis'][:, None], casts[view]['rgb'], rgb), shown | casts[view]['vis']
    return rgb, shown


#: The classes of the paint a colour may be set for: the face's white, the armour's grey, the dark, the amber.
SHADES = ('white', 'grey', 'dark', 'amber')
_LUM = np.array([0.299, 0.587, 0.114])


def shades(rgb, split):
    """The index into SHADES of every colour of `rgb` (..., 3): face_pixels' amber and dark, the light parted at
    luminance `split` into the armour's grey below and the face's white from there."""
    from tools.render import face_pixels as fp
    cls = fp.colour_classes(rgb)
    return np.where(cls == fp.AMBER, 3, np.where(cls == fp.DARK, 2, np.where(np.asarray(rgb, float) @ _LUM >= split, 0, 1)))


def tones(rgb):
    """{'split': the luminance that parts the light colours of `rgb` (n, 3) into the two groups standing furthest
    apart for their spread (Otsu's), grey below and white above; shade name: the luminance the brightest tenth of
    that shade starts at, the tone its shading is read against (tinted)}."""
    from tools.render import face_pixels as fp
    lum = np.asarray(rgb, float) @ _LUM
    hist = np.bincount(np.rint(lum[fp.colour_classes(rgb) == fp.LIGHT]).astype(np.int64), minlength=256).astype(float)
    below, level = np.cumsum(hist), np.cumsum(hist * np.arange(256))
    above = below[-1] - below
    between = np.where((below > 0) & (above > 0), (level[-1] * below - level * below[-1]) ** 2 / np.maximum(below * above, 1.0), 0.0)
    out = {'split': float(np.argmax(between)) + 0.5}
    which = shades(rgb, out['split'])
    out.update({name: float(np.percentile(lum[which == k], 90.0)) for k, name in enumerate(SHADES) if (which == k).any()})
    return out


def tinted(rgb, colours, tone):
    """Colours `rgb` (..., 3) with every shade named in `colours` ({name of SHADES: (r, g, b)}) shown in that
    colour, as bright against it as the paint stands against the shade's own tone in `tone` (tones)."""
    out = np.asarray(rgb, float).copy()
    which, lum = shades(out, tone['split']), out @ _LUM
    for name, colour in colours.items():
        sel = which == SHADES.index(name)
        out[sel] = np.asarray(colour, float) * (lum[sel] / max(tone.get(name, 1.0), 1.0))[:, None]
    return np.clip(np.rint(out), 0, 255).astype(np.uint8)


def off(rgba, mine, rows):
    """How far the repainted picture `mine` lies off picture `rgba` over the picture's head pixels of row slice
    `rows`: {'off_pct': the share a channel of which lies more than TOL off or that are not covered, 'mae': the
    mean channel distance (of 255), 'bare_pct': the share not covered, 'spill_pct': pixels covered outside the
    picture's head, as a share of its head's}."""
    ref, own = np.asarray(rgba)[rows], np.asarray(mine)[rows]
    head, covered = ref[..., 3] > 127, own[..., 3] > 0
    n = max(1, int(head.sum()))
    d = np.abs(ref[..., :3].astype(np.int32) - own[..., :3])[head]
    return {'off_pct': round(100.0 * float(((d.max(1) > TOL) | ~covered[head]).sum()) / n, 3), 'mae': round(float(d.mean()), 3),
            'bare_pct': round(100.0 * float((~covered[head]).sum()) / n, 3), 'spill_pct': round(100.0 * float((covered & ~head).sum()) / n, 3)}


def _laid(cam, u, v, z, col):
    """The rgba picture of colours `col` at pixels (`u`, `v`), the nearest (least `z`) on top."""
    ok = (u >= 0) & (u < cam['w']) & (v >= 0) & (v < cam['h'])
    order = np.argsort(-z[ok], kind='stable')
    out = np.zeros((cam['h'], cam['w'], 4), np.uint8)
    out[v[ok][order], u[ok][order]] = np.c_[col[ok][order], np.full(int(ok.sum()), 255, np.uint8)]
    return out


def shot(cam, pts, rgb, painted=None, unseen=UNSEEN, sure=None):
    """The rgba picture `cam` takes of points `pts` coloured `rgb` (`unseen` where `painted` is False; not drawn
    with `unseen` None): each point the camera sees at its own pixel, the nearest on top (the points of `sure`
    are seen whatever stands about them and hide no other: pixels lifted from this camera's own picture); a pixel
    no point falls
    on that lies between pixels points do fall on (a gap of the strewing up to four pixels wide, closed; the head's
    rim is left as it stands) takes the nearest of the points falling within a pixel of it."""
    if sure is None:
        u, v, vis = visible(cam, pts)
    else:
        u, v, z = seen(cam, pts)
        vis = cells(cam, u, v, z)[0]
        vis[~sure] = visible(cam, pts[~sure])[2]
    col = np.asarray(rgb, np.uint8)
    if painted is not None:
        col = col if unseen is None else np.where(np.asarray(painted)[:, None], col, np.array(unseen, np.uint8))
        vis = vis & np.asarray(painted) if unseen is None else vis
    u, v, z, col = u[vis], v[vis], seen(cam, pts)[2][vis], col[vis]
    own = _laid(cam, np.rint(u).astype(np.int64), np.rint(v).astype(np.int64), z, col)
    us = np.concatenate([np.floor(u) + du for du in (0, 1) for _dv in (0, 1)]).astype(np.int64)
    vs = np.concatenate([np.floor(v) + dv for _du in (0, 1) for dv in (0, 1)]).astype(np.int64)
    about = _laid(cam, us, vs, np.tile(z, 4), np.tile(col, (4, 1)))
    hole = (own[..., 3] == 0) & ndimage.binary_closing(own[..., 3] > 0, np.ones((5, 5), bool))
    return np.where(hole[..., None], about, own)


def carved(surf, cam, rgba):
    """Surface `surf` without the points that fall on picture `rgba`'s background through `cam`: the picture shows
    nothing along those rays, so nothing of the head stands there (points outside the picture's frame are kept)."""
    u, v, z = seen(cam, surf['pts'])
    inside, cell = cells(cam, u, v, z)
    keep = ~(inside & (np.asarray(rgba)[..., 3].ravel()[cell] <= 127))
    return dict(surf, pts=surf['pts'][keep], nrm=surf['nrm'][keep], label=surf['label'][keep])


def filled(surf, vis, cam, rgba):
    """(points true mm, their colours) of picture `rgba`'s head pixels no point of `surf` that `cam` sees (`vis`)
    falls on: each lifted along its ray to the depth of the nearest pixel a seen point falls on (the
    nearest point there). Through `cam` no other point shows at such a pixel: shot draws them `sure`."""
    u, v, z = seen(cam, surf['pts'][vis])
    cell, size = cells(cam, u, v, z)[1], cam['w'] * cam['h']
    count, depth = np.bincount(cell, minlength=size), np.full(size, np.inf)
    np.minimum.at(depth, cell, z)
    at = np.asarray(ndimage.distance_transform_edt(count.reshape(cam['h'], cam['w']) == 0, return_distances=False, return_indices=True))
    depth = depth[(at[0] * cam['w'] + at[1]).ravel()]
    bare = np.nonzero((np.asarray(rgba)[..., 3].ravel() > 127) & (count == 0))[0]
    return cam['pos'] + rays(cam, bare) * depth[bare][:, None], np.asarray(rgba)[..., :3].reshape(-1, 3)[bare]


def pictures(ref_dir):
    """{view: (its camera, its rgba picture)} of robot_face_1's four pictures in `ref_dir`."""
    from tools.render import face_delta as fd
    shots = {}
    for view, preset, fn in fd.VIEWS:
        with Image.open(pathlib.Path(ref_dir) / fn) as im:
            shots[view] = (camera(preset), np.asarray(im.convert('RGBA')))
    return shots


def measure(ref_dir, out, master=MASTER, colours=None, unseen=UNSEEN, fit=True) -> dict[str, Any]:
    """cast_<view>.png (robot_face_1 | the head painted with its four pictures, through that picture's camera, the
    picture itself painting first, then `master`) and cast_mirror.png (the painted head through the 3/4 camera
    mirrored, a view no picture was taken from, `master` painting first) in `out`, the shades of `colours` (COLOURS
    without) shown in their colours and points no picture shows in `unseen` (None: not drawn). With `fit` the head's
    points are first moved to the pictures' outlines, `master` holding what it shows (face_warp.fitted, told under
    'warp'). The head is carved
    to `master`'s silhouette (carved) and `master`'s head pixels no point falls on are lifted to points (filled),
    drawn through `master`'s own camera alone: their depth is their neighbours', not seen.
    {'points', 'master', 'off': {view: {'head', 'neck': off() over those rows}} before any tint, 'carved_pct': the
    share of the strewn points carved away, 'lifted': points lifted, 'unseen_pct': the share of the points the four
    cameras see that no picture's head covers, 'mirrored_pct': the share of all points painted from their twin
    across the head's midplane alone (no picture shows the head's left side from the side), 'apart': {pair: share
    classed differently %}, 'plates': {plate: {pair: its sweep}}, 'files'}."""
    from tools.render import face_pixels as fp
    ref_dir, out, colours = pathlib.Path(ref_dir), pathlib.Path(out), COLOURS if colours is None else colours
    out.mkdir(parents=True, exist_ok=True)
    shots = pictures(ref_dir)
    cams = {v: c for v, (c, _p) in shots.items()}
    surf, warp = surface(list(cams.values())), None
    if fit:
        from tools.render import face_warp
        surf, warp, _grids = face_warp.fitted(surf, shots, master)
    strewn = len(surf['pts'])
    if master in shots:
        surf = carved(surf, *shots[master])
    casts = cast(surf, shots)
    side = np.array([-1.0, 1.0, 1.0], np.float32)
    twin_rgb, twin = paint(cast(dict(surf, pts=surf['pts'] * side, nrm=surf['nrm'] * side), shots), (master,))
    more, more_rgb = filled(surf, casts[master]['vis'], *shots[master]) if master in shots else (np.zeros((0, 3)), np.zeros((0, 3), np.uint8))
    n, pts = len(surf['pts']), np.concatenate([surf['pts'], more.astype(np.float32)])
    own = np.arange(len(pts)) >= n

    def laid(first):
        rgb, shown = paint(casts, first)
        return np.concatenate([np.where(shown[:, None], rgb, twin_rgb), more_rgb]), np.concatenate([shown | twin, np.ones(len(more), bool)]), shown
    rgb, painted, shown = laid((master,))
    tone = tones(rgb[painted])
    files, offs, any_seen = [], {}, np.zeros(len(surf['pts']), bool)
    for view, (cam, rgba) in shots.items():
        col, drawn, _shown = laid((view, master))
        mine = shot(cam, pts, col, drawn, unseen, own) if view == master else shot(cam, pts[:n], col[:n], drawn[:n], unseen)
        cut = int(round(fp.HEAD_ROWS * cam['h']))
        offs[view] = {'head': off(rgba, mine, slice(0, cut)), 'neck': off(rgba, mine, slice(cut, None))}
        Image.fromarray(np.concatenate([rgba[..., :3], tinted(mine[..., :3], colours, tone)], axis=1)).save(out / f'cast_{view.lower()}.png')
        files.append(f'cast_{view.lower()}.png')
        any_seen |= visible(cam, surf['pts'])[2]
    Image.fromarray(tinted(shot(cams['PERSP'], pts[:n] * side, rgb[:n], painted[:n], unseen)[:, ::-1, :3], colours, tone)).save(out / MIRROR_PNG)
    files.append(MIRROR_PNG)
    face = plates(surf['names'])
    swept = {'%s|%s' % (a, b): sweep(surf, casts, cams, a, b, face) for a, b in PAIRS}
    return {'points': int(len(shown)), 'unseen_pct': round(100.0 * float((any_seen & ~shown).sum()) / max(1, int(any_seen.sum())), 3),
            'master': master, 'off': offs, 'warp': warp, 'carved_pct': round(100.0 * (1.0 - len(shown) / strewn), 3), 'lifted': int(len(more)),
            'mirrored_pct': round(100.0 * float((twin & ~shown).mean()), 3),
            'apart': {'%s|%s' % (a, b): round(100.0 * apart(casts, a, b), 3) for a, b in PAIRS},
            'plates': {n: {pair: rows[n] for pair, rows in swept.items() if n in rows} for n in face}, 'files': files}


def _colour(text):
    """(r, g, b) of 'RRGGBB'."""
    return tuple(int(text[k:k + 2], 16) for k in (0, 2, 4))


def main(argv=None):
    """Cast robot_face_1's pictures onto the head, write the pictures, print the plates' depths."""
    ap = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    ap.add_argument('--ref-dir', required=True, help="robot_face_1's reference pictures")
    ap.add_argument('--out', required=True, help='where the pictures and cast.json are written')
    ap.add_argument('--master', default=MASTER, help='the picture that paints first (FRONT, SIDE, PERSP, BACK)')
    ap.add_argument('--colour', action='append', default=[], metavar='SHADE=RRGGBB',
                    help='show a shade of the paint (%s) in this colour, the shading kept; once a shade' % ', '.join(SHADES))
    ap.add_argument('--unseen', default='%02x%02x%02x' % UNSEEN, metavar='RRGGBB', help="the colour of points no picture shows; 'none' leaves them out")
    ap.add_argument('--as-built', action='store_true', help="leave the head's points where the model has them (no face_warp)")
    args = ap.parse_args(argv)
    colours = {k.strip().lower(): _colour(v.strip().lstrip('#')) for k, v in (c.split('=', 1) for c in args.colour)} or None
    rep = measure(args.ref_dir, args.out, args.master, colours, None if args.unseen.lower() == 'none' else _colour(args.unseen.lstrip('#')), not args.as_built)
    (pathlib.Path(args.out) / CAST_JSON).write_text(json.dumps(rep, indent=1), encoding='utf-8')
    print('%d points, %.2f %% seen by a camera but on no picture\'s head; classed differently: %s' % (rep['points'], rep['unseen_pct'], rep['apart']))
    if rep['warp']:
        print('moved to the outlines in %d rounds; outlines apart %%: %s' % (rep['warp']['rounds'], ', '.join(
            '%s %.2f -> %.2f' % (v, a, b) for v, (a, b) in rep['warp']['misfit'].items())))
    for view, rows in rep['off'].items():
        print('%-6s pixels off: head %6.3f %%, neck %6.3f %%' % (view, rows['head']['off_pct'], rows['neck']['off_pct']))
    print('%-22s %s' % ('plate', '   '.join('%-34s' % p for p in ('%s|%s' % ab for ab in PAIRS))))
    depths: dict[str, dict[str, dict[str, float]]] = rep['plates']
    for name, rows in depths.items():
        print('%-22s %s' % (name, '   '.join('dz %+6.1f mm  agree %.3f -> %.3f' % (r['dz_mm'], r['agree'], r['best']) if r else '-'
                                              for r in (rows.get('%s|%s' % ab) for ab in PAIRS))))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
