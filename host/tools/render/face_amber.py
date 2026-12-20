"""The jaw's amber parts as robot_face_1's 3/4 picture draws them, on their own surfaces.

robot_face_1's side picture lays the jaw frames 17 to 47 px behind where its 3/4 and front pictures have them: the 3/4
picture's frames, laid along the 3/4 camera's rays onto the frames' own surfaces |x|(y, z), meet the front picture's
frames better than the side picture's trace does (front frame's overlap 0.39 -> 0.55, rear 0.19 -> 0.30, no surface
moved). The 3/4 picture is the master view: a frame's outline is its amber's there, filled, its sides straight lines
(within a pixel), its corners where they meet, drawn in the side picture's px the frame is built in; its bolts go with
it, onto robot_face_1's screws where that picture shows them. The chin cap, laid from the front picture, keeps its
outline there and stands as far forward as lays it best on that picture's chin (its screws, 5 to 7 mm deeper than the
two pictures put them, say as much). The outlines are read off the picture into a table once (`--ref-dir D --round D
--write`, a face round's ids picture telling which of its parts is which); the parts are built from the table.
"""
import argparse
import functools
import json
import os
import pathlib
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

import numpy as np  # noqa: E402
from scipy.spatial import KDTree  # noqa: E402

#: The frames read, by part (face_delta.PART_IDS), and the cap laid from the front picture.
FRAMES, CHIN = ('jaw-front-hex', 'jaw-rear-hex'), 'jaw-chin-cap'
#: The cap's depths tried (mm forward: from, to, step).
FORWARD_MM = (-4.0, 12.0, 0.25)
#: A frame's outline is drawn within CORNER_PX by straight sides, a side shorter than EDGE_PX dropped; each side is
#: the line through its pixels ARC_PX and more off its corners (the rounds left out).
CORNER_PX, EDGE_PX, ARC_PX = 4.0, 14.0, 8.0
#: A screw is a dark hole in the frame's amber of SCREW_PX px (area); a bolt is seated on the one within HOLE_PX of
#: where it goes with its frame.
SCREW_PX, HOLE_PX = (15, 400), 20.0
#: A frame's bolts go with its outline as one affine map of the outline as it was onto the outline read, its sides
#: sampled every SAMPLE_PX and matched to their nearest over FIT_ROUNDS.
SAMPLE_PX, FIT_ROUNDS = 3.0, 20
TABLE = pathlib.Path(__file__).with_name('face_amber.json')


def _px(pts, preset):
    from tools.render import face_ray as fr
    us, vs, _w, _h = fr.project_uv_batch(np.asarray(pts, float), preset)
    return np.c_[us, vs]


def _hit(px, preset, eval_abs_x):
    """Picture px of preset `preset` onto the surface |x| = `eval_abs_x`(y, z), the camera's side (canonical mm)."""
    from tools.render import face_ray as fr
    p = [fr.ray_hit_abs_x(float(u), float(v), fr.CANONICAL_CAMERAS[preset], eval_abs_x) for u, v in px]
    return None if any(q is None for q in p) else np.asarray(p, float)


def _even(loop, step=SAMPLE_PX):
    """Closed polygon `loop` sampled every `step` px along its sides."""
    out = []
    for a, b in zip(loop, np.roll(loop, -1, axis=0)):
        n = max(1, int(np.ceil(np.hypot(*(b - a)) / step)))
        out += [a + (b - a) * k / n for k in range(n)]
    return np.asarray(out, float)


def affine(was, now):
    """(A, b): the affine map laying closed polygon `was` onto `now` best (px), matched by nearest points."""
    src, tree = _even(was), KDTree(_even(now))
    a, b = np.eye(2), np.zeros(2)
    for _ in range(FIT_ROUNDS):
        moved = src @ a.T + b
        got: Any = tree.query(moved)
        dst = tree.data[np.asarray(got[1], int)]
        m = np.linalg.lstsq(np.c_[src, np.ones(len(src))], dst, rcond=None)[0]
        a, b = m[:2].T, m[2]
    return a, b


@functools.lru_cache(maxsize=1)
def _rows():
    return json.loads(TABLE.read_text(encoding='utf-8')) if TABLE.is_file() else {}


def table():
    """{part: {'corners': [(u, v), ...], 'screws': [(u, v), ...]}}: robot_face_1's frames in its 3/4 picture (px), as
    `--write` laid them."""
    return {k: {'corners': [tuple(c) for c in v['corners']], 'screws': [tuple(c) for c in v['screws']]} for k, v in _rows().items() if 'corners' in v}


def forward(part):
    """How far (mm) the part laid from the front picture stands forward of its law, as `--write` read it."""
    return float(_rows().get(part, {}).get('forward_mm', 0.0))


def seated(part, loop_px, bolts_px, eval_abs_x):
    """(outline, bolts) of frame `part` in the side picture's px, its outline `loop_px` and bolts `bolts_px` ((u, v,
    scale) each) as traced there, on surface `eval_abs_x`: laid as robot_face_1's 3/4 picture has the frame (table()),
    else as given."""
    seen = table().get(part)
    if seen is None:
        return tuple(map(tuple, loop_px)), tuple(map(tuple, bolts_px))
    was, corners = _hit(loop_px, 'profile90', eval_abs_x), _hit(seen['corners'], 'threeQuarter', eval_abs_x)
    if was is None or corners is None:
        return tuple(map(tuple, loop_px)), tuple(map(tuple, bolts_px))
    loop = _px(corners, 'profile90')
    area = lambda p: float(np.sum(p[:, 0] * np.roll(p[:, 1], -1) - np.roll(p[:, 0], -1) * p[:, 1]))
    if area(loop) * area(np.asarray(loop_px, float)) < 0.0:
        loop = loop[::-1]
    a, b = affine(_px(was, 'threeQuarter'), np.asarray(seen['corners'], float))
    bolts = []
    for u, v, s in bolts_px:
        on = _hit([(u, v)], 'profile90', eval_abs_x)
        q = _px(on, 'threeQuarter')[0] @ a.T + b if on is not None else None
        if q is not None and seen['screws']:
            d = np.hypot(*(np.asarray(seen['screws'], float) - q).T)
            q = np.asarray(seen['screws'][int(np.argmin(d))], float) if d.min() < HOLE_PX else q
        p = _hit([q], 'threeQuarter', eval_abs_x) if q is not None else None
        bolts.append((u, v, s) if p is None else (*map(float, _px(p, 'profile90')[0]), s))
    return tuple((float(u), float(v)) for u, v in loop), tuple(bolts)


def outline(own):
    """The corners of filled mask `own`'s outline (px), its sides straight lines through its traced pixels."""
    from tools.render import face_outline as fo, face_ray as fr
    c = np.asarray(fr.trace_exact_crack_polygon(own, rdp_eps=0.62), float)
    c = np.roll(c, -int(np.argmax(np.hypot(*(c - c.mean(0)).T))), axis=0)
    ring = np.vstack([c, c[:1]])
    far = int(np.argmax(np.hypot(*(ring - ring[0]).T)))
    idx = fo.corners(ring[:far + 1], CORNER_PX)[:-1] + [far + i for i in fo.corners(ring[far:], CORNER_PX)]
    while len(idx) > 4:
        side = [float(np.hypot(*(ring[j] - ring[i]))) for i, j in zip(idx[:-1], idx[1:])]
        k = int(np.argmin(side))
        if side[k] >= EDGE_PX:
            break
        idx.pop(k + 1 if k + 1 < len(idx) - 1 else k)
    lines = []
    for i, j in zip(idx[:-1], idx[1:]):
        mid = [p for p in ring[i:j + 1] if min(np.hypot(*(p - ring[i])), np.hypot(*(p - ring[j]))) >= ARC_PX]
        lines.append(fo.line(np.asarray(mid if len(mid) >= 2 else [ring[i], ring[j]], float)))
    return np.asarray([fo.meet(lines[k - 1], lines[k]) for k in range(len(lines))], float)


#: How far the picture is smoothed before its amber is told (px down, px across, its channels apart); a round's ids picture
#: of the 3/4 view.
SOFT_PX, IDS_PNG = (0.8, 0.8, 0), 'ids_persp.png'


def read(ref_dir, round_dir):
    """{part: {'corners': [[u, v], ...], 'screws': [[u, v], ...]}}: each jaw frame of robot_face_1's 3/4 picture (the
    amber one ours covers most in a round's ids picture, filled), its corners and the screws in its amber."""
    from PIL import Image
    from scipy import ndimage as nd

    from tools.render import face_delta as fd, face_pixels as fpx, face_seams as fse
    rgb = nd.gaussian_filter(np.asarray(Image.open(pathlib.Path(ref_dir) / 'robot 1_perspective.png').convert('RGB'), float), SOFT_PX)
    amber = np.asarray(fpx.amber(rgb[..., 0], rgb[..., 1], rgb[..., 2]), bool)
    labelled: Any = nd.label(amber)
    lab = np.asarray(labelled[0], int)
    with Image.open(pathlib.Path(round_dir) / IDS_PNG) as im:
        ids = np.asarray(im.convert('RGB'), int)
    near = np.arange(ids.shape[1])[None, :] < fse.LEFT_FROM['persp']
    out = {}
    for part in FRAMES:
        ours = np.all(np.abs(ids - np.array(fd.PART_IDS[part])) < 6, axis=2) & near
        cover = lab[ours[:lab.shape[0], :lab.shape[1]]]
        cover = cover[cover > 0]
        if not len(cover):
            continue
        own = np.asarray(nd.binary_fill_holes(lab == np.bincount(cover).argmax()), bool)
        holes: Any = nd.label(own & ~np.asarray(nd.binary_dilation(amber, iterations=1), bool))
        hl, n = np.asarray(holes[0], int), int(holes[1])
        size = np.asarray(nd.sum(hl > 0, hl, range(1, n + 1)), float)
        screws = [np.asarray(nd.center_of_mass(hl == k + 1), float)[::-1] for k in range(n) if SCREW_PX[0] < size[k] < SCREW_PX[1]]
        out[part] = {'corners': [[round(float(u), 2), round(float(v), 2)] for u, v in outline(own)],
                     'screws': [[round(float(u), 2), round(float(v), 2)] for u, v in screws]}
    chin = _chin_forward(lab, np.all(np.abs(ids - np.array(fd.PART_IDS[CHIN])) < 6, axis=2))
    if chin is not None:
        out[CHIN] = {'forward_mm': chin}
    return out


def _chin_forward(lab, ours):
    """mm forward of its law the chin cap's front outline, laid there, overlaps robot_face_1's chin best in its 3/4
    picture (filled: the amber one ours covers most), or None."""
    from PIL import Image, ImageDraw
    from scipy import ndimage as nd

    from tools.render import face_contours as fcon, face_jaw as fj, face_ray as fr
    cover = lab[ours[:lab.shape[0], :lab.shape[1]]]
    cover = cover[cover > 0]
    if not len(cover):
        return None
    its = np.asarray(nd.binary_fill_holes(lab == np.bincount(cover).argmax()), bool)
    loop, law, cam = np.asarray(fcon.active_loop('CHIN_LOOP'), float), fj.chin_surface(), fr.CANONICAL_CAMERAS['front']
    best = (-1.0, 0.0)
    for dz in np.arange(FORWARD_MM[0], FORWARD_MM[1] + 1e-9, FORWARD_MM[2]):
        p = np.array([fr.project_ray_z(float(u), float(v), cam, law, float(dz))[0] for u, v in loop])
        im = Image.new('1', its.shape[::-1], 0)
        ImageDraw.Draw(im).polygon([tuple(q) for q in _px(p, 'threeQuarter')], fill=1)
        m = np.asarray(im, bool)
        best = max(best, (float((m & its).sum()) / max(float((m | its).sum()), 1.0), round(float(dz), 2)))
    return best[1]


def main(argv=None):
    ap = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    ap.add_argument('--ref-dir', required=True, help="robot_face_1's pictures")
    ap.add_argument('--round', required=True, help="a face round's directory (its ids_persp picture)")
    ap.add_argument('--write', action='store_true', help='lay the table')
    a = ap.parse_args(argv)
    seen = read(a.ref_dir, a.round)
    for part, row in seen.items():
        print(part, row)
    if a.write:
        TABLE.write_text('{\n' + ',\n'.join(' %s: %s' % (json.dumps(k), json.dumps(v, sort_keys=True)) for k, v in sorted(seen.items())) + '\n}\n', encoding='utf-8', newline='\n')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
