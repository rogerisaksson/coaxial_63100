"""How far the head's amber frames lie off robot_face_1's in each picture, and the one move for all.

A frame's amber in our picture is slid over robot_face_1's until the two overlap best: that shift (px) is where the
picture wants the frame. Three pictures want three shifts; one move of the frame in the head (mm across, up, forward)
answers them at best in least squares, and what each picture is left wanting says how far the pictures disagree about
that frame. `python -m tools.render.face_frames --round DIR` prints both for a face round's pictures; nothing is moved.
"""
import argparse
import os
import pathlib
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402
from scipy import ndimage as nd, signal  # noqa: E402

#: The amber frames read, by part (face_delta.PART_IDS).
FRAMES = ('temple-hex-bezels', 'jaw-front-hex', 'jaw-rear-hex', 'jaw-chin-cap', 'forehead-wings', 'forehead-diamond')
#: The pictures a frame is read in (face_shots.views), the back one aside: it shows none of the face's frames.
VIEWS = ('persp', 'side', 'front')
#: A frame's amber is slid up to REACH_PX either way (one lying best at that bound was not found: no reading); its
#: part's pixels reach GROW_PX out to take the amber's rim in, and a frame showing under MIN_PX of amber in a picture
#: is not read there.
REACH_PX, GROW_PX, MIN_PX = 40, 3, 300
#: The pictures whose far side hides part of a frame: there the near side alone (face_seams.LEFT_FROM) is read.
FAR_HIDDEN = ('persp',)
#: Where a picture's px per mm are taken (canonical mm): the head's side, about which the frames lie. A frame nearer
#: the camera or further shows a tenth more or less of a move.
ABOUT_MM = (-70.0, 150.0, 0.0)


def lay(mine, its, reach=REACH_PX):
    """(right, down, overlap as it lies, overlap slid): the whole-pixel shift within `reach` that lays mask `mine`
    best on mask `its`, by intersection over union."""
    a, b = np.pad(np.asarray(mine, float), reach), np.pad(np.asarray(its, float), reach)
    both = np.rint(signal.correlate(b, a, mode='full', method='fft'))
    h, w = a.shape
    win = both[h - 1 - reach:h + reach, w - 1 - reach:w + reach]
    over = win / np.maximum(1.0, a.sum() + b.sum() - win)
    dv, du = np.unravel_index(int(np.argmax(over)), over.shape)
    return int(du) - reach, int(dv) - reach, float(over[reach, reach]), float(over[dv, du])


def shifts(round_dir):
    """{part: {view: (right px, down px, overlap as it lies, overlap slid)}} of every frame a round's pictures show."""
    from tools.render import face_delta as fd, face_pixels as fp, face_seams as fse
    out: dict[str, dict[str, tuple]] = {}
    for view in VIEWS:
        with Image.open(pathlib.Path(round_dir) / f'ref_ours_{view}.png') as im:
            comp = np.asarray(im.convert('RGB'), float)
        with Image.open(pathlib.Path(round_dir) / f'ids_{view}.png') as im:
            ids = np.asarray(im.convert('RGB'), int)
        w = comp.shape[1] // 2
        ref, ours = (np.asarray(fp._amber(c[..., 0], c[..., 1], c[..., 2]), bool) for c in (comp[:, :w], comp[:, w:]))
        near = np.arange(w)[None, :] < (fse.LEFT_FROM[view] if view in FAR_HIDDEN else w)
        for part in FRAMES:
            res: Any = nd.label(np.all(np.abs(ids - np.array(fd.PART_IDS[part])) < 6, axis=2) & near)
            if not int(res[1]):
                continue
            big = res[0] == 1 + int(np.argmax(nd.sum(res[0] > 0, res[0], range(1, int(res[1]) + 1))))
            mine = np.asarray(nd.binary_dilation(big, iterations=GROW_PX), bool) & ours
            if int(mine.sum()) < MIN_PX:
                continue
            ys, xs = np.nonzero(mine)
            box = (slice(max(int(ys.min()) - REACH_PX, 0), int(ys.max()) + REACH_PX + 1),
                   slice(max(int(xs.min()) - REACH_PX, 0), int(xs.max()) + REACH_PX + 1))
            du, dv, was, to = lay(mine[box], ref[box])
            if max(abs(du), abs(dv)) < REACH_PX:
                out.setdefault(part, {})[view] = (du, dv, round(was, 3), round(to, 3))
    return out


def axes(view):
    """A picture's px (right, down) per mm of a move (across, up, forward) at the head's side: 2 x 3."""
    from tools.render import face_ray as fr, face_shots as fs
    preset = {name: p for name, p, _file in fs.views()}[view]
    at = np.array(ABOUT_MM)
    u, v, _w, _h = fr.project_uv_batch(np.vstack([at, at + np.eye(3)]), preset)
    return np.array([np.asarray(u)[1:] - float(u[0]), np.asarray(v)[1:] - float(v[0])])


def move(wanted, jac=None):
    """(the move mm (across, up, forward), {view: px (right, down) left wanting}) answering shifts `wanted` {view:
    (right px, down px, overlap as it lies, overlap slid)} at best, a picture weighing as its frame overlaps slid
    (two pictures at least: one leaves the move along its own line of sight open). `jac` {view: 2 x 3}, else each
    view's own (axes)."""
    jac = jac or {view: axes(view) for view in wanted}
    views = sorted(wanted)
    a, d = np.vstack([jac[v] for v in views]), np.concatenate([np.asarray(wanted[v][:2], float) for v in views])
    wt = np.repeat([float(wanted[v][3]) for v in views], 2)
    m = np.linalg.lstsq(a * wt[:, None], d * wt, rcond=None)[0]
    left = (d - a @ m).reshape(-1, 2)
    return m, {v: left[i] for i, v in enumerate(views)}


def measure(round_dir):
    """{part: {'shift_px': {view: [right, down]}, 'overlap': {view: [as it lies, slid]}, 'move_mm': [across, up,
    forward], 'left_px': {view: [right, down]}, 'disagree_px': the worst a picture is left wanting}}."""
    out = {}
    for part, wanted in shifts(round_dir).items():
        row: dict[str, Any] = {'shift_px': {v: list(s[:2]) for v, s in wanted.items()}, 'overlap': {v: list(s[2:]) for v, s in wanted.items()}}
        if len(wanted) > 1:
            got = move(wanted)
            row['move_mm'] = [round(float(x), 2) for x in got[0]]
            row['left_px'] = {v: [round(float(x), 1) for x in r] for v, r in got[1].items()}
            row['disagree_px'] = round(max(float(np.hypot(*r)) for r in got[1].values()), 1)
        out[part] = row
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    ap.add_argument('--round', required=True, help="a face round's directory (its ref_ours_* and ids_* pictures)")
    a = ap.parse_args(argv)
    for part, row in measure(a.round).items():
        seen = '; '.join('%s (%+d,%+d) px, overlap %.2f -> %.2f' % (v, *row['shift_px'][v], *row['overlap'][v]) for v in row['shift_px'])
        print(f'{part:18s} {seen}')
        if 'move_mm' in row:
            print('%18s one move (across, up, forward) %s mm leaves %s px: the pictures disagree by %.1f px'
                  % ('', row['move_mm'], row['left_px'], row['disagree_px']))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
