"""The faceted plates' free edges on robot_face_1's straight 3/4 lines, laid onto the facets.

A plate's outline is traced off robot_face_1's front picture, a pixel's unevenness and all, and off its far side: on a
facet steep to the front camera a pixel across is millimetres deep, so a free edge - one no neighbour's seam and no
eye shares - ran in steps and bowed (13.5 px off its chord in the 3/4 picture), and the master view's near side shows
the outer cheek's rear edge 15 to 18 px further in. robot_face_1's own free edges are straight lines in its 3/4
picture (within half a pixel). Each side of a free edge is that line laid onto the plate's facets along the 3/4
camera's rays: straight in the master view, a line on every facet, bent only where a crease crosses it; its corners
where two sides' lines meet, its ends where its line crosses the plate's held outline. A plate's screw holes go where
that picture shows its screws, round on their facets. The lines are read off the picture into a table once
(`--ref-dir D --write`); the plates are built from the table.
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

#: A free edge's sides part at its corners: where the outline, drawn within CORNER_PX of itself by straight lines,
#: turns more than CORNER_DEG; a side shorter than MIN_PX (front px) is left as traced.
CORNER_PX, CORNER_DEG, MIN_PX = 3.0, 30.0, 16.0
#: robot_face_1's line for a side: its white plate's outline within NEAR_PX of the side as we lay it in the 3/4
#: picture, the side's ends' FROM to 1 - FROM of its length (the corners' rounds left out), a line where its pixels
#: lie within LINE_PX of one (rms); a seated side's points lie STEP_PX apart there.
NEAR_PX, FROM, LINE_PX, STEP_PX = 30.0, 0.12, 1.5, 4.0
#: A plate's hole is seated on robot_face_1's screw within HOLE_PX of where we lay the hole in the 3/4 picture.
HOLE_PX = 20.0
#: A plate's white in robot_face_1's pictures: every channel over WHITE, the channels within GREY of each other.
WHITE, GREY = 130.0, 45.0
TABLE = pathlib.Path(__file__).with_name('face_cut.json')


def _x(a, b):
    """The plane's cross product of 2-vectors (arrays of them): a's x b's."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    return a[..., 0] * b[..., 1] - a[..., 1] * b[..., 0]


def _drawn(pts, tol):
    """Indices of `pts` (a polyline) that draw it within `tol` by straight lines (Ramer-Douglas-Peucker)."""
    keep, spans = {0, len(pts) - 1}, [(0, len(pts) - 1)]
    while spans:
        i, j = spans.pop()
        if j - i < 2:
            continue
        a, d = pts[i], pts[j] - pts[i]
        off = np.abs(d[0] * (pts[i + 1:j, 1] - a[1]) - d[1] * (pts[i + 1:j, 0] - a[0])) / max(float(np.hypot(*d)), 1e-9)
        k = int(np.argmax(off))
        if off[k] > tol:
            keep.add(i + 1 + k)
            spans += [(i, i + 1 + k), (i + 1 + k, j)]
    return sorted(keep)


def sides(run):
    """A free run of an outline (front px, in order) as its sides: (first, last) index pairs, corner to corner."""
    at = _drawn(run, CORNER_PX)
    cut = [0]
    for a, b, c in zip(at[:-2], at[1:-1], at[2:]):
        u, v = run[b] - run[a], run[c] - run[b]
        turn = np.degrees(np.arccos(np.clip(float(u @ v) / max(float(np.hypot(*u) * np.hypot(*v)), 1e-9), -1.0, 1.0)))
        if turn > CORNER_DEG:
            cut.append(b)
    return list(zip(cut, cut[1:] + [len(run) - 1]))


def free(loop, others, eye, reach, eye_px):
    """Which points of `loop` (front px) are free: no point of `others` within `reach`, the eye's opening `eye` further
    than `eye_px`."""
    return (KDTree(others).query(loop)[0] > reach) & (KDTree(eye).query(loop)[0] > eye_px)


def _free_sides(cache_tok, loop_name, loop):
    """(`loop` (front px) turned to start amid its held outline and closed on it again, how far it was turned, its free
    sides as (first, last) indices into it): the sides of every run no other plate's outline and no eye's opening
    lies by, the held points at a run's two ends its sides' first and last."""
    from tools.render import face_flush as fflush, face_partition as fpart, face_rim as frim
    others = np.vstack([fflush.resample(np.asarray(lp, float), 0.5) for nm, lp in fpart.input_loops(cache_tok).items() if nm != loop_name])
    is_free = free(loop, others, frim.opening(), fpart.ADJ_PX + fpart.BAND_PX, 2.0 * frim.LID_PX)
    if is_free.all() or not is_free.any():
        return loop, 0, []
    k, n = np.arange(len(loop)), len(loop)            # start amid the longest held stretch: a run and the held outline
    far = np.abs(k[:, None] - np.nonzero(is_free)[0][None, :])   # its ends are seated along never wrap past it
    start = int(np.argmax(np.where(is_free, -1, np.minimum(far, n - far).min(1))))
    ring, is_free = np.roll(loop, -start, axis=0), np.roll(is_free, -start)
    ring, edge, out = np.vstack([ring, ring[:1]]), np.diff(np.r_[0, is_free.astype(int), 0]), []
    for i, j in zip(np.nonzero(edge == 1)[0], np.nonzero(edge == -1)[0]):
        out += [(i - 1 + a, i - 1 + b) for a, b in sides(ring[i - 1:j + 1])
                if float(np.hypot(*np.diff(ring[i - 1 + a:i + b], axis=0).T).sum()) >= MIN_PX]
    return ring, start, out


def _surface(cache_tok, plate):
    """`plate`'s solved planes, z(x, y) (either side)."""
    from tools.render import face_creases as fcr
    pl = fcr.planes(cache_tok, plate)
    return lambda x, y: float(np.dot(pl[fcr.facet(plate, abs(float(x)), float(y))], (abs(float(x)), float(y), 1.0)))


def to_q(cache_tok, plate, px):
    """Front px of the robot's left `plate` to the 3/4 picture's px of its mirror, the near one, on its planes."""
    from tools.render import face_ray as fr
    z = _surface(cache_tok, plate)
    p = np.array([fr.project_ray_z(float(u), float(v), fr.CANONICAL_CAMERAS['front'], z)[0] for u, v in px])
    us, vs, _w, _h = fr.project_uv_batch(p * (-1.0, 1.0, 1.0), 'threeQuarter')
    return np.c_[us, vs]


def from_q(cache_tok, plate, uv):
    """The 3/4 picture's px `uv` on the near `plate` to the front px of the robot's left one, on its planes."""
    from tools.render import face_ray as fr
    z = _surface(cache_tok, plate)
    p = np.array([fr.project_ray_z(float(u), float(v), fr.CANONICAL_CAMERAS['threeQuarter'], z)[0] for u, v in uv])
    us, vs, _w, _h = fr.project_uv_batch(p * (-1.0, 1.0, 1.0), 'front')
    return np.c_[us, vs]


def table():
    """{plate: [(u0, v0, u1, v1), ...]}: robot_face_1's straight free edges in its 3/4 picture, as `--write` laid them."""
    rows = json.loads(TABLE.read_text(encoding='utf-8')) if TABLE.is_file() else {}
    return {k: [tuple(r['line']) for r in v] for k, v in rows.items()}


def line(lines, a, b):
    """The line of `lines` that is the side `a` -> `b` (3/4 px) as robot_face_1 has it: within NEAR_PX of its middle
    and turned no more than CORNER_DEG off it; (point, unit along) or None."""
    t = (b - a) / max(float(np.hypot(*(b - a))), 1e-9)
    for u0, v0, u1, v1 in lines:
        p, q = np.array((u0, v0)), np.array((u1, v1))
        d = (q - p) / max(float(np.hypot(*(q - p))), 1e-9)
        off = abs(float(_x(d, 0.5 * (a + b) - p)))
        if off < NEAR_PX and abs(float(d @ t)) > np.cos(np.radians(CORNER_DEG)):
            return p, d * np.sign(float(d @ t))
    return None


def meet(l1, l2):
    """Where two lines (point, unit along) cross."""
    (p, d), (q, e) = l1, l2
    s = np.linalg.solve(np.c_[d, -e], q - p)
    return p + s[0] * d


def _runs(free_sides):
    """The free sides in runs, each side's end the next one's start."""
    runs = []
    for a, b in free_sides:
        if runs and runs[-1][-1][1] == a:
            runs[-1].append((a, b))
        else:
            runs.append([(a, b)])
    return runs


def _end(ln, held, q, step, out):
    """Where line `ln` (a run's outermost side's) meets the held outline `q` (3/4 px) off its end `held`, walked by `step`:
    (the last point it takes, the meeting), the held end itself, marked, where the line passes outside it; `out` how far a
    point lies outside a line."""
    j = held                                         # walk the held outline off the run till the line is crossed
    while 0 < j < len(q) - 1 and out(ln, q[j]) > 0.0 and out(ln, q[j + step]) > 0.0:
        j += step
    if out(ln, q[j]) <= 0.0:
        return held, q[held], True                   # the line passes outside the held end: the end holds
    f0, f1 = out(ln, q[j]), out(ln, q[j + step])
    return j, q[j] + (q[j + step] - q[j]) * f0 / (f0 - f1), False      # j and the held points off it go


def _stepped(path):
    """The corners of `path` with points STEP_PX apart between."""
    pts = [path[0]]
    for p, r in zip(path[:-1], path[1:]):
        n = max(1, int(np.ceil(np.hypot(*(r - p)) / STEP_PX)))
        pts += [p + (r - p) * k / n for k in range(1, n + 1)]
    return np.array(pts)


@functools.lru_cache(maxsize=8)
def _seated(cache_tok, loop_name):
    """Loop `loop_name` (a faceted plate's, the robot's left) as face_partition cuts it with its free sides seated on
    robot_face_1's 3/4 lines (table()): front px."""
    from tools.render import face_contours as fcon, face_creases as fcr
    plate = {v: k for k, v in fcr.LOOPS.items()}.get(loop_name)
    loop = np.asarray(fcon.active_loop(loop_name), float)
    if plate is None:                                # no faceted plate's: as face_partition cuts it
        return tuple(map(tuple, loop))
    ring, start, free_sides = _free_sides(cache_tok, loop_name, loop)
    lines = table().get(plate, [])
    if not free_sides or not lines:
        return tuple(map(tuple, loop))
    q = to_q(cache_tok, plate, ring)
    inside, keep, add = q[:-1].mean(0), np.ones(len(ring), bool), {}
    out = lambda ln, p: -float(_x(ln[1], p - ln[0]) * np.sign(_x(ln[1], inside - ln[0])))
    for run in _runs(free_sides):
        seen = [line(lines, q[a], q[b]) for a, b in run]
        if any(s is None for s in seen):
            continue
        ends = _end(seen[0], run[0][0], q, -1, out), _end(seen[-1], run[-1][1], q, 1, out)
        corners = [meet(seen[k], seen[k + 1]) for k in range(len(seen) - 1)]
        front = from_q(cache_tok, plate, _stepped([ends[0][1]] + corners + [ends[1][1]]))
        for at, (held, _p, holds) in zip((0, -1), ends):
            if holds:
                front[at] = ring[held]
        lo, hi = min(ends[0][0], ends[1][0]), max(ends[0][0], ends[1][0])
        keep[lo:hi + 1] = False
        add[lo] = front
    out_pts = []
    for i in range(len(ring) - 1):
        out_pts += [*add.get(i, ()), *([ring[i]] if keep[i] else [])]
    return tuple(map(tuple, np.roll(np.array(out_pts), start, axis=0)))


def lined(cache_tok, loop_name):
    """Whether the plate's outline `loop_name` as built has sides laid in lines (straight): a panel built on it is not
    simplified as a traced one is (face_ray's `traced`)."""
    from tools.render import face_contours as fcon, face_partition as fpart
    left = fpart.MIRROR.get(loop_name, loop_name)
    return _seated(cache_tok, left) != tuple(map(tuple, np.asarray(fcon.active_loop(left), float)))


def straight(cache_tok, loop_name):
    """The faceted plate's outline `loop_name` as built: face_partition's cut, its free sides seated on robot_face_1's
    3/4 lines (the right plates the left ones' mirror)."""
    from tools.render import face_partition as fpart
    left = fpart.MIRROR.get(loop_name)
    if left is None:
        return _seated(cache_tok, loop_name)
    return tuple(map(tuple, fpart.mirror(np.asarray(_seated(cache_tok, left), float))))


def _true(cache_tok, plate, px):
    """Front px of the robot's left `plate` on its planes: true mm points (x at the head's own scale)."""
    from tools.render import face_ray as fr
    z = _surface(cache_tok, plate)
    return np.array([fr.project_ray_z(float(u), float(v), fr.CANONICAL_CAMERAS['front'], z)[0] for u, v in px]) * (fr.HEAD_SX, 1.0, 1.0)


#: The points a screw's round hole is drawn in.
RING_N = 20


def _ring(cache_tok, plate, centre, radius, n=RING_N):
    """A screw's round hole of `radius` (true mm) about `centre` (true mm, on the robot's left `plate`) on its facet, as
    the front picture shows it: `n` px points."""
    from tools.render import face_creases as fcr, face_ray as fr
    a, b, _c = fcr.planes(cache_tok, plate)[fcr.facet(plate, centre[0] / fr.HEAD_SX, centre[1])]
    nrm = np.array((-a / fr.HEAD_SX, -b, 1.0))
    u = np.cross(nrm, (0.0, 0.0, 1.0)) if abs(a) + abs(b) > 1e-9 else np.array((1.0, 0.0, 0.0))
    u /= np.linalg.norm(u)
    v = np.cross(nrm / np.linalg.norm(nrm), u)
    t = np.linspace(0.0, 2.0 * np.pi, n, endpoint=False)
    p = centre + radius * (np.outer(np.cos(t), u) + np.outer(np.sin(t), v))
    us, vs, _w, _h = fr.project_uv_batch(p / (fr.HEAD_SX, 1.0, 1.0), 'front')
    return tuple((float(us[k]), float(vs[k])) for k in range(n))


@functools.lru_cache(maxsize=8)
def _seated_holes(cache_tok, loop_name):
    """The robot's left faceted plate `loop_name`'s holes: each where robot_face_1's 3/4 picture shows its near twin's
    screw (face_camera.SCREWS), laid onto the facets, if one lies within HOLE_PX of where we lay the hole there - a
    round hole on its facet as large as the traced one, as the front picture shows it (a loop of px); else as traced."""
    from tools.render import face_camera as fcam, face_contours as fcon, face_creases as fcr, face_ray as fr
    plate = {v: k for k, v in fcr.LOOPS.items()}.get(loop_name)
    traced = fcon.active_holes(loop_name)
    if plate is None or not traced:                  # no faceted plate's: as traced
        return tuple(tuple(h) for h in traced)
    ours = to_q(cache_tok, plate, np.array([h[:2] for h in traced], float))
    seen = np.array([px for _f, px in fcam.SCREWS.values()], float)
    found: Any = KDTree(seen).query(ours)
    d, i = np.asarray(found[0], float), np.asarray(found[1], int)
    out = []
    for k, h in enumerate(traced):
        if d[k] >= HOLE_PX:
            out.append(tuple(h))
            continue
        cx, cy, rx, ry, th = (float(v) for v in h[:5])
        axes = np.array([(cx + sgn * r * np.cos(t), cy + sgn * r * np.sin(t)) for r, t in ((rx, th), (ry, th + 0.5 * np.pi)) for sgn in (1.0, -1.0)])
        e = _true(cache_tok, plate, axes)
        radius = 0.25 * (float(np.linalg.norm(e[0] - e[1])) + float(np.linalg.norm(e[2] - e[3])))
        z = _surface(cache_tok, plate)
        c = np.array(fr.project_ray_z(float(seen[i[k]][0]), float(seen[i[k]][1]), fr.CANONICAL_CAMERAS['threeQuarter'], z)[0]) * (-fr.HEAD_SX, 1.0, 1.0)
        out.append(_ring(cache_tok, plate, c, radius))
    return tuple(out)


def holes(cache_tok, loop_name):
    """The faceted plate `loop_name`'s holes as built: seated on robot_face_1's 3/4 screws (_seated_holes), the right
    plates' the left ones' mirror, as their outlines are."""
    from tools.render import face_partition as fpart
    left = fpart.MIRROR.get(loop_name)
    if left is None:
        return _seated_holes(cache_tok, loop_name)
    flip = lambda h: (tuple((2.0 * fpart.MID_PX - x, y) for x, y in h) if isinstance(h[0], (tuple, list))
                      else (2.0 * fpart.MID_PX - h[0], h[1], h[2], h[3], -h[4], *h[5:]))
    return tuple(flip(h) for h in _seated_holes(cache_tok, left))


def bows(cache_tok, built=True):
    """{plate: px} how far the free sides of each faceted plate's outline bow off their chords in the 3/4 picture, the
    most: of the outline as `built` (straight), else as face_partition cuts it off the trace."""
    from tools.render import face_contours as fcon, face_creases as fcr
    out = {}
    for plate, name in fcr.LOOPS.items():
        loop = np.asarray(straight(cache_tok, name) if built else fcon.active_loop(name), float)
        ring, _start, free_sides = _free_sides(cache_tok, name, loop)
        most = 0.0
        for a, b in free_sides:
            q = to_q(cache_tok, plate, ring[a:b + 1])
            t = (q[-1] - q[0]) / max(float(np.hypot(*(q[-1] - q[0]))), 1e-9)
            most = max(most, float(np.abs(_x(t, q - q[0])).max()))
        if free_sides:
            out[plate] = round(most, 2)
    return out


def read(ref_dir, cache_tok=None):
    """{plate: [{'line': (u0, v0, u1, v1), 'rms': px, 'px': n}]}: robot_face_1's free edges in its 3/4 picture, one
    line a side of each faceted plate's free edges as we lay them there: its near white plate's outline along the side
    (the plate the one our side's plate covers most), fitted by a line weighed again by how far each pixel lies off it."""
    from PIL import Image, ImageDraw
    from scipy import ndimage as nd

    from tools.render import face_contours as fcon, face_cranium as fc, face_creases as fcr, face_seams as fse
    cache_tok = fc.cache_key() if cache_tok is None else cache_tok
    rgb = nd.gaussian_filter(np.asarray(Image.open(pathlib.Path(ref_dir) / 'robot 1_perspective.png').convert('RGB'), float), (fse.SOFT_PX, fse.SOFT_PX, 0))
    white = (rgb.min(2) > WHITE) & (np.ptp(rgb, axis=2) < GREY)
    labelled: Any = nd.label(white)
    lab = np.asarray(labelled[0], int)
    out = {}
    for plate, name in fcr.LOOPS.items():
        ring, _start, free_sides = _free_sides(cache_tok, name, np.asarray(fcon.active_loop(name), float))
        if not free_sides:
            continue
        q = to_q(cache_tok, plate, ring)
        im = Image.new('1', white.shape[::-1], 0)
        ImageDraw.Draw(im).polygon([tuple(p) for p in q[:-1]], fill=1)
        cover = lab[np.asarray(nd.binary_erosion(np.asarray(im, bool), iterations=6), bool)]
        cover = cover[cover > 0]
        if not len(cover):
            continue
        own = np.asarray(nd.binary_fill_holes(lab == np.bincount(np.asarray(cover, int)).argmax()), bool)
        edge = np.argwhere(own ^ np.asarray(nd.binary_erosion(own), bool))[:, ::-1].astype(float)
        rows = []
        for a, b in free_sides:
            p, length = q[a], float(np.hypot(*(q[b] - q[a])))
            t = (q[b] - q[a]) / max(length, 1e-9)
            s, n = (edge - p) @ t, (edge - p) @ np.array((-t[1], t[0]))
            m = (s > FROM * length) & (s < (1.0 - FROM) * length) & (np.abs(n) < NEAR_PX)
            if m.sum() < 10:
                continue
            a_s, w = np.c_[s[m], np.ones(int(m.sum()))], np.ones(int(m.sum()))
            for _ in range(8):
                c = np.linalg.lstsq(a_s * w[:, None], n[m] * w, rcond=None)[0]
                r = n[m] - a_s @ c
                w = 1.0 / np.sqrt(1.0 + (r / LINE_PX) ** 2)
            rms = float(np.sqrt(np.mean(r[np.abs(r) < 3.0 * LINE_PX] ** 2)))
            if rms > LINE_PX:
                continue
            ends = [p + s0 * t + (c[0] * s0 + c[1]) * np.array((-t[1], t[0])) for s0 in (0.0, length)]
            rows.append({'line': [round(float(v), 2) for v in np.r_[ends[0], ends[1]]], 'rms': round(rms, 3), 'px': int(m.sum())})
        if rows:
            out[plate] = rows
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    ap.add_argument('--ref-dir', required=True, help="robot_face_1's pictures")
    ap.add_argument('--write', action='store_true', help='lay the table')
    ap.add_argument('plates', nargs='*', help='the plates whose lines the table lays (face_creases.LOOPS), else all')
    a = ap.parse_args(argv)
    seen = {k: v for k, v in read(a.ref_dir).items() if not a.plates or k in a.plates}
    for plate, rows in seen.items():
        print(plate, ' '.join('(%.0f,%.0f)-(%.0f,%.0f) rms %.2f px %d' % (*r['line'], r['rms'], r['px']) for r in rows))
    if a.write:
        TABLE.write_text('{\n' + ',\n'.join(' %s: [\n%s]' % (json.dumps(k), ',\n'.join('  ' + json.dumps(r, sort_keys=True) for r in v)) for k, v in sorted(seen.items())) + '\n}\n', encoding='utf-8', newline='\n')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
