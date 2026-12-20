"""The facets robot_face_1's pictures show on a plate: cells of flat tones, their creases against ours.

A flat facet under one light shows one tone, tilting evenly across it. So a plate's facets are the cells of a power
diagram (the highest of K affine gates wins a pixel), each cell with an affine tone of its own, fitted by expectation
and maximisation from many starts. Where two cells' tones part by JUMP at their border the picture shows a crease; a
border they do not part at is the fit splitting one facet, so K is read off the creases, not off the likelihood. The
tone's own peaks (the plate's caustics) count the facets a second way. `python -m tools.render.face_cells --ref-dir
DIR [--round DIR] [--out DIR]` prints, per picture and plate, the fit by K and how far the creases seen lie off the
model's (face_creases); `--out` draws both. The front picture's plates are robot_face_1's own traced ones; the 3/4 and
side pictures are split from a face round's (`--round`). The user's own reading of the 3/4 picture (MARKED) settles
what the tones cannot: a border where a plate rounds softly into the eye is no crease, and a crease the user drew is
one, ours measured off it.
"""
import argparse
import concurrent.futures as cf
import functools
import json
import multiprocessing
import os
import pathlib
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

import numpy as np  # noqa: E402
from PIL import Image, ImageDraw  # noqa: E402
from scipy import ndimage as nd  # noqa: E402
from scipy.optimize import minimize  # noqa: E402
from machine import sown

#: The faceted plates, each by its loop on the robot's right (the 3/4 picture's near side).
PLATES = {'brow': 'BROW_R_LOOP', 'ocheek': 'OCHEEK_R_LOOP', 'icheek': 'ICHEEK_R_LOOP'}
#: A plate's holes (screws, the eye's rim) are its tones under HOLE_TONE, grown HOLE_GROW px; its tone is smoothed by
#: SMOOTH px (down, across) inside it alone and read CORE_PX inside its edge, on every EVERY-th pixel.
HOLE_TONE, HOLE_GROW, SMOOTH, CORE_PX, EVERY = 115.0, 4, (1.8, 1.2), 6, 3
#: The cells tried and the starts each count is fitted from; a gate's coordinates are px over GATE_PX about the plate.
KS, STARTS, GATE_PX = tuple(range(2, 9)), 36, 40.0
#: A fit runs ROUNDS of expectation and maximisation, its gates GATE_STEPS quasi-Newton steps a round; a cell's tone
#: slope is held by RIDGE (points' worth), and the tones' scatter is never taken under NOISE (tones: the picture's own).
ROUNDS, GATE_STEPS, RIDGE, NOISE = 70, 12, 2.0, 0.7
#: The smoothing leaves 4 pi SMOOTH px sharing one tone, so SHARED samples tell as one: a parameter costs that many
#: times its half log of the count.
SHARED = 4.0 * np.pi * SMOOTH[0] * SMOOTH[1] / EVERY
#: Two cells part by JUMP tones at a border where the picture shows a crease; a seen crease FAR_PX off every one of
#: ours is one the model lacks.
JUMP, FAR_PX = 5.0, 8.0
#: The tone's peaks: BINS bins smoothed by PEAK_SMOOTH, a peak holding PEAK_SHARE of the plate at least.
BINS, PEAK_SMOOTH, PEAK_SHARE = 60, 1.5, 0.015
#: The user's reading of a picture, strokes drawn over this tool's own drawing of it (px of the picture; a stroke's
#: half width, its line): 'rounded', where the plates round softly into the eye, no facets there (the upper lid from
#: the outer cheek over the eye onto the inner one, the lower lid likewise); 'plain', where a border the cells show
#: is no crease; 'crease', the creases there are (the outer cheek's heel: its line to the inner cheek and its line
#: down; the inner cheek's, the heel's carried on). A stroke is read MARK_PX wider than drawn.
MARKED = {'persp': {
    'rounded': ((7.0, ((696, 346), (728, 333), (758, 336), (771, 343), (792, 367))),
                (6.0, ((684, 390), (711, 408), (739, 420), (754, 420), (783, 411)))),
    'plain': ((7.0, ((687, 323), (702, 327), (717, 326), (740, 323))), (7.5, ((664, 377), (683, 384), (701, 394), (729, 406))),
              (11.0, ((765, 435), (780, 438), (791, 438)))),
    'crease': ((1.5, ((686, 432), (699, 436), (711, 441), (730, 450))), (1.5, ((690, 490), (690, 462), (691, 455), (694, 442))),
               (1.5, ((755, 457), (759, 463), (764, 469), (771, 478))))}}
MARK_PX = 2.0


def smoothed(lum, mask):
    """(the tone of plate `mask` smoothed inside it alone, its core: CORE_PX inside its edge and off its holes)."""
    bad = np.asarray(nd.binary_dilation(mask & (nd.gaussian_filter(lum, 1.0) < HOLE_TONE), iterations=HOLE_GROW), bool)
    w = (mask & ~bad).astype(float)
    tone = nd.gaussian_filter(lum * w, SMOOTH) / np.maximum(nd.gaussian_filter(w, SMOOTH), 1e-6)
    return tone, np.asarray(nd.binary_erosion(mask, iterations=CORE_PX), bool) & ~bad


def samples(tone, core):
    """(gate coordinates n x 2, tones n, the plate's centre px, (0, 0) of none) of every EVERY-th pixel of a plate's core."""
    ys, xs = np.nonzero(core)
    pick = (xs + 2 * ys) % EVERY == 0
    xs, ys = xs[pick], ys[pick]
    centre = np.array([xs.mean(), ys.mean()]) if len(xs) else np.zeros(2)
    return (np.c_[xs, ys] - centre) / GATE_PX, tone[ys, xs], centre


#: A fit's start: how strongly the tone parts its first cells (from, to, drawn at random), a point's share of the cell it
#: falls in, and what all the cells share; the least spread a plate's tones are parted by: one of a single tone has none.
PARTED_LEAST, PARTED_MOST, OWN, SPREAD, TONE_LEAST = 0.3, 2.0, 0.98, 0.02, 1e-9


def em(xy, tone, k, start):
    """One fit of `k` cells from start `start` over points `xy` and their `tone`: (log likelihood less its parameters'
    cost, rms tones off the cells' own, the gates k x 3, the cells' tones k x 3; both affine in (x, y, 1))."""
    rng, n = np.random.default_rng(start), len(xy)
    a = np.c_[xy, np.ones(n)]
    feat = np.c_[xy, (tone - tone.mean()) / max(tone.std(), TONE_LEAST) * sown.uniform(rng, PARTED_LEAST, PARTED_MOST)]
    mid = feat[rng.choice(n, k, replace=False)]
    lab = np.zeros(n, int)
    for _ in range(6):
        lab = ((feat[:, None] - mid) ** 2).sum(2).argmin(1)
        mid = np.array([feat[lab == i].mean(0) if (lab == i).any() else feat[rng.integers(n)] for i in range(k)])
    gates, tones, r, total = np.zeros((k, 3)), np.zeros((k, 3)), np.eye(k)[lab] * OWN + SPREAD / k, 0.0

    def cost(flat):
        act = a @ flat.reshape(k, 3).T
        act = act - act.max(1, keepdims=True)
        lp = act - np.log(np.exp(act).sum(1))[:, None]
        return -(r * lp).sum() / n + 1e-6 * (flat ** 2).sum(), ((np.exp(lp) - r).T @ a / n).ravel() + 2e-6 * flat      # known(the gradient of 1e-6 times the square)

    for _ in range(ROUNDS):
        for i in range(k):
            aw = a * r[:, i][:, None]
            tones[i] = np.linalg.solve(aw.T @ a + np.diag([RIDGE, RIDGE, 1e-6]), aw.T @ tone)
        off = tone[:, None] - a @ tones.T
        s = max(float(np.sqrt((r * off ** 2).sum() / n)), NOISE)
        gates = minimize(cost, gates.ravel(), jac=True, method='L-BFGS-B', options={'maxiter': GATE_STEPS}).x.reshape(k, 3)
        act = a @ gates.T
        act = act - act.max(1, keepdims=True)
        ll = act - np.log(np.exp(act).sum(1))[:, None] - 0.5 * (off / s) ** 2 - np.log(s)
        top = ll.max(1)
        total = float((top + np.log(np.exp(ll - top[:, None]).sum(1))).sum())
        r = np.exp(ll - top[:, None])
        r /= r.sum(1, keepdims=True)
    own = (a @ gates.T).argmax(1)
    rms = float(np.sqrt(np.mean((tone - (a * tones[own]).sum(1)) ** 2)))
    return total - 0.5 * 6 * k * np.log(n) * SHARED, rms, gates, tones


def fit(xy, tone, ks=KS, starts=STARTS, pool=None):
    """{k: (score, rms, gates, tones)}: the best of `starts` fits (em) for every count of cells in `ks`, run over
    `pool` (an executor) where given; a count past the points' is left out, a cell starting from a point of its own."""
    jobs = [(k, s) for k in ks if k <= len(xy) for s in range(starts)]
    run = functools.partial(_one, xy, tone)
    best: dict[int, tuple] = {}
    for (k, _s), got in zip(jobs, pool.map(run, jobs, chunksize=4) if pool else map(run, jobs)):
        if k not in best or got[0] > best[k][0]:
            best[k] = got
    return best


def _one(xy, tone, job):
    return em(xy, tone, *job)


def likeliest(fits):
    """The count of cells the likelihood, less its parameters' cost, holds best."""
    return max(fits, key=lambda k: fits[k][0])


def cells(shape, centre, gates):
    """The cell every pixel of a picture of `shape` falls in (the highest gate)."""
    ys, xs = np.mgrid[:shape[0], :shape[1]]
    return (np.stack([(xs - centre[0]) / GATE_PX, (ys - centre[1]) / GATE_PX, np.ones(shape)], -1) @ gates.T).argmax(-1)


def borders(mask, centre, gates, tones):
    """(x px, y px, the tones' jump) along the cells' borders inside plate `mask`."""
    lab, out = cells(mask.shape, centre, gates), []
    for dy, dx in ((0, 1), (1, 0)):
        one, two = lab[:lab.shape[0] - dy, :lab.shape[1] - dx], lab[dy:, dx:]
        ys, xs = np.nonzero((one != two) & mask[:one.shape[0], :one.shape[1]] & mask[dy:, dx:])
        at = np.c_[(xs + 0.5 * dx - centre[0]) / GATE_PX, (ys + 0.5 * dy - centre[1]) / GATE_PX, np.ones(len(xs))]
        jump = np.abs((at * (tones[one[ys, xs]] - tones[two[ys, xs]])).sum(1))
        out.append(np.c_[xs + 0.5 * dx, ys + 0.5 * dy, jump])
    return np.vstack(out)


def peaks(tone, core):
    """[(tone, share of the plate %)] of the peaks of a plate's tones: a flat facet gathers its pixels on one tone."""
    h, b = np.histogram(tone[core], bins=BINS)
    h = nd.gaussian_filter1d(h.astype(float), PEAK_SMOOTH)
    return [(round(float(b[i])), round(float(100.0 * h[i] / h.sum()), 1)) for i in range(1, BINS - 1)
            if h[i] > h[i - 1] and h[i] >= h[i + 1] and h[i] > PEAK_SHARE * h.sum()]


def ours(view, plate, mask):
    """[the px line of every crease of the model's `plate` (face_creases) as picture `view` shows it inside `mask`]."""
    from tools.render import face_cranium as fc, face_creases as fcr, face_ray as fr, face_shots as fs
    preset = {name: p for name, p, _file in fs.views()}[view]
    planes, out = fcr.planes(fc.cache_key(), plate), []
    for one, _two, a, b in fcr.CREASES[plate]:
        p = np.linspace(fcr.POINTS[a], fcr.POINTS[b], 60)
        z = planes[one][0] * p[:, 0] + planes[one][1] * p[:, 1] + planes[one][2]
        u, v, _w, _h = fr.project_uv_batch(np.c_[-p[:, 0], p[:, 1], z], preset)
        q = np.c_[u, v]
        on = [0 <= int(y) < mask.shape[0] and 0 <= int(x) < mask.shape[1] and bool(mask[int(y), int(x)]) for x, y in q]
        if sum(on) > 1:
            out.append(q[on])
    return out


def off(points, line):
    """How far each of `points` (n x 2) lies off the polyline `line` (px)."""
    p, q = np.asarray(points, float), np.asarray(line, float)
    a, ab = q[:-1][None], (q[1:] - q[:-1])[None]
    t = np.clip(((p[:, None] - a) * ab).sum(2) / np.maximum((ab ** 2).sum(2), 1e-9), 0.0, 1.0)
    return np.sqrt(((p[:, None] - a - t[..., None] * ab) ** 2).sum(2)).min(1)


def soft(view, points):
    """Which of `points` (n x 2 px of picture `view`) lie where the user marked no crease: a plate rounding softly, or a
    plain face (MARKED)."""
    out = np.zeros(len(points), bool)
    for kind in ('rounded', 'plain'):
        for half, line in MARKED.get(view, {}).get(kind, ()):
            out |= off(points, line) <= half + MARK_PX
    return out


#: The drawing's tones: a seen crease, a border that is none, our lines, and the user's strokes by kind.
CREASE_RGB, PALE_RGB, OURS_RGB = (255, 0, 0), (255, 170, 170), (0, 200, 255)
ROUNDED_RGB, PLAIN_RGB, DRAWN_RGB = (0, 170, 0), (40, 90, 255), (255, 140, 0)
#: What `--out` holds the numbers in.
CELLS_JSON = 'cells.json'


def drawn_off(view, mask, lines):
    """[how far ours lie off each crease the user drew on plate `mask` of picture `view`, px (median along it)]."""
    out = []
    for _half, line in MARKED.get(view, {}).get('crease', ()):
        q = np.array([np.linspace(a, b, 12) for a, b in zip(line[:-1], line[1:])]).reshape(-1, 2)
        if lines and mask[np.rint(q[:, 1]).astype(int), np.rint(q[:, 0]).astype(int)].mean() > 0.5:
            out.append(round(float(np.median(np.sqrt(((q[:, None] - np.vstack(lines)[None]) ** 2).sum(2)).min(1))), 1))
    return out


def apart(seen, lines):
    """{how far the creases seen (borders parting by JUMP) lie off ours px (p50, p90), the share of them FAR_PX off,
    how far ours lie off the seen (p50, p90)}; nothing where either is missing."""
    crease = seen[seen[:, 2] >= JUMP, :2]
    if not len(crease) or not lines:
        return {}
    d = np.sqrt(((crease[:, None] - np.vstack(lines)[None]) ** 2).sum(2))
    return {'seen_to_ours_px': [round(float(v), 1) for v in np.percentile(d.min(1), (50, 90))],      # known(the median and the upper decile)
            'lacking': round(float((d.min(1) > FAR_PX).mean()), 3),
            'ours_to_seen_px': [round(float(v), 1) for v in np.percentile(d.min(0), (50, 90))]}      # known(the median and the upper decile)


def plates(ref_dir, round_dir=None):
    """{view: (the picture, its luminance, {plate: its mask})}: robot_face_1's front picture split from its own traced
    plates, its 3/4 and side pictures from ours in a round's ids pictures (left out without `round_dir`)."""
    from tools.render import face_delta as fd, face_seams as fse, face_shots as fs
    out = {}
    for view, _preset, file in fs.views():
        if view != 'front' and (round_dir is None or not (pathlib.Path(round_dir) / f'ids_{view}.png').is_file() or view == 'back'):
            continue
        with Image.open(pathlib.Path(ref_dir) / file) as im:
            rgb = np.asarray(im.convert('RGB'), float)
        if view == 'front':
            seeds = fse.traced(rgb.shape[:2])
        else:
            with Image.open(pathlib.Path(round_dir or '') / f'ids_{view}.png') as im:
                ids = np.asarray(im.convert('RGB'), int)
            seeds = fse.plates(ids, view) if view in fse.LEFT_FROM else {
                right: m for part, (right, _left) in fse.LOOPS.items()
                for m in [np.all(np.abs(ids - np.array(fd.PART_IDS[part])) < 6, axis=2)] if m.any()}
        ms = fse.split(rgb, seeds)
        out[view] = (rgb, rgb @ np.array([0.299, 0.587, 0.114]), {p: ms[loop] for p, loop in PLATES.items() if loop in ms})
    return out


def read(ref_dir, round_dir=None, ks=KS, starts=STARTS, jobs=None):
    """({view: {plate: its numbers}}, {view: {plate: (borders, our crease lines)}}): every plate of every picture
    fitted over `jobs` processes (the cores the batch is left: tools.dev.background), one whose core a picture shows on
    fewer samples than the least of `ks` left out."""
    from tools.dev import background
    res: dict[str, dict[str, Any]] = {}
    drawn: dict[str, dict[str, Any]] = {}
    with cf.ProcessPoolExecutor(max_workers=jobs or max(1, background.cores()),
                                mp_context=multiprocessing.get_context('spawn')) as pool:
        for view, (_rgb, lum, masks) in plates(ref_dir, round_dir).items():
            for plate, mask in masks.items():
                tone, core = smoothed(lum, mask)
                xy, tn, centre = samples(tone, core)
                fits = fit(xy, tn, ks, starts, pool)
                if not fits:
                    continue
                k = likeliest(fits)
                seen, lines = borders(mask, centre, fits[k][2], fits[k][3]), ours(view, plate, mask)
                rounds = soft(view, seen[:, :2])
                res.setdefault(view, {})[plate] = {
                    'px': int(core.sum()), 'peaks': peaks(tone, core), 'rms': {str(i): round(fits[i][1], 2) for i in sorted(fits)},
                    'likeliest': k, 'creased_borders': round(float((seen[~rounds, 2] >= JUMP).mean()), 3) if (~rounds).any() else 0.0,
                    'soft_borders': round(float(rounds.mean()), 3), 'drawn_to_ours_px': drawn_off(view, mask, lines),
                    **apart(seen[~rounds], lines)}
                drawn.setdefault(view, {})[plate] = (seen, lines)
    return res, drawn


def draw(ref_dir, round_dir, drawn, out, zoom=4):
    """cells_<view>.png in `out`: the plates of each picture, the creases seen red (a border the tones do not part
    at, pale), ours light blue; the user's strokes: rounded green, plain blue, creases orange."""
    out = pathlib.Path(out)
    out.mkdir(parents=True, exist_ok=True)
    for view, (rgb, _lum, masks) in plates(ref_dir, round_dir).items():
        ys, xs = np.nonzero(np.any(list(masks.values()), axis=0))
        x0, y0 = int(xs.min()) - 10, int(ys.min()) - 10
        im = Image.fromarray(rgb.astype(np.uint8)).crop((x0, y0, int(xs.max()) + 10, int(ys.max()) + 10))
        im = im.resize((im.size[0] * zoom, im.size[1] * zoom), Image.Resampling.LANCZOS)
        d = ImageDraw.Draw(im)
        for seen, lines in drawn.get(view, {}).values():
            for x, y, jump in seen:
                q = ((x - x0) * zoom, (y - y0) * zoom)
                d.ellipse((q[0] - 2, q[1] - 2, q[0] + 2, q[1] + 2), fill=CREASE_RGB if jump >= JUMP else PALE_RGB)
            for line in lines:
                d.line([((x - x0) * zoom, (y - y0) * zoom) for x, y in line], fill=OURS_RGB, width=3)
        for kind, colour in (('rounded', ROUNDED_RGB), ('plain', PLAIN_RGB), ('crease', DRAWN_RGB)):
            for _half, line in MARKED.get(view, {}).get(kind, ()):
                d.line([((x - x0) * zoom, (y - y0) * zoom) for x, y in line], fill=colour, width=3)
        im.save(out / f'cells_{view}.png')


def main(argv=None):
    ap = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    ap.add_argument('--ref-dir', required=True, help="robot_face_1's pictures")
    ap.add_argument('--round', help="a face round's directory (its ids pictures split the 3/4 and side pictures)")
    ap.add_argument('--out', help='where cells_<view>.png and cells.json go')
    ap.add_argument('--starts', type=int, default=STARTS, help='the starts each count of cells is fitted from')
    ap.add_argument('--jobs', type=int, help='processes (the cores the batch is left)')
    a = ap.parse_args(argv)
    res, drawn = read(a.ref_dir, a.round, starts=a.starts, jobs=a.jobs)
    for view, rows in res.items():
        for plate, r in rows.items():
            print(f"{view:6s}{plate:7s} {r['px']:5d} px; tone peaks (tone, %) {r['peaks']}")
            print(f"{'':13s} rms by K {r['rms']}; likeliest K {r['likeliest']}, {100 * r['creased_borders']:.0f} % of its borders creased, "
                  f"{100 * r['soft_borders']:.0f} % marked soft; ours off the creases drawn {r['drawn_to_ours_px']} px")
            if 'lacking' in r:
                print(f"{'':13s} seen -> ours p50/p90 {r['seen_to_ours_px']} px, {100 * r['lacking']:.0f} % past {FAR_PX:.0f} px; "
                      f"ours -> seen p50/p90 {r['ours_to_seen_px']} px")
    if a.out:
        draw(a.ref_dir, a.round, drawn, a.out)
        (pathlib.Path(a.out) / CELLS_JSON).write_text(json.dumps(res, indent=1) + '\n', encoding='utf-8', newline='\n')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
