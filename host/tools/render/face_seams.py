"""robot_face_1's black between the panels against ours, seam by seam, and the seam gaps that match it."""
import argparse
import json
import pathlib
from typing import Any

import numpy as np
from PIL import Image
from scipy import ndimage as nd

#: The face plates by part (face_delta.PART_IDS): the loop each is cut as, the robot's right one first.
LOOPS = {'forehead-diamond': ('DIAMOND_LOOP',) * 2, 'forehead-wings': ('TIARA_LOOP',) * 2,
         'face-brows': ('BROW_R_LOOP', 'BROW_L_LOOP'), 'face-inner-cheeks': ('ICHEEK_R_LOOP', 'ICHEEK_L_LOOP'),
         'face-outer-cheeks': ('OCHEEK_R_LOOP', 'OCHEEK_L_LOOP'), 'face-nose': ('NOSE_LOOP',) * 2,
         'face-oled-mouth': ('MOUTH_LOOP',) * 2, 'jaw-chin-cap': ('CHIN_LOOP',) * 2}
#: Where the robot's left side begins in a view's picture (px): the midline in front, past the nose in 3/4.
LEFT_FROM = {'front': 448.0, 'persp': 870.0}
#: The pictures' dark (luminance under DARK): what both show between the panels. Our plates shrunk SEED_PX seed the
#: split of either picture along it, nothing a plate past REACH_PX from them; a seam is two plates' spine within
#: SPAN_PX across, at least MIN_PX points long.
DARK, SEED_PX, REACH_PX, SPAN_PX, MIN_PX = 50.0, 8, 25, 30.0, 25
#: Seams the seam audit (face_invariants.seam_continuity_audit: the caps' planes within 0.65 mm on the line midway)
#: holds narrower than robot_face_1's black: their plates meet at an angle, so the planes part the more the wider the
#: gap (tiara|brow 0.87 mm at 2.8 mm, inner|outer cheek 0.74 at 3.1): kept at face_partition.GAP_MM until the user
#: settles it.
HELD = ('BROW_L_LOOP|TIARA_LOOP', 'ICHEEK_L_LOOP|OCHEEK_L_LOOP')


#: A plate's piece of fewer pixels than this in a view is none of it.
PLATE_PX = 1500


def plates(ids, view):
    """{loop: our plate's mask} in a view's ids picture (face_shots)."""
    from tools.render import face_delta as fd
    out = {}
    for part, (right, left) in LOOPS.items():
        res: Any = nd.label(np.all(np.abs(ids - np.array(fd.PART_IDS[part])) < 6, axis=2))
        lab, n = res[0], int(res[1])
        for k in range(1, n + 1):
            m = lab == k
            if m.sum() >= PLATE_PX:
                nm = left if float(np.nonzero(m)[1].mean()) > LEFT_FROM[view] else right
                out[nm] = out.get(nm, np.zeros_like(m)) | m
    return out


def traced(shape):
    """{loop: robot_face_1's own plate as traced in its front picture} (face_contours), as masks of `shape`."""
    from PIL import ImageDraw

    from tools.render import face_contours as fcon
    out = {}
    for nm in {nm for pair in LOOPS.values() for nm in pair}:
        im = Image.new('L', (shape[1], shape[0]), 0)
        ImageDraw.Draw(im).polygon([tuple(p) for p in fcon.traced_loop(nm)], fill=1)
        out[nm] = np.asarray(im, bool)
    return out


#: How far robot_face_1's picture is smoothed before its dark, its white or its amber is told (px).
SOFT_PX = 0.8


def split(rgb, seeds):
    """{loop: the plate a picture shows}: the picture split along its dark from our plates `seeds`."""
    lum = nd.gaussian_filter(np.asarray(rgb, float) @ np.array([0.299, 0.587, 0.114]), SOFT_PX)
    names, markers, near = sorted(seeds), np.zeros(lum.shape, np.int32), np.zeros(lum.shape, bool)
    for i, nm in enumerate(names, 1):
        markers[np.asarray(nd.binary_erosion(seeds[nm], iterations=SEED_PX), bool)] = i
        near |= seeds[nm]
    markers[(lum < DARK) | ~np.asarray(nd.binary_dilation(near, iterations=REACH_PX), bool)] = -1
    lab, out = nd.watershed_ift((255.0 - np.clip(lum, 0.0, 255.0)).astype(np.uint8), markers), {}
    for i, nm in enumerate(names, 1):
        m = nd.binary_fill_holes(nd.binary_opening((lab == i) & (lum >= DARK), iterations=1))
        res: Any = nd.label(m)
        cc, n = res[0], int(res[1])
        out[nm] = cc == 1 + int(np.argmax(nd.sum(m, cc, range(1, n + 1)))) if n else m
    return out


def black(ms):
    """{'A|B': (points, the black's median width across its spine px)} of every seam between the plates `ms`."""
    from tools.render import face_partition as fpart
    every = np.zeros(next(iter(ms.values())).shape, bool)
    for m in ms.values():
        every |= m
    names, out = sorted(ms), {}
    dist = {nm: np.asarray(nd.distance_transform_edt(~ms[nm]), float) for nm in names}
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            spine = (np.abs(dist[a] - dist[b]) <= 0.75) & (dist[a] + dist[b] < SPAN_PX) & ~every
            if spine.sum() >= MIN_PX:
                key = '|'.join(sorted((str(fpart.MIRROR.get(a, a)), str(fpart.MIRROR.get(b, b)))))
                out.setdefault(key, []).append((int(spine.sum()), float(np.median((dist[a] + dist[b])[spine]))))
    return {k: (sum(n for n, _w in v), float(np.average([w for _n, w in v], weights=[n for n, _w in v]))) for k, v in out.items()}


def measure(round_dir):
    """Per view and seam robot_face_1's black and ours (px across; each picture split along its dark, robot_face_1's
    front from its own traced plates, the rest from ours) and their ratio, a recessed plate's left out; each view's
    worst seam (the ratio off 1)."""
    from tools.render import face_partition as fpart
    round_dir, res = pathlib.Path(round_dir), {}
    for view in LEFT_FROM:
        with Image.open(round_dir / f'ref_ours_{view}.png') as comp_im:
            comp = np.asarray(comp_im.convert('RGB'), float)
        with Image.open(round_dir / f'ids_{view}.png') as ids_im:
            seeds = plates(np.asarray(ids_im.convert('RGB'), int), view)
        w = comp.shape[1] // 2
        ref = black(split(comp[:, :w], traced((comp.shape[0], w)) if view == 'front' else seeds))
        ours = black(split(comp[:, w:], seeds))
        rows = {k: {'ref': round(ref[k][1], 2), 'ours': round(ours[k][1], 2), 'ratio': round(ref[k][1] / ours[k][1], 3)}
                for k in sorted(set(ref) & set(ours)) if not any(nm in fpart.RECESSED for nm in k.split('|'))}
        res[view] = rows
        res[f'{view}_worst'] = round(max((abs(r['ratio'] - 1.0) for r in rows.values()), default=0.0), 3)
    return res


def write(round_dir, only=(), lo=0.5, hi=2.5):
    """Each seam's gap (face_partition.gap_mm) scaled by robot_face_1's black over ours in front, where its plates are
    its own traced ones (within `lo`..`hi`), a HELD seam left at GAP_MM, the seams `only` names alone if any, into
    face_calibration.json; what was written."""
    from tools.render import face_calibration as fcal, face_partition as fpart
    rows = measure(round_dir)['front']
    gaps = {k: v for k, v in fpart.SEAM_GAPS_MM.items() if k not in HELD}
    for k in sorted((set(rows) & set(only or rows)) - set(HELD)):
        gaps[k] = fpart.gap_mm(*k.split('|')) * min(max(rows[k]['ratio'], lo), hi)
    fcal.update_calibration(seam_gaps_mm=gaps)
    return gaps


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('round_dir', help="a face round's output (its ref_ours_* and ids_* pictures)")
    ap.add_argument('--write', action='store_true', help='scale the seam gaps by the front ratios into the calibration')
    ap.add_argument('--seam', action='append', default=[], help="with --write, only this seam ('A_LOOP|B_LOOP'; repeat)")
    a = ap.parse_args(argv)
    print(json.dumps(write(a.round_dir, a.seam) if a.write else measure(a.round_dir), indent=1))


if __name__ == '__main__':
    main()
