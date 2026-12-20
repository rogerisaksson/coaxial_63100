"""The inner cheek's seams in depth: robot_face_1's side picture against ours, row by row."""
import numpy as np
from PIL import Image
from scipy import ndimage as nd

#: A seam in robot_face_1's side picture: a column darker than the brightest within 7 px either side by this much.
VALLEY_LUM = 25.0
#: A row counts when its offset lies within this many mm of the median of its six neighbours (the valley found on
#: it is the seam, not a screw or a nostril's shadow).
RUN_MM = 4.0


#: Two points 10 mm apart in depth on the midline (canonical mm), by which the side camera's scale is read.
SCALE_FROM, SCALE_TO = (0.0, 120.0, 40.0), (0.0, 120.0, 50.0)


def px_per_mm():
    """The side camera's px per mm of depth."""
    from tools.render import face_ray as fr
    u = fr.project_uv_batch(np.array([SCALE_FROM, SCALE_TO]), 'profile90')[0]
    return abs(float(u[1] - u[0])) / 10.0


def valleys(row):
    """Columns of a luminance row darker than the brightest within 7 px either side by VALLEY_LUM."""
    return [c for c in range(8, len(row) - 8) if row[c] == row[c - 2:c + 3].min()
            and min(row[c - 7:c].max(), row[c + 1:c + 8].max()) - row[c] > VALLEY_LUM]


def _consistent(rows, key):
    d = np.array([r[key] for r in rows], float)
    keep = []
    for i in range(len(d)):
        nb = np.r_[d[max(0, i - 3):i], d[i + 1:i + 4]]
        nb = nb[np.isfinite(nb)]
        keep.append(bool(np.isfinite(d[i]) and len(nb) and abs(d[i] - np.median(nb)) < RUN_MM))
    return d[np.array(keep, bool)] if keep else d[:0]


#: How far the side picture is smoothed (px); a pixel is a part's where its channels lie this near its id, summed.
SOFT_PX, ID_NEAR = 0.7, 40


def measure(pair_path, ids_path):
    """Per row of the side picture through the inner cheek: its front (nose) and back (outer cheek) edges in ours
    (the part-id map) and robot_face_1's seams there (the front-most valley between 12 mm behind our back edge and
    4 mm before our front one, and the next one 2 mm behind that), with how far forward ours stands (mm, + = ours in
    front); per seam the consistent rows' count, median and largest offset."""
    from tools.render import face_delta as fd, face_diffs as fdf
    ref, _ours = fdf.halves(pair_path)
    L = nd.gaussian_filter(fdf.lum(ref), SOFT_PX)
    with Image.open(ids_path) as ids_im:
        ids = np.asarray(ids_im.convert('RGB'), int)
    hit = lambda pid: np.abs(ids - np.array(fd.PART_IDS[pid])).sum(2) < ID_NEAR
    cheek, nose, k = hit('face-inner-cheeks'), hit('face-nose'), px_per_mm()
    rows = []
    for r in np.nonzero(cheek.any(1))[0]:
        cols = np.nonzero(cheek[r])[0]
        front, back = int(cols.max()) + 1, int(cols.min())
        if not nose[r, front:front + 4].any():
            continue
        v = [c for c in valleys(L[r]) if back - 12.0 * k <= c <= front + 4.0 * k]
        if not v:
            continue
        seam = max(v)
        behind = [c for c in v if c < seam - 2.0 * k]
        rows.append({'row': int(r), 'front': front, 'ref_front': seam, 'd_front': (front - seam) / k, 'back': back,
                     'ref_back': max(behind) if behind else None,
                     'd_back': (back - max(behind)) / k if behind else float('nan')})
    out: dict = {'rows': rows}
    for name, key in (('nose_seam', 'd_front'), ('outer_seam', 'd_back')):
        d = _consistent(rows, key)
        out[name] = {'n': int(len(d)), 'p50': round(float(np.median(d)), 2) if len(d) else None,
                     'max_abs': round(float(np.abs(d).max()), 2) if len(d) else None}
    return out
