"""Head pictures against robot_face_1's: edges overlaid, luminance apart, regions zoomed."""
import pathlib

import numpy as np
from PIL import Image
from scipy import ndimage as nd

#: Regions shown zoomed per picture (native px u0, u1, v0, v1): the parts the user keeps checking.
REGIONS = {
    'front': {'eyes': (200, 700, 430, 580), 'nose': (370, 530, 380, 730), 'cheeks': (260, 640, 420, 740)},
    'side': {'eye_cheek': (780, 960, 360, 580), 'brow': (700, 900, 250, 420), 'mouth': (700, 960, 520, 760)},
    'persp': {'eyes': (680, 960, 280, 480), 'nose_cheek': (760, 900, 380, 540), 'face': (640, 1000, 180, 680)},
}
#: An edge: the smoothed luminance gradient over EDGE_SHARE of the picture's EDGE_PCT-th percentile.
EDGE_SHARE, EDGE_PCT = 0.22, 99.5
#: The heat map's colours from no difference to 128 levels apart.
HEAT = np.array([(0, 0, 4), (80, 18, 123), (182, 54, 121), (251, 136, 97), (252, 253, 191)], float)


#: How far a round's picture is smoothed before an opening's dark or a seam's valley is read (px).
SOFT_PX = 0.7


def halves(path):
    """The reference and ours of a reference | ours picture, as float RGB."""
    with Image.open(path) as im:
        a = np.asarray(im.convert('RGB'), float)
    w = a.shape[1] // 2
    return a[:, :w], a[:, w:2 * w]


def lum(a):
    """Luminance of an RGB array."""
    return a @ np.array([0.299, 0.587, 0.114])


def edges(L):
    """The picture's edges: the 1 px smoothed gradient past EDGE_SHARE of its 99.5th percentile."""
    g = nd.gaussian_filter(L, 1.0)
    m = np.hypot(nd.sobel(g, 0), nd.sobel(g, 1))
    return m > EDGE_SHARE * np.percentile(m, EDGE_PCT)


#: The overlay: how bright the reference's grey lies under its edges, and their tones: its own, ours, both's.
GREY_SHARE, REF_RGB, OUR_RGB, BOTH_RGB = 0.35, (255, 40, 40), (40, 220, 255), (255, 255, 255)


def overlay(ref, ours):
    """Reference edges red, ours cyan, both white over the reference's grey, and the counts of each."""
    er, eo = edges(lum(ref)), edges(lum(ours))
    out = np.repeat((GREY_SHARE * lum(ref))[:, :, None], 3, 2)
    out[er & ~eo], out[eo & ~er], out[er & eo] = REF_RGB, OUR_RGB, BOTH_RGB
    return out.astype(np.uint8), {'edges_only_ref': int((er & ~eo).sum()), 'edges_only_ours': int((eo & ~er).sum()),
                                  'edges_both': int((er & eo).sum())}


def heat(ref, ours):
    """|luminance apart| as a heat map, 0 to 128 levels."""
    t = np.clip(np.abs(lum(ref) - lum(ours)) / 128.0, 0.0, 1.0) * (len(HEAT) - 1)
    k = np.clip(t, 0, len(HEAT) - 2).astype(np.intp)
    f = (t - k)[:, :, None]
    return ((1.0 - f) * HEAT[k] + f * HEAT[k + 1]).astype(np.uint8)


def _zoom(arr, box, k):
    u0, u1, v0, v1 = box
    return Image.fromarray(np.asarray(arr, np.uint8)[v0:v1, u0:u1]).resize(((u1 - u0) * k, (v1 - v0) * k),
                                                                          Image.Resampling.LANCZOS)


#: A pixel lies apart past this many levels of luminance (share_dlum_40).
APART_LUM = 40


def write(view, pair_path, out, k=3):
    """diff_<view>.png (edges | heat | ours) and zoom_<view>_<region>.png (reference | ours | edges, x k) in `out`;
    the picture's numbers."""
    ref, ours = halves(pair_path)
    ov, stats = overlay(ref, ours)
    out = pathlib.Path(out)
    Image.fromarray(np.concatenate([ov, heat(ref, ours), ours.astype(np.uint8)], 1)).save(out / f'diff_{view}.png')
    for name, box in REGIONS.get(view, {}).items():
        tiles = [_zoom(a, box, k) for a in (ref, ours, ov)]
        sheet = Image.new('RGB', (sum(t.size[0] for t in tiles), tiles[0].size[1]))
        for i, t in enumerate(tiles):
            sheet.paste(t, (i * t.size[0], 0))
        sheet.save(out / f'zoom_{view}_{name}.png')
    d = np.abs(lum(ref) - lum(ours))
    return {**stats, 'mean_dlum': round(float(d.mean()), 2), 'share_dlum_40': round(float((d > APART_LUM).mean()), 4)}
