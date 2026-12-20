"""The eye openings against robot_face_1's (front picture): outline, overlap, corners, lids."""
import pathlib
from typing import Any

import numpy as np
from PIL import Image
from scipy import ndimage as nd

#: The eyes' boxes in the front picture (u0, u1, v0, v1): the head's left eye (the picture's right) and right eye.
EYES = {'L': (500, 700, 430, 580), 'R': (200, 400, 430, 580)}
#: Outlines traced UP times finer than the picture; the seam grooves that join an opening from above and below are
#: cut where a disc SPUR_PX across does not pass, away from the corners (the outer 15 % at either end).
UP, SPUR_PX = 4, 20
#: Where across an opening its lids are read (shares of its width from the outer corner).
LID_AT = (0.2, 0.35, 0.5, 0.65, 0.8)


#: How far the picture is smoothed before its dark is told (px); the corners, this share of the opening at either end.
SOFT_PX, CORNERS = 0.7, 0.15


def opening(L, box):
    """The eye opening in luminance picture L within `box`: the dark through the box's centre at half way between
    the plate's white and the eye's dark, holes filled, the seam grooves cut off; a mask UP times finer."""
    u0, u1, v0, v1 = box
    sub = nd.gaussian_filter(np.asarray(L, float)[v0:v1, u0:u1], SOFT_PX)
    big = np.asarray(nd.zoom(sub, UP, order=3, mode='nearest', grid_mode=True), float)
    dark = big < 0.5 * (np.percentile(sub, 90) + np.percentile(sub, 8))
    found: Any = nd.label(dark)
    lab, n = found
    k = lab[big.shape[0] // 2, big.shape[1] // 2] or 1 + int(np.argmax(nd.sum(dark, lab, range(1, n + 1))))
    eye = np.asarray(nd.binary_fill_holes(lab == k), bool)
    r = SPUR_PX * UP // 2
    yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
    core = np.asarray(nd.binary_opening(eye, structure=xx * xx + yy * yy <= r * r), bool)
    xs = np.nonzero(eye.any(0))[0]
    middle = np.zeros_like(eye)
    middle[:, int(xs.min() + CORNERS * np.ptp(xs)):int(xs.max() - CORNERS * np.ptp(xs))] = True
    eye &= ~(middle & ~core)
    parts: Any = nd.label(eye)
    lab2, n2 = parts
    return lab2 == 1 + int(np.argmax(nd.sum(eye, lab2, range(1, n2 + 1))))


def shape(mask, box, side):
    """An opening's extent, width over height, corners and lid heights in front px (the outer corner is the end
    away from the nose: the least x for the right eye, the most for the left)."""
    ys, xs = np.nonzero(mask)
    u = box[0] + (xs + 0.5) / UP
    v = box[2] + (ys + 0.5) / UP
    w, h = float(np.ptp(u)), float(np.ptp(v))
    end = lambda pick: (round(float(pick(u)), 2), round(float(v[u == pick(u)].mean()), 2))
    outer, inner = (end(np.min), end(np.max)) if side == 'R' else (end(np.max), end(np.min))
    lids = []
    for f in LID_AT:
        x = outer[0] + f * (inner[0] - outer[0])
        col = v[np.abs(u - x) < 0.5 / UP + 1e-9]
        lids.append((round(float(col.min()), 2), round(float(col.max()), 2)) if len(col) else (None, None))
    return {'width': round(w, 2), 'height': round(h, 2), 'aspect': round(w / max(h, 1e-9), 3), 'outer': outer,
            'inner': inner, 'lids': lids}


#: The picture of both eyes, and the outlines' tones in it: robot_face_1's, ours.
EYES_PNG, REF_RGB, OUR_RGB = 'eyes.png', (255, 60, 60), (60, 230, 255)


def measure(pair_path, out=None, k=3):
    """Both eyes, robot_face_1's and ours: overlap (IoU), shapes, and the worst overlap and width-over-height
    mismatch; with `out`, eyes.png (ours, robot_face_1's outlines red and ours cyan, x k)."""
    from tools.render import face_diffs as fdf
    ref, ours = fdf.halves(pair_path)
    res, masks = {}, {}
    for side, box in EYES.items():
        a, b = opening(fdf.lum(ref), box), opening(fdf.lum(ours), box)
        res[side] = {'iou': round(float((a & b).sum() / max((a | b).sum(), 1)), 4), 'ref': shape(a, box, side),
                     'ours': shape(b, box, side)}
        masks[side] = (a, b)
    res['min_iou'] = min(res[s]['iou'] for s in EYES)
    res['max_aspect_off'] = round(max(abs(res[s]['ours']['aspect'] / res[s]['ref']['aspect'] - 1.0) for s in EYES), 4)
    res['max_aspect_over'] = round(max(res[s]['ours']['aspect'] / res[s]['ref']['aspect'] - 1.0 for s in EYES), 4)
    if out is not None:
        _overlay(ours, masks, pathlib.Path(out) / EYES_PNG, k)
    return res


def _overlay(ours, masks, path, k):
    u0, u1 = min(b[0] for b in EYES.values()), max(b[1] for b in EYES.values())
    v0, v1 = min(b[2] for b in EYES.values()), max(b[3] for b in EYES.values())
    pic = np.repeat(np.repeat(0.5 * ours[v0:v1, u0:u1], k, 0), k, 1)
    for side, (a, b) in masks.items():
        bu, bv = EYES[side][0] - u0, EYES[side][2] - v0
        for m, col in ((a, REF_RGB), (b, OUR_RGB)):
            ys, xs = np.nonzero(m ^ np.asarray(nd.binary_erosion(m), bool))
            py = ((bv + (ys + 0.5) / UP) * k).astype(int).clip(0, pic.shape[0] - 1)
            px = ((bu + (xs + 0.5) / UP) * k).astype(int).clip(0, pic.shape[1] - 1)
            pic[py, px] = col
    Image.fromarray(pic.astype(np.uint8)).save(path)
