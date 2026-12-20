"""A face's reference pictures: found in a folder, cut off their ground, laid on the views' own sizes."""
import json
import pathlib
from typing import Any

import numpy as np
from PIL import Image
from scipy import ndimage

from tools.render import face_delta as fd
from tools.render.face_delta_refs import STUDIO_RGBA

#: Canonical view targets `(preset_id, (width, height), filename keywords)` for automatic reference discovery.
VIEW_SPECS: dict[str, tuple[str, tuple[int, int], tuple[str, ...]]] = {
    'FRONT': ('front', (896, 1200), ('front', '0deg', 'fwd', 'anterior')),
    'SIDE': ('profile90', (1200, 896), ('side', 'profile', '90deg', 'lateral')),
    'PERSP': ('threeQuarter', (1200, 896), ('persp', 'perspective', '3q', 'quarter', '45deg', 'three')),
    'BACK': ('rear', (896, 1200), ('back', 'rear', '180deg', 'posterior')),
}
_IMG_EXTS = frozenset(('.png', '.jpg', '.jpeg', '.webp', '.bmp'))


#: The file that names a reference's views, where its folder holds one.
VIEWS_JSON = 'views.json'


def discover_references(ref_dir, views=None):
    """Discover multi-view reference image paths inside `ref_dir` (manifest JSON or filename matching)."""
    root = pathlib.Path(ref_dir)
    if views:
        return {k.upper(): (root / v if not pathlib.Path(v).is_absolute() else pathlib.Path(v)) for k, v in views.items()}
    manifest = root / VIEWS_JSON
    if manifest.is_file():
        raw = json.loads(manifest.read_text(encoding='utf-8'))
        return {k.upper(): (root / v if not pathlib.Path(v).is_absolute() else pathlib.Path(v)) for k, v in raw.items()}
    files = sorted(p for p in root.iterdir() if p.is_file() and p.suffix.lower() in _IMG_EXTS)
    found: dict[str, pathlib.Path] = {}
    for vname, (_pid, _sz, keys) in VIEW_SPECS.items():
        for p in files:
            low = p.stem.lower()
            if any(k in low for k in keys):
                found[vname] = p
                break
    return found


#: A picture is cut out already where some alpha is under CUT_OUT; of one that is not, what lies within a distance of its
#: border's median colour is ground: MADS times the border's own spread (at least SPREAD_LEAST) and SPREAD_OVER over its
#: middle, no less and no more than these (channels' distance).
CUT_OUT, MADS, SPREAD_LEAST, SPREAD_OVER, GROUND_LEAST, GROUND_MOST = 240, 4.5, 3.0, 12.0, 18.0, 65.0


def extract_fg_rgba(img, target_size):
    """Extract foreground alpha (supporting transparent RGBA or opaque studio RGB) and normalize canvas."""
    rgba = np.asarray(img.convert('RGBA'), np.uint8)
    alpha = rgba[..., 3]
    if int(alpha.min()) < CUT_OUT:
        fg = alpha > 127
    else:
        rgb = rgba[..., :3].astype(np.float32)
        h = rgb.shape[0]
        # Sample top + upper-half side borders only (bust/shoulders exit the bottom edge)
        border = np.vstack([rgb[0, :], rgb[:h // 2, 0], rgb[:h // 2, -1]])
        bg_med = np.median(border, axis=0)
        b_dist = np.linalg.norm(border - bg_med[None, :], axis=1)
        mad = float(np.median(np.abs(b_dist - float(np.median(b_dist)))))
        thr = max(GROUND_LEAST, min(GROUND_MOST, float(np.median(b_dist)) + MADS * max(mad, SPREAD_LEAST) + SPREAD_OVER))
        res_l: Any = ndimage.label(np.linalg.norm(rgb - bg_med[None, None, :], axis=2) <= thr)
        lbl = np.asarray(res_l[0], np.int64)
        edge_ids = np.unique(np.concatenate([lbl[0, :], lbl[:h // 2, 0], lbl[:h // 2, -1]]))
        is_bg = np.isin(lbl, edge_ids[edge_ids > 0])
        fg = np.asarray(ndimage.binary_opening(ndimage.binary_fill_holes(~is_bg), iterations=1), dtype=bool)
        rgba = rgba.copy()
        rgba[..., 3] = np.where(fg, 255, 0).astype(np.uint8)

    tw, th = int(target_size[0]), int(target_size[1])
    src = Image.fromarray(rgba, mode='RGBA')
    if src.size != (tw, th):
        sc = min(tw / max(1, src.size[0]), th / max(1, src.size[1]))
        nw, nh = max(1, int(round(src.size[0] * sc))), max(1, int(round(src.size[1] * sc)))
        resized = src.resize((nw, nh), Image.Resampling.LANCZOS)
        canvas = Image.new('RGBA', (tw, th), (0, 0, 0, 0))
        canvas.paste(resized, ((tw - nw) // 2, (th - nh) // 2))
        src = canvas
    out_rgba = np.asarray(src, np.uint8)
    bg_img = Image.new('RGBA', (tw, th), STUDIO_RGBA)
    bg_img.alpha_composite(src)
    return out_rgba, np.asarray(bg_img.convert('RGB'), np.uint8), (out_rgba[..., 3] > 127)


def load_face_refs(ref_dir, views=None):
    """Load, normalize and auto-classify (`panels` vs `silhouette`) multi-view references for any face."""
    found = discover_references(ref_dir, views)
    if 'FRONT' not in found or 'SIDE' not in found:
        raise FileNotFoundError(f'Reference directory {ref_dir!r} requires at least FRONT and SIDE views; found {sorted(found)}')
    refs: dict[str, dict[str, Any]] = {}
    panel_hits = 0
    for vname, path in found.items():
        pid, sz, _ks = VIEW_SPECS[vname]
        with Image.open(path) as im:
            rgba, rgb, fg = extract_fg_rgba(im, sz)
        try:
            seg = fd.segment_reference_panels(rgba, pid)
        except Exception:
            seg = {}
        panel_hits += len(seg)
        refs[vname] = {'path': str(path), 'preset_id': pid, 'rgba': rgba, 'rgb': rgb, 'fg': fg, 'seg': seg}
    mode = 'panels' if panel_hits >= 6 else 'silhouette'
    return refs, mode
