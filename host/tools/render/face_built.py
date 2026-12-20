"""Parametric mechanical head CAD with stereo gimbals, bolted armor and curved OLED displays."""
import argparse
import math
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import face_cranium as fc, face_honeycomb as fh, face_laid as fl, neck_mount as nm  # noqa: E402
from tools.render.face_drives import expressions_posed, eye_oled_local, eyes_posed, oled_driver_module  # noqa: E402
from tools.render.robot_worn import NECK_RINGS  # noqa: E402

#: Each expression's blendshapes, shares of their travel.
PRESETS: dict[str, dict[str, Any]] = {
    'neutral': {'gaze': (0.0, 0.0, 0.02), 'blink': 0.0, 'brow_lift': 0.0, 'brow_tilt': 0.0, 'smile': 0.0, 'jaw_open': 0.0},
    'smile': {'gaze': (0.0, -0.03, 0.05), 'blink': 0.22, 'brow_lift': 0.64, 'brow_tilt': 0.56, 'smile': 1.0, 'jaw_open': 0.14},
    'curious': {'gaze': (0.24, -0.10, 0.06), 'blink': 0.0, 'brow_lift': 1.0, 'brow_tilt': 1.0, 'smile': 0.24, 'jaw_open': 0.30},
    'focused': {'gaze': (0.0, 0.12, 0.14), 'blink': 0.54, 'brow_lift': -0.95, 'brow_tilt': -1.0, 'smile': -0.20, 'jaw_open': 0.0},
    'speaking': {'gaze': (-0.10, -0.03, 0.05), 'blink': 0.08, 'brow_lift': 0.42, 'brow_tilt': 0.26, 'smile': 0.48, 'jaw_open': 0.84},
}

STATIC_PLATE_KEYS = ('cranium_frontal', 'cranium_dome', 'cranium_occipital', 'left_temporal', 'right_temporal',
                     'left_mastoid', 'right_mastoid', 'left_orbital_pillar', 'right_orbital_pillar',
                     'nasal_bridge', 'left_maxilla', 'right_maxilla', 'oled_bezel', 'oled_screen')
_NECK_CACHE: dict = {}
#: Parts read here by the print set and the head's suites.
_ = (eye_oled_local, oled_driver_module)


def head_parts(gaze=(0.0, 0.0, 0.02), blink=0.0, brow_lift=0.0, brow_tilt=0.0, smile=0.0, jaw_open=0.0, plates=True):
    """Return `{name: [(tri, rgb)]}` of the mechanical head in `head` local frame (m)."""
    out = {'chassis': fl.chassis_static(), 'compute_heatsink': fl.compute_heatsink(), **fl.ear_microphones(), **eyes_posed(gaze)}
    expr = expressions_posed(blink, brow_lift, brow_tilt, smile, jaw_open)
    return ({**out, 'inner_liner': fl.inner_liner(), **fl.static_plates(), **expr} if plates
            else {**out, **{k: v for k, v in expr.items() if k.endswith(('_servos', '_linkages', '_pcb'))}})


#: The neck turns from its foot up (m over its origin): its yaw taken up between YAW_FROM and YAW_OVER over it, its nod
#: between NOD_FROM and NOD_OVER over it; the yaw's axis, how far ahead.
YAW_FROM, YAW_OVER, NOD_FROM, NOD_OVER, YAW_AHEAD = 0.016, 0.032, 0.036, 0.061, 0.012


def neck_skin_tris(nod=0.0, head_yaw=0.0):
    from coaxial.graphics import lit
    from coaxial.graphics.shapes import finer, loft
    np, (nt, hr, *_r) = fl.np_mod(), fl.anchors()
    # known(form: the worn neck's rings from foot to top and their step, the skin's poles, m)
    c, tris, _uv, _m = loft(finer(NECK_RINGS, -0.040, 0.048, 0.004), lit.paint(fh.NECK_SKIN), poles=(-0.044, 0.050))
    yn = c[:, 1].copy()
    # known(form: the skin's width and depth, shares of the worn neck's, and how far back it stands, m)
    c[:, 0], c[:, 2] = c[:, 0] * 0.38, c[:, 2] * 0.38 - 0.022
    if head_yaw:
        wy = np.clip((yn - YAW_FROM) / YAW_OVER, 0.0, 1.0)
        a, dx, dz = np.radians(head_yaw * wy * wy * (3.0 - 2.0 * wy)), c[:, 0] - hr[0], c[:, 2] - hr[2]
        c[:, 0], c[:, 2] = hr[0] + np.cos(a) * dx + np.sin(a) * dz, hr[2] - np.sin(a) * dx + np.cos(a) * dz
    if nod:
        wn = np.clip((yn + NOD_FROM) / NOD_OVER, 0.0, 1.0)
        a, cy, cz = np.radians(nod * wn * wn * (3.0 - 2.0 * wn)), c[:, 1].copy(), c[:, 2].copy()
        c[:, 1], c[:, 2] = np.cos(a) * cy - np.sin(a) * cz, np.sin(a) * cy + np.cos(a) * cz
    pts, ntv = c + np.asarray(nt, float), np.asarray(nt, float)
    return [(pts[t], fh.BAFFLE_DARK) for t in tris] + [(t + ntv, col) for t, col in neck_armor_local(nod=nod, head_yaw=head_yaw)]


def neck_armor_local(nod=0.0, head_yaw=0.0):
    """Build articulated cervical spine, side blades, throat hoses and bust."""
    np, ck = fl.np_mod(), fc.cache_key()
    if not ck[4] and ck not in _NECK_CACHE:
        _NECK_CACHE.clear()
        _NECK_CACHE[ck] = [t for ts in fc.neck_armor_panels().values() for t in ts]
    tris = [t for ts in fc.neck_armor_panels().values() for t in ts] if ck[4] else _NECK_CACHE[ck]
    if not nod and not head_yaw:
        return tris
    out = []
    for t, col in tris:
        c = np.asarray(t, float).copy()
        yn = c[:, 1].copy()
        if head_yaw:
            wy = np.clip((yn - YAW_FROM) / YAW_OVER, 0.0, 1.0)
            a, dx, dz = np.radians(head_yaw * wy * wy * (3.0 - 2.0 * wy)), c[:, 0].copy(), c[:, 2] - YAW_AHEAD
            c[:, 0], c[:, 2] = np.cos(a) * dx + np.sin(a) * dz, YAW_AHEAD - np.sin(a) * dx + np.cos(a) * dz
        if nod:
            wn = np.clip((yn + NOD_FROM) / NOD_OVER, 0.0, 1.0)
            a, cy, cz = np.radians(nod * wn * wn * (3.0 - 2.0 * wn)), c[:, 1].copy(), c[:, 2].copy()
            c[:, 1], c[:, 2] = np.cos(a) * cy - np.sin(a) * cz, np.sin(a) * cy + np.cos(a) * cz
        out.append((c, col))
    return out


def posed(preset=None, nod=0.0, head_yaw=0.0, plates=True, include_neck=True, **kwargs):
    kw = {**PRESETS[preset or 'neutral'], **kwargs}
    nt, _hr, ht, *_r = fl.anchors()
    ry, rx = fh.rot('y', math.radians(float(head_yaw))), fh.rot('x', math.radians(float(nod)))
    out = {k: (fh.turn_tris(fh.turn_tris(ts, ry, (0.0, 0.0, 0.0), ht), rx, nt) if nod else fh.turn_tris(ts, ry, (0.0, 0.0, 0.0), ht))
           for k, ts in head_parts(plates=plates, **kw).items()}
    if include_neck:
        from tools.render import robot_worn as rw
        nmp = nm.posed(nod=nod, turn=head_yaw)
        for k in ('crown', 'head drive', 'head ring', 'carrier'):
            out['mount_' + k.replace(' ', '_')] = rw.apply_livery(nmp[k])
        out['neck_skin'] = neck_skin_tris(nod=nod, head_yaw=head_yaw)
    return out


#: The creases the parts are shaded over (deg between neighbouring facets): a part's where no other is said, its white
#: plates'; the flat plates' and the displays', the crown's and the neck's, the rest's; white facets', within the
#: FACET_COS cosine of each other, and the others'.
CREASE_DEG, WHITE_DEG, FLAT_DEG, CROWN_DEG, REST_DEG, FACET_COS, OTHERS_DEG = 58.0, 3.5, 68.0, 44.0, 50.0, 0.9985, 26.0
#: The colours that shine: a screw's washer and the camera's glint; an eye display's blue from HARD_BLUE up, and the
#: mouth's red from GLOW_RED up, which glows.
WASHER_RGB, GLINT_RGB, HARD_BLUE, GLOW_RED = (90, 96, 104), (236, 244, 255), 36, 120


def _normals(raw, cols, crease=CREASE_DEG, wh_crease=WHITE_DEG):
    from tools.render import face_shaded, robot_worn as rw
    return face_shaded.porcelain_split_normals(raw, cols, crease, rw, wh_crease)


def lit_mesh(parts_dict):
    """Pack `{name: [(tri, rgb)]}` into `(positions, normals, uv, materials, index)` for `gpu.LitRaster`."""
    from coaxial.graphics import lit
    np = fl.np_mod()
    flat_keys = {'cranium_frontal', 'left_maxilla', 'right_maxilla', 'oled_bezel', 'left_temporal', 'right_temporal'}
    pl, nl_, ul, ml, il, base = [], [], [], [], [], 0
    for key, tris in parts_dict.items():
        if not tris:
            continue
        raw, cols = np.array([t for t, _c in tris], np.float64), np.array([c for _t, c in tris], np.uint32)
        crease = FLAT_DEG if key in ('nasal_bridge', 'oled_screen', 'left_eye_oled', 'right_eye_oled', *flat_keys) else (
            CROWN_DEG if key in ('cranium_dome', 'cranium_occipital', 'neck_skin') else REST_DEG)
        faceted = key in ('cranium_frontal', 'nasal_bridge', 'left_maxilla', 'right_maxilla', 'left_brow', 'right_brow')
        from tools.render import face_facet_specs as ffs
        wh = FLAT_DEG if key == 'oled_screen' else (ffs.NOSE_SHADE_DEG if key == 'nasal_bridge' else (math.degrees(math.acos(FACET_COS)) if faceted else OTHERS_DEG))
        vn, fc_ = _normals(raw, cols, crease, wh), raw.reshape(-1, 3)
        gloss = ((cols == fh.OPTIC_GLASS).all(1) | (cols == fh.OPTIC_SCLERA).all(1) | (cols == fh.TITANIUM).all(1)
                 | (cols == fh.BOLT_RIM).all(1) | (cols == WASHER_RGB).all(1)
                 | ((key in ('left_eye_oled', 'right_eye_oled')) & (cols[:, 2] >= HARD_BLUE))
                 | (cols == GLINT_RGB).all(1) | ((key == 'neck_skin') & (cols == fh.SHELL_CF).all(1)))
        glow = (key == 'oled_mouth_graphic') | ((key == 'oled_screen') & (cols[:, 0] >= GLOW_RED))
        flags = (np.uint32(lit.PAINTED) | np.where(glow, np.uint32(lit.GLOW), np.uint32(0))
                 | np.where(gloss, np.uint32(lit.HARD), np.uint32(lit.WOVEN))
                 | (cols[:, 0] << np.uint32(16)) | (cols[:, 1] << np.uint32(8)) | cols[:, 2])
        pl.append(fc_.astype(np.float32))
        nl_.append(vn.astype(np.float32))
        ul.append(np.zeros((len(fc_), 2), np.float32))
        ml.append(np.repeat(flags, 3))
        il.append(np.arange(len(fc_), dtype=np.uint32).reshape(-1, 3) + np.uint32(base))
        base += len(fc_)
    return np.vstack(pl), np.vstack(nl_), np.vstack(ul), np.concatenate(ml), np.vstack(il)


def render_panel(parts_dict, yaw=0.0, pitch=4.0, width=640, height=840, centre=(0.0, 0.530, 0.014),
                 scale=3450.0, *, distance=1.50, raster=None, bg_dark=False):
    """Render one 2x-SSAA studio panel via `gpu.LitRaster` (or `lit.splat` fallback)."""
    from PIL import Image
    from coaxial.graphics import gpu, lit
    from coaxial.graphics.shapes import view
    np, w2, h2 = fl.np_mod(), 2 * int(width), 2 * int(height)
    pos, nrm, uv, mat, idx = lit_mesh(parts_dict)
    reach = float(np.linalg.norm(pos - np.asarray(centre, np.float32), axis=1).max()) + 0.05
    cam = {'width': w2, 'height': h2, 'cx': 0.5 * w2 - 0.5, 'cy': 0.5 * h2 - 0.5,
           'scale': 2.0 * float(scale), 'aspect': 1.0, 'distance': float(distance)}
    m, lr, owned = view(float(yaw), float(pitch)), raster, False
    if lr is None:
        try:
            lr, owned = gpu.LitRaster(), True
        except Exception:
            lr = None
    try:
        depth, rgba = lr.raster(pos, nrm, uv, mat, idx, m, cam, centre, reach) if lr else lit.splat((pos, nrm, mat, uv), m, cam, centre)
    finally:
        if owned and lr is not None:
            lr.close()
    gy = np.linspace(0.0, 1.0, h2, dtype=np.float32)[:, None, None]
    bg = np.zeros((h2, 1, 3), np.float32) if bg_dark else ((1.0 - gy) * np.array([22.0, 24.0, 28.0], np.float32) + gy * np.array([8.0, 9.0, 12.0], np.float32))
    ssaa = np.where((depth > 0.0)[..., None], rgba[..., :3].astype(np.float32), bg).reshape(int(height), 2, int(width), 2, 3).mean((1, 3))
    return Image.fromarray(np.clip(np.rint(ssaa), 0, 255).astype(np.uint8))


#: The two sheets: their files, their ground and their labels' tone.
ORTHO_PNG, EXPRESSIONS_PNG, SHEET_RGB, LABEL_RGB = 'face_artificial_ortho.png', 'face_artificial_expressions.png', (12, 14, 18), (230, 234, 242)


def render_sheets(out_dir):
    """Render `face_artificial_ortho.png` and `face_artificial_expressions.png`; known(form: each panel's yaw and
    pitch, deg, its size and its label's place, px, and the expressions' scale)."""
    from PIL import Image, ImageDraw, ImageFont
    from coaxial.graphics import gpu
    os.makedirs(out_dir, exist_ok=True)
    font = ImageFont.load_default()
    specs = (('FRONT ORTHO', posed('neutral'), 0.0, 1.5), ('3/4 PERSPECTIVE', posed('neutral'), -56.0, 3.0),
             ('SIDE PROFILE', posed('neutral'), -90.0, 1.5), ('BACK X-BRACE & SPINE', posed('neutral'), 180.0, 1.5),
             ('INTERNAL SERVOS & OLED PCB', posed('curious', plates=False), -28.0, 10.0))
    ortho = Image.new('RGB', (600 * len(specs), 872), SHEET_RGB)
    po = ImageDraw.Draw(ortho)
    with gpu.LitRaster() as lr:
        for i, (lbl, pts, yw, pt) in enumerate(specs):
            ortho.paste(render_panel(pts, yw, pt, 600, 820, raster=lr), (i * 600, 52))
            po.text((i * 600 + 20, 16), lbl, fill=LABEL_RGB, font=font)
        op = os.path.join(out_dir, ORTHO_PNG)
        ortho.save(op)
        names = ('neutral', 'smile', 'curious', 'focused', 'speaking')
        expr = Image.new('RGB', (560 * len(names), 812), SHEET_RGB)
        pe = ImageDraw.Draw(expr)
        for i, nm_ in enumerate(names):
            expr.paste(render_panel(posed(nm_), -24.0, 4.0, 560, 760, scale=3380.0, raster=lr), (i * 560, 52))
            pe.text((i * 560 + 20, 16), nm_.upper(), fill=LABEL_RGB, font=font)
        ep = os.path.join(out_dir, EXPRESSIONS_PNG)
        expr.save(ep)
    return op, ep


def _preset_groups(p):
    st = [t for k in STATIC_PLATE_KEYS for t in p[k]]
    mv = [t for k in ('left_brow', 'right_brow', 'left_upper_lid', 'right_upper_lid', 'left_lower_lid', 'right_lower_lid') for t in p[k]]
    ey = [t for k in ('left_camera', 'right_camera', 'left_eye_oled', 'right_eye_oled', 'left_gimbal', 'right_gimbal', 'gaze_linkages') for t in p[k]]
    return st, mv, ey, st + mv


def _neck_mount_cross(poses):
    from tools.render import clips
    nc = mc = 0
    for pr, yw, nd in poses:
        q = posed(pr, nod=nd, head_yaw=yw, plates=True, include_neck=True)
        ha = [t for k, ts in q.items() if not k.startswith('mount_') and k != 'neck_skin' for t in ts]
        nc += clips.crossed(ha, q['neck_skin'])
        mc += clips.crossed(ha, [t for k, ts in q.items() if k.startswith('mount_') for t in ts])
    return int(nc), int(mc)


#: The poses the neck and its mount are checked in: the expression, the head's yaw and its nod (deg), the face's alone and
#: the whole head's.
CLEARED = (('neutral', 0.0, 0.0), ('neutral', 60.0, 0.0), ('speaking', -60.0, 25.0))
CHECKED = (('neutral', 0.0, 0.0), ('speaking', 0.0, 0.0), ('neutral', 60.0, 0.0), ('speaking', -60.0, 25.0))


def fast_hull_clear():
    """Fast (`~1s`) hull-dependent collision check."""
    from tools.render import clips
    p = head_parts(**PRESETS['neutral'], plates=True)
    st, mv, ey, pl = _preset_groups(p)
    if (clips.crossed(mv, st) or clips.crossed(p['left_ear_mic'] + p['right_ear_mic'], pl)
            or clips.crossed(p['compute_heatsink'], pl) or clips.crossed(ey, p['inner_liner'])):
        return False
    nc, mc = _neck_mount_cross(CLEARED)
    return nc == 0 and mc == 0


def preset_crossings(name):
    """Crossing triangles between the parts that must stay apart (plates, eyes, lids, mouth, liner) in `name`."""
    from tools.render import clips
    p = head_parts(**PRESETS[name], plates=True)
    st, mv, ey, pl = _preset_groups(p)
    return int(clips.crossed(mv, st)
               + clips.crossed(p['left_upper_lid'] + p['right_upper_lid'], p['left_lower_lid'] + p['right_lower_lid'])
               + clips.crossed(p['oled_mouth_graphic'], p['oled_bezel']) + clips.crossed(ey, pl + p['compute_heatsink'])
               + clips.crossed(p['oled_bezel'], p['left_maxilla'] + p['right_maxilla'] + p['oled_screen'])
               + clips.crossed(p['cranium_dome'], p['cranium_frontal'] + p['cranium_occipital'])
               + clips.crossed(p['left_ear_mic'] + p['right_ear_mic'], pl) + clips.crossed(p['compute_heatsink'], pl)
               + clips.crossed(ey, p['chassis'] + p['inner_liner']))


#: How the eyes' mounts look down (deg): what gimbal.DOWN_DEG must still be, for the head is laid to it.
EYES_DOWN_DEG = 15.0


def checked():
    """Verify zero crossings, C1 neck clearance, baseline and manifolds."""
    from machine.eyes import gimbal, stereo
    from tools.render import clips, solids
    np, pc = fl.np_mod(), {nm_: preset_crossings(nm_) for nm_ in PRESETS}
    bf = head_parts(blink=1.0, plates=True)
    lshut = int(clips.crossed(bf['left_upper_lid'] + bf['right_upper_lid'], bf['left_lower_lid'] + bf['right_lower_lid']))
    nc, mc = _neck_mount_cross(CHECKED)
    neu = head_parts(**PRESETS['neutral'], plates=True)
    cl, cr = (np.vstack([t for t, _c in neu[k]]).mean(0) for k in ('left_camera', 'right_camera'))
    berr = round(1e3 * abs(float(cl[0] - cr[0]) - float(stereo.BASELINE_M)), 2)
    crown_mm = round(1e3 * float(np.vstack([t for t, _c in neu['cranium_dome']])[:, 1].max()), 2)
    oe = {k: int(solids.printable([1e3 * t for t, _c in neu[k]])['open'])
          for k in ('cranium_frontal', 'cranium_dome', 'cranium_occipital', 'left_temporal', 'left_mastoid',
                    'nasal_bridge', 'left_brow', 'left_maxilla', 'left_orbital_pillar', 'oled_bezel', 'oled_screen',
                    'compute_heatsink', 'inner_liner')}
    return {'ok': sum(pc.values()) == 0 and lshut == 0 and nc == 0 and mc == 0 and berr < 1.0 and sum(oe.values()) == 0 and abs(float(gimbal.DOWN_DEG) - EYES_DOWN_DEG) < 1e-6,
            'preset_cross': pc, 'lid_shut_cross': lshut, 'neck_cross': nc, 'mount_cross': mc,
            'baseline_mm': round(1e3 * float(cl[0] - cr[0]), 2), 'crown_mm': crown_mm, 'open_edges': oe, 'part_count': len(neu)}


def main(argv=None):
    ap = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    ap.add_argument('out_dir', nargs='?')
    args, metrics = ap.parse_args(argv), checked()
    print(metrics)
    if args.out_dir:
        for p in render_sheets(args.out_dir):
            print(p)
    return 0 if metrics['ok'] else 1


if __name__ == '__main__':
    sys.exit(main())
