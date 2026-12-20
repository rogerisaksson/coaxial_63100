"""The head for the terminal: its parts welded to light meshes, kept on disk, drawn in Braille."""
import os
from typing import Any

import numpy as np

_TERM_CACHE: dict[Any, Any] = {}
_TERM_VER = 'v2'
_HIDDEN_HEAD = frozenset({
    'chassis', 'inner_liner', 'compute_heatsink', 'gaze_servos', 'gaze_linkages', 'brow_servos',
    'lid_servos', 'oled_driver_pcb', 'left_gimbal', 'right_gimbal', 'neck_armor',
})


def term_cache_path(tag, extra):
    import hashlib
    from tools.render import face_cranium as fc_m, face_laid as fl_m
    sig = f'{_TERM_VER}|{tag}|{fc_m.cache_key()}|{extra}|{os.path.getmtime(fl_m.__file__):.3f}|{os.path.getmtime(fc_m.__file__):.3f}'
    h = hashlib.sha256(sig.encode()).hexdigest()[:16]
    root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
    return os.path.join(root, '.cache', 'compiled', f'face_{tag}_{h}.npz')


#: The colours that shine: a screw's washer and the camera's glint; an eye display's blue from HARD_BLUE up, and the
#: mouth's red from GLOW_RED up, which glows.
WASHER_RGB, GLINT_RGB, HARD_BLUE, GLOW_RED = (90, 96, 104), (236, 244, 255), 36, 120
#: The grid the parts' vertices are welded on (m): the head's, the neck's, the collar's and the whole head's drawn
#: alone; the eyes, mouth and nose on FINE of theirs.
HEAD_GRID_M, NECK_GRID_M, COLLAR_GRID_M, ALONE_GRID_M, FINE = 0.0038, 0.0042, 0.0045, 0.0014, 0.55


def weld_part_mesh(parts_dict, shift, voxel_m=HEAD_GRID_M):
    """Weld and optionally voxel-decimate `(pos, material)` per part for real-time `terminal-ux`."""
    from coaxial.graphics import lit
    from tools.render import face_honeycomb as fh
    fine_k = {'left_eye_oled', 'right_eye_oled', 'oled_mouth_graphic', 'left_camera', 'right_camera', 'nasal_bridge'}
    cs, ts, us, ms, base, sh, u32 = [], [], [], [], 0, np.asarray(shift, float), np.uint32
    for key, tris in parts_dict.items():
        if not tris:
            continue
        raw, cols = np.array([t for t, _ in tris], float) + sh, np.array([c for _, c in tris], u32)
        gloss = ((cols == fh.OPTIC_GLASS).all(1) | (cols == fh.OPTIC_SCLERA).all(1) | (cols == fh.TITANIUM).all(1)
                 | (cols == fh.BOLT_RIM).all(1) | (cols == WASHER_RGB).all(1)
                 | ((key in ('left_eye_oled', 'right_eye_oled')) & (cols[:, 2] >= HARD_BLUE)) | (cols == GLINT_RGB).all(1))
        glw = (key == 'oled_mouth_graphic') | ((key == 'oled_screen') & (cols[:, 0] >= GLOW_RED))
        flags = u32(lit.PAINTED) | np.where(glw, u32(lit.GLOW), u32(0)) | np.where(gloss, u32(lit.HARD), u32(lit.WOVEN)) | (cols[:, 0] << u32(16)) | (cols[:, 1] << u32(8)) | cols[:, 2]
        v3, f3, step = raw.reshape(-1, 3), np.repeat(flags, 3), (FINE * voxel_m) if key in fine_k else voxel_m
        q = np.rint(v3 / step) if step > 0.0 else np.round(v3, 5)
        _, idx_u, inv = np.unique(np.c_[q, f3.astype(float)], axis=0, return_index=True, return_inverse=True)
        tri = inv.reshape(-1, 3)
        keep = (tri[:, 0] != tri[:, 1]) & (tri[:, 1] != tri[:, 2]) & (tri[:, 2] != tri[:, 0])
        if not np.any(keep):
            continue
        cnt = np.bincount(inv, minlength=len(idx_u)).astype(float)[:, None]
        cu = np.column_stack([np.bincount(inv, weights=v3[:, d], minlength=len(idx_u)) for d in range(3)]) / cnt
        used, remap = np.unique(tri[keep], return_inverse=True)
        cs.append(cu[used]); ts.append(remap.reshape(-1, 3) + base); us.append(np.zeros((len(used), 2))); ms.append(f3[idx_u[used]])
        base += len(used)
    return np.vstack(cs), np.vstack(ts), np.vstack(us), np.concatenate(ms)


def terminal_parts(torso_at, neck_at, head_at):
    """Cached head/neck/collar meshes for `terminal-ux`."""
    from tools.render import face_built as fb, face_cranium as fc_mod
    sh_c = tuple(np.round(np.asarray(neck_at, float) - np.asarray(torso_at, float), 6))
    key = ('parts', fc_mod.cache_key(), sh_c)
    if key not in _TERM_CACHE:
        z0, path, loaded = (0.0, 0.0, 0.0), term_cache_path('term', sh_c), None
        names = (('mecha_head', 'head'), ('mecha_neck', 'neck'), ('mecha_collar', 'torso'))
        if os.path.isfile(path):
            try:
                with np.load(path) as z:
                    loaded = [(n, p, (), z0, 0.0, (z[f'{n}_c'], z[f'{n}_t'], z[f'{n}_u'], z[f'{n}_m'])) for n, p in names]
            except Exception:
                loaded = None
        if loaded is None:
            hp = {k: v for k, v in fb.head_parts(**fb.PRESETS['neutral'], plates=True).items() if k not in _HIDDEN_HEAD}
            np_all, ck = fc_mod.neck_armor_panels(), {'neck_clavicle_L', 'neck_clavicle_R', 'neck_trapezius_L', 'neck_trapezius_R'}
            loaded = [
                ('mecha_head', 'head', (), z0, 0.0, weld_part_mesh(hp, z0, HEAD_GRID_M)),
                ('mecha_neck', 'neck', (), z0, 0.0, weld_part_mesh({k: v for k, v in np_all.items() if k not in ck}, z0, NECK_GRID_M)),
                ('mecha_collar', 'torso', (), z0, 0.0, weld_part_mesh({k: v for k, v in np_all.items() if k in ck}, sh_c, COLLAR_GRID_M)),
            ]
            try:
                os.makedirs(os.path.dirname(path), exist_ok=True)
                savez: Any = np.savez
                savez(path, **{f'{n}_{s}': arr for n, *_r, mesh in loaded for s, arr in zip('ctum', mesh)})
            except OSError:
                pass
        if len(_TERM_CACHE) >= 8:
            _TERM_CACHE.pop(next(iter(_TERM_CACHE)))
        _TERM_CACHE[key] = loaded
    return _TERM_CACHE[key]


#: The head drawn alone: its middle's height and depth over the rig's origin (m), how far the camera stands and how much
#: of the head's reach its picture takes, and how far about the middle the raster looks, shares of the reach.
MIDDLE_Y_M, MIDDLE_Z_M, STAND_M, IN_VIEW, LOOKED = 0.515, 0.005, 2.6, 0.88, 1.35


def render_terminal_head(pose, width, height, zoom=1.0, colour=True, lit_r=None):
    """Render interactive 3D head in Braille for `show_render.py --model head`."""
    from coaxial.draw.orientation import matrix
    from coaxial.graphics import engine, fsaa, lit
    from coaxial.graphics.shapes import smooth
    from tools.render import face_built as fb, face_cranium as fc_mod
    ck = ('head_lit', fc_mod.cache_key())
    if ck not in _TERM_CACHE:
        path, got = term_cache_path('head', 'v14'), None
        if os.path.isfile(path):
            try:
                with np.load(path) as z:
                    got = (z['pos'], z['nrm'], z['uv'], z['mat'], z['idx'], float(z['reach'][0]))
            except Exception:
                got = None
        if got is None:
            pts = {k: v for k, v in fb.posed('neutral', plates=True, include_neck=True).items() if k not in _HIDDEN_HEAD}
            pos, idx, uv, mat = weld_part_mesh(pts, (0.0, 0.0, 0.0), ALONE_GRID_M)
            pos_c = (pos - np.array([0.0, MIDDLE_Y_M, MIDDLE_Z_M])).astype(np.float32)
            nrm, reach = smooth(pos_c, idx).astype(np.float32), float(np.linalg.norm(pos_c, axis=1).max())
            got = (pos_c, nrm, uv.astype(np.float32), mat.astype(np.uint32), idx.astype(np.uint32), reach)
            try:
                os.makedirs(os.path.dirname(path), exist_ok=True)
                np.savez(path, pos=got[0], nrm=got[1], uv=got[2], mat=got[3], idx=got[4], reach=np.array([reach]))
            except OSError:
                pass
        if len(_TERM_CACHE) >= 8:
            _TERM_CACHE.pop(next(iter(_TERM_CACHE)))
        _TERM_CACHE[ck] = got
    pos_c, nrm, uv, mat, idx, reach = _TERM_CACHE[ck]
    m, fine, c0 = matrix(pose), engine.fine(engine.camera(width, height, reach * IN_VIEW, distance=STAND_M, zoom=zoom)), np.zeros(3, np.float32)
    depth, rgba = fsaa.raster_mesh(pos_c, nrm, uv, mat, idx, m, fine, c0, reach * LOOKED, card=lit_r)
    return '\n'.join(lit.braille(depth, rgba, np.zeros_like(depth), width, height, colour)), int(len(idx))
