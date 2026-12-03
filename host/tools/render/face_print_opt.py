#!/usr/bin/env python3
"""Commercial FDM orientation optimizer, MaxRects plate packer, DFM auditor and parallel exporter."""
import concurrent.futures
import json
import math
import os
import pathlib
import sys
import zipfile
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

import numpy as np  # noqa: E402
from PIL import Image, ImageDraw  # noqa: E402

from tools.render import csg, elbow_mount as em, mounting as m_draw, prints as pr, solids  # noqa: E402

#: Commercial FDM printer profiles (`bed_mm`, `exclude_mm`, `nozzle_mm`, `layer_mm`, `max_overhang_deg`, `gap_mm`, `margin_mm`, `flow_mm3_s`, `xy_hole_comp_mm`).
PRINTERS: dict[str, dict[str, Any]] = {
    'bambu_p1s': {'label': 'Bambu Lab P1S', 'bed_mm': (256.0, 256.0, 250.0), 'exclude_mm': (18.0, 28.0),
                  'nozzle_mm': 0.4, 'layer_mm': 0.16, 'max_overhang_deg': 50.0, 'gap_mm': 5.0, 'margin_mm': 5.0, 'flow_mm3_s': 14.0, 'xy_hole_comp_mm': 0.15},
    'bambu_x1c': {'label': 'Bambu Lab X1C', 'bed_mm': (256.0, 256.0, 250.0), 'exclude_mm': (18.0, 28.0),
                  'nozzle_mm': 0.4, 'layer_mm': 0.16, 'max_overhang_deg': 50.0, 'gap_mm': 5.0, 'margin_mm': 5.0, 'flow_mm3_s': 16.0, 'xy_hole_comp_mm': 0.14},
    'bambu_a1': {'label': 'Bambu Lab A1', 'bed_mm': (256.0, 256.0, 256.0), 'exclude_mm': (0.0, 0.0),
                 'nozzle_mm': 0.4, 'layer_mm': 0.16, 'max_overhang_deg': 48.0, 'gap_mm': 5.0, 'margin_mm': 5.0, 'flow_mm3_s': 14.0, 'xy_hole_comp_mm': 0.16},
    'bambu_a1_mini': {'label': 'Bambu Lab A1 Mini', 'bed_mm': (180.0, 180.0, 180.0), 'exclude_mm': (0.0, 0.0),
                      'nozzle_mm': 0.4, 'layer_mm': 0.16, 'max_overhang_deg': 48.0, 'gap_mm': 4.5, 'margin_mm': 4.5, 'flow_mm3_s': 12.0, 'xy_hole_comp_mm': 0.16},
    'prusa_mk4': {'label': 'Prusa MK4S', 'bed_mm': (250.0, 210.0, 220.0), 'exclude_mm': (0.0, 0.0),
                  'nozzle_mm': 0.4, 'layer_mm': 0.15, 'max_overhang_deg': 48.0, 'gap_mm': 5.0, 'margin_mm': 5.0, 'flow_mm3_s': 12.0, 'xy_hole_comp_mm': 0.15},
    'prusa_core_one': {'label': 'Prusa CORE One', 'bed_mm': (250.0, 220.0, 270.0), 'exclude_mm': (0.0, 0.0),
                       'nozzle_mm': 0.4, 'layer_mm': 0.15, 'max_overhang_deg': 50.0, 'gap_mm': 5.0, 'margin_mm': 5.0, 'flow_mm3_s': 15.0, 'xy_hole_comp_mm': 0.14},
    'voron_24_350': {'label': 'Voron 2.4 350', 'bed_mm': (350.0, 350.0, 330.0), 'exclude_mm': (0.0, 0.0),
                     'nozzle_mm': 0.4, 'layer_mm': 0.16, 'max_overhang_deg': 50.0, 'gap_mm': 5.0, 'margin_mm': 6.0, 'flow_mm3_s': 18.0, 'xy_hole_comp_mm': 0.15},
    'generic_220': {'label': 'Generic 220 FDM', 'bed_mm': (220.0, 220.0, 250.0), 'exclude_mm': (0.0, 0.0),
                    'nozzle_mm': 0.4, 'layer_mm': 0.20, 'max_overhang_deg': 45.0, 'gap_mm': 6.0, 'margin_mm': 6.0, 'flow_mm3_s': 10.0, 'xy_hole_comp_mm': 0.18},
}

#: Filament group density, effective fill ratio, cosmetic flag and overhang cap (deg).
GROUP_MATERIALS: dict[str, dict[str, Any]] = {
    'porcelain_white': {'polymer': 'PLA-Matte', 'density': 1.24, 'fill': 0.42, 'cosmetic': True, 'cap_deg': 48.0},
    'amber_gold': {'polymer': 'PLA-Silk/PETG', 'density': 1.25, 'fill': 0.45, 'cosmetic': True, 'cap_deg': 48.0},
    'graphite_dark': {'polymer': 'PETG-CF/PLA-CF', 'density': 1.26, 'fill': 0.48, 'cosmetic': False, 'cap_deg': 50.0},
    'carbon_structural': {'polymer': 'PAHT-CF', 'density': 1.18, 'fill': 0.58, 'cosmetic': False, 'cap_deg': 50.0},
}
_PRINT_ORDER = ('porcelain_white', 'amber_gold', 'graphite_dark', 'carbon_structural')


def printer_spec(name='bambu_p1s', bed_mm=None, nozzle_mm=None, max_overhang_deg=None, gap_mm=None):
    """Return a mutable commercial printer specification with optional field overrides."""
    key = str(name).lower().replace('-', '_').replace(' ', '_')
    if key not in PRINTERS:
        raise ValueError(f'Unknown printer {name!r}; valid: {sorted(PRINTERS)}')
    sp = {**PRINTERS[key], 'name': key}
    if bed_mm is not None:
        sp['bed_mm'] = tuple(float(x) for x in bed_mm)
    if nozzle_mm is not None:
        sp['nozzle_mm'] = float(nozzle_mm)
    if max_overhang_deg is not None:
        sp['max_overhang_deg'] = float(max_overhang_deg)
    if gap_mm is not None:
        sp['gap_mm'] = float(gap_mm)
    return sp


def _fibonacci_dirs(n=72):
    ga, idx = math.pi * (3.0 - math.sqrt(5.0)), np.arange(n, dtype=np.float64)
    y = 1.0 - 2.0 * (idx + 0.5) / float(n)
    r = np.sqrt(np.maximum(0.0, 1.0 - y * y))
    return np.column_stack([r * np.cos(ga * idx), y, r * np.sin(ga * idx)])


def _dedup_dirs(dirs, cos_tol=0.996):
    out: list[np.ndarray] = []
    for d in dirs:
        ln = float(np.linalg.norm(d))
        if ln > 1e-9:
            u = d / ln
            if all(float(np.dot(u, p)) < cos_tol for p in out):
                out.append(u)
    return np.asarray(out, np.float64)


def _basis_from_up(up):
    u = np.asarray(up, np.float64)
    u /= max(float(np.linalg.norm(u)), 1e-12)
    ref = np.array([1.0, 0.0, 0.0]) if abs(float(u[0])) < 0.9 else np.array([0.0, 1.0, 0.0])
    side = np.cross(u, ref)
    side /= max(float(np.linalg.norm(side)), 1e-12)
    return np.array([side, u, np.cross(side, u)], np.float64)


def _mesh_tri_geom(tris_m):
    raw = np.asarray([t for t, _c in tris_m], np.float64) * 1e3
    cr = np.cross(raw[:, 1] - raw[:, 0], raw[:, 2] - raw[:, 0])
    area = 0.5 * np.linalg.norm(cr, axis=1)
    valid = area > 1e-7
    svol = float(np.sum(np.einsum('ij,ij->i', raw[:, 0], np.cross(raw[:, 1], raw[:, 2]))) / 6.0)
    nrm = np.zeros_like(cr)
    nrm[valid] = (1.0 if svol >= 0.0 else -1.0) * cr[valid] / (2.0 * area[valid, None])
    return raw[valid], nrm[valid], area[valid]


def _score_dirs(raw_mm, nrm, area, cand_dirs, max_deg, tall_mm, cosmetic=False):
    u_mat = np.asarray(cand_dirs, np.float64)
    v_proj = raw_mm.reshape(-1, 3) @ u_mat.T
    v_min = v_proj.min(axis=0)
    heights = v_proj.max(axis=0) - v_min
    t_h = v_proj.reshape(len(raw_mm), 3, len(u_mat)) - v_min[None, None, :]
    t_ymax, t_ymid, t_ymin = t_h.max(axis=1), t_h.mean(axis=1), t_h.min(axis=1)
    ndu = nrm @ u_mat.T
    sin_lim = math.sin(math.radians(float(max_deg)))
    sin_st = math.sin(math.radians(min(82.0, float(max_deg) + 15.0)))
    above = t_ymid > 0.30
    ov_m, st_m = above & (-ndu > sin_lim), above & (-ndu > sin_st)
    h_wt = 1.0 + 0.012 * np.minimum(heights[None, :], np.maximum(0.0, t_ymid))
    over_cm2 = (area[:, None] * ov_m).sum(axis=0) / 100.0
    w_over = ((area[:, None] * ov_m * h_wt).sum(axis=0) + 1.35 * (area[:, None] * st_m).sum(axis=0)) / 100.0
    bed_cm2 = (area[:, None] * ((t_ymax <= 0.35) & (ndu < -0.92))).sum(axis=0) / 100.0
    rim_cm2 = (area[:, None] * ((t_ymin <= 0.90) & (ndu < -0.35))).sum(axis=0) / 100.0
    stair = ((area[:, None] * ((ndu > 0.94) & (ndu < 0.998) & (t_ymid > 1.5))).sum(axis=0) / 100.0
             if cosmetic else np.zeros(len(u_mat)))
    z_pen = np.where(heights > float(tall_mm) - 1.0, 1e6 + 1e3 * (heights - float(tall_mm)), 0.0)
    cost = w_over + 0.25 * stair + 0.018 * heights - 0.90 * np.minimum(bed_cm2, 18.0) - 0.35 * np.minimum(rim_cm2, 8.0) + z_pen
    return cost, over_cm2, bed_cm2


def optimize_orientation(tris_m, printer, cosmetic=False, n_fib=72):
    """Find minimum-overhang, bed-stable SO(3) print orientation for `tris_m` (in m)."""
    raw_mm, nrm, area = _mesh_tri_geom(tris_m)
    if len(raw_mm) == 0:
        return tris_m, (0.0, 0.0, 0.0), {'over_cm2': 0.0, 'bed_cm2': 0.0, 'pca_over_cm2': 0.0}
    pts = raw_mm.reshape(-1, 3)
    _w, eig = np.linalg.eigh(np.cov((pts - pts.mean(axis=0)).T))
    q_n, bins = np.rint(nrm * 12.0).astype(int), {}
    for i in range(len(nrm)):
        k = (int(q_n[i, 0]), int(q_n[i, 1]), int(q_n[i, 2]))
        if k in bins:
            bins[k][0] += float(area[i])
            bins[k][1] += area[i] * nrm[i]
        else:
            bins[k] = [float(area[i]), area[i] * nrm[i]]
    top_n = [v[1] for _k, v in sorted(bins.items(), key=lambda kv: kv[1][0], reverse=True)[:10]]
    pca_d = [eig[:, 0], -eig[:, 0], eig[:, 1], -eig[:, 1], eig[:, 2], -eig[:, 2]]
    card_d = [*np.eye(3), *(-np.eye(3))]
    cands = _dedup_dirs(np.vstack([pca_d, card_d, [v for vn in top_n for v in (vn, -vn)], _fibonacci_dirs(n_fib)]))
    max_deg, tall_mm = float(printer['max_overhang_deg']), float(printer['bed_mm'][2])
    pca_over = float(_score_dirs(raw_mm, nrm, area, np.asarray(pca_d[:2]), max_deg, tall_mm, False)[1].min())
    costs = _score_dirs(raw_mm, nrm, area, cands, max_deg, tall_mm, cosmetic)[0]
    fine = []
    for idx in np.argsort(costs)[:3]:
        b = _basis_from_up(cands[idx])
        fine.append(cands[idx])
        for deg in (7.0, 14.0):
            sa, ca = math.sin(math.radians(deg)), math.cos(math.radians(deg))
            fine += [ca * b[1] + sa * (math.cos(0.25 * math.pi * k) * b[0] + math.sin(0.25 * math.pi * k) * b[2]) for k in range(8)]
    fine_u = _dedup_dirs(np.asarray(fine), cos_tol=0.9992)
    f_costs, f_ovs, f_bds = _score_dirs(raw_mm, nrm, area, fine_u, max_deg, tall_mm, cosmetic)
    win = int(np.argmin(f_costs))
    turn0 = _basis_from_up(fine_u[win])
    pts_m = np.concatenate([t for t, _c in tris_m], axis=0)
    flat = pts_m @ turn0.T
    best = (math.inf, turn0, np.zeros(3))
    for deg in range(0, 90, 3):
        c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
        spin = np.array([[c, 0.0, -s], [0.0, 1.0, 0.0], [s, 0.0, c]])
        sz = np.ptp(flat @ spin.T, axis=0)
        if float(sz[0] * sz[2]) < best[0]:
            best = (float(sz[0] * sz[2]), spin @ turn0, sz)
    _a, turn, sz = best
    low = (pts_m @ turn.T).min(axis=0)
    return [(np.asarray(t, np.float64) @ turn.T - low, col) for t, col in tris_m], (float(sz[0]), float(sz[2]), float(sz[1])), {
        'over_cm2': round(float(f_ovs[win]), 3), 'bed_cm2': round(float(f_bds[win]), 2),
        'pca_over_cm2': round(pca_over, 3), 'up_vec': [round(float(v), 4) for v in fine_u[win]],
    }


def _split_free_rects(free_rects, used):
    ux, uy, uw, uh = used
    nxt = []
    for fx, fy, fw, fh_ in free_rects:
        if ux >= fx + fw - 1e-9 or ux + uw <= fx + 1e-9 or uy >= fy + fh_ - 1e-9 or uy + uh <= fy + 1e-9:
            nxt.append((fx, fy, fw, fh_))
            continue
        if ux > fx + 1e-7:
            nxt.append((fx, fy, ux - fx, fh_))
        if ux + uw < fx + fw - 1e-7:
            nxt.append((ux + uw, fy, fx + fw - ux - uw, fh_))
        if uy > fy + 1e-7:
            nxt.append((fx, fy, fw, uy - fy))
        if uy + uh < fy + fh_ - 1e-7:
            nxt.append((fx, uy + uh, fw, fy + fh_ - uy - uh))
    keep = [r for r in nxt if r[2] > 1e-6 and r[3] > 1e-6]
    return [r for i, r in enumerate(keep) if not any(
        i != j and r[0] >= o[0] - 1e-9 and r[1] >= o[1] - 1e-9
        and r[0] + r[2] <= o[0] + o[2] + 1e-9 and r[1] + r[3] <= o[1] + o[3] + 1e-9
        for j, o in enumerate(keep))]


def pack_plates_maxrects(items, printer):
    """Pack `[(name, tris_bed_m, (across_m, deep_m, tall_m))]` via 2D MaxRects-BSSF with exclusion zone."""
    bx, by, _bz = (1e-3 * float(v) for v in printer['bed_mm'])
    ex, ey = (1e-3 * float(v) for v in printer['exclude_mm'])
    gap, mar = 1e-3 * float(printer['gap_mm']), 1e-3 * float(printer['margin_mm'])

    def new_free():
        base = [(mar, mar, max(0.0, bx - 2.0 * mar), max(0.0, by - 2.0 * mar))]
        return _split_free_rects(base, (0.0, 0.0, ex + gap, ey + gap)) if (ex > 1e-6 and ey > 1e-6) else base

    todo = sorted(items, key=lambda it: (-it[2][0] * it[2][1], -max(it[2][0], it[2][1])))
    plates: list[list[Any]] = []
    frees: list[list[tuple[float, float, float, float]]] = []
    for name, tris, (ac, dp, tl) in todo:
        best = None
        for p_i, flist in enumerate(frees):
            for fx, fy, fw, fh_ in flist:
                for a, d, r90 in ((ac, dp, False), (dp, ac, True)):
                    if a <= fw + 1e-9 and d <= fh_ + 1e-9:
                        k = (p_i, min(fw - a, fh_ - d), max(fw - a, fh_ - d), fy, fx)
                        if best is None or k < best[0]:
                            best = (k, p_i, fx, fy, a, d, r90)
        if best is not None:
            _k, p_i, x, z, a, d, r90 = best
            plates[p_i].append((name, tris, x, z, a, d, tl, r90, ac))
            frees[p_i] = _split_free_rects(frees[p_i], (x, z, a + gap, d + gap))
            continue
        fl0, bn = new_free(), None
        for fx, fy, fw, fh_ in fl0:
            for a, d, r90 in ((ac, dp, False), (dp, ac, True)):
                if a <= fw + 1e-9 and d <= fh_ + 1e-9:
                    k = (min(fw - a, fh_ - d), fy, fx)
                    if bn is None or k < bn[0]:
                        bn = (k, fx, fy, a, d, r90)
        x, z, a, d, r90 = bn[1:] if bn is not None else (mar, mar, ac, dp, False)
        plates.append([(name, tris, x, z, a, d, tl, r90, ac)])
        frees.append(_split_free_rects(fl0, (x, z, a + gap, d + gap)))
    return plates


def dfm_audit_piece(bed_yup_m, sz_m, grp, printer, opt_info):
    """Compute commercial-FDM DFM metrics, brim/support plan, filament mass and print-time estimate."""
    mat = GROUP_MATERIALS.get(grp, GROUP_MATERIALS['graphite_dark'])
    max_deg = min(float(printer['max_overhang_deg']), float(mat['cap_deg']))
    aud = solids.printable([1e3 * t for t, _c in bed_yup_m], bed_mm=0.35, max_deg=max_deg)
    ac_mm, dp_mm, tl_mm = (1e3 * float(v) for v in sz_m)
    bx, by, bz = (float(v) for v in printer['bed_mm'])
    mar = float(printer['margin_mm'])
    fits_xy = ((ac_mm <= bx - 2.0 * mar + 0.1 and dp_mm <= by - 2.0 * mar + 0.1)
               or (dp_mm <= bx - 2.0 * mar + 0.1 and ac_mm <= by - 2.0 * mar + 0.1))
    cm3 = float(aud['cm3'])
    eff = cm3 * float(mat['fill'])
    est_min = round((eff * 1e3 / max(4.0, float(printer['flow_mm3_s']))) * 1.75 / 60.0 + (tl_mm / max(0.08, float(printer['layer_mm']))) * 0.04, 1)
    ov, bed_a, slend = float(aud['over_cm2']), float(aud['bed_cm2']), tl_mm / max(1.0, min(ac_mm, dp_mm))
    return {
        'size_mm': [round(ac_mm, 1), round(dp_mm, 1), round(tl_mm, 1)],
        'cm3': round(cm3, 2), 'mass_g': round(eff * float(mat['density']), 2), 'est_min': est_min,
        'open_edges': int(aud['open']), 'bed_cm2': round(bed_a, 2), 'over_cm2': round(ov, 3),
        'pca_over_cm2': round(float(opt_info.get('pca_over_cm2', ov)), 3), 'worst_deg': round(float(aud['worst_deg']), 1),
        'fits_bed': bool(fits_xy and tl_mm <= bz - 0.5), 'wall_ok': bool(min(ac_mm, dp_mm, tl_mm) >= 2.0 * float(printer['nozzle_mm'])),
        'brim_mm': 8.0 if (bed_a < 0.6 or slend > 2.6) else (5.0 if (bed_a < 2.0 or slend > 1.8) else 0.0),
        'supports': 'none' if ov < 0.35 else ('tree_bed_only' if ov < 6.0 else 'tree_auto'),
        'polymer': mat['polymer'], 'xy_hole_comp_mm': float(printer['xy_hole_comp_mm']),
    }


def _opt_worker(pack):
    idx, name, tris_m, grp, printer, pan_dir = pack
    mat = GROUP_MATERIALS.get(grp, GROUP_MATERIALS['graphite_dark'])
    bed_yup, sz, opt_info = optimize_orientation(tris_m, printer, cosmetic=bool(mat['cosmetic']))
    stl_name = f'{idx:02d}_{name}.stl'
    if pan_dir:
        csg.stl([(1e3 * np.stack([t[:, 0], t[:, 2], t[:, 1]], axis=1), c) for t, c in bed_yup],
                str(pathlib.Path(pan_dir) / stl_name), scale=1.0)
    return idx, name, grp, stl_name, bed_yup, sz, dfm_audit_piece(bed_yup, sz, grp, printer, opt_info)


def write_3mf(objects, path):
    """Write multi-object colored millimeter `.3mf` package (`[(name, tris_zup_mm, rgb)]`)."""
    ct = ('<?xml version="1.0" encoding="UTF-8"?>\n<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">'
          '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
          '<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>')
    rl = ('<?xml version="1.0" encoding="UTF-8"?>\n<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
          '<Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')
    pal, cols = {}, []
    for _n, _ts, rgb in objects:
        hx = '#%02X%02X%02XFF' % (int(rgb[0]), int(rgb[1]), int(rgb[2]))
        if hx not in pal:
            pal[hx] = len(cols)
            cols.append(hx)
    res = ['  <basematerials id="1">'] + [f'   <base name="mat_{i}" displaycolor="{h}"/>' for i, h in enumerate(cols)] + ['  </basematerials>']
    items = []
    for oid, (name, tris_mm, rgb) in enumerate(objects, start=2):
        pi = pal['#%02X%02X%02XFF' % (int(rgb[0]), int(rgb[1]), int(rgb[2]))]
        verts, inv = np.unique(np.round(np.array([t for t, _c in tris_mm], np.float64).reshape(-1, 3), 4), axis=0, return_inverse=True)
        vs = '\n'.join(f'     <vertex x="{v[0]:.4f}" y="{v[1]:.4f}" z="{v[2]:.4f}"/>' for v in verts)
        ts = '\n'.join(f'     <triangle v1="{f[0]}" v2="{f[1]}" v3="{f[2]}" pid="1" p1="{pi}"/>' for f in inv.reshape(-1, 3))
        res.append(f'  <object id="{oid}" name="{name}" type="model">\n   <mesh>\n    <vertices>\n{vs}\n    </vertices>\n    <triangles>\n{ts}\n    </triangles>\n   </mesh>\n  </object>')
        items.append(f'  <item objectid="{oid}"/>')
    xml = ('<?xml version="1.0" encoding="UTF-8"?>\n<model unit="millimeter" xml:lang="en-US" '
           'xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">\n <resources>\n'
           + '\n'.join(res) + '\n </resources>\n <build>\n' + '\n'.join(items) + '\n </build>\n</model>')
    pathlib.Path(path).parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(path, 'w', compression=zipfile.ZIP_DEFLATED) as zf:
        zf.writestr('[Content_Types].xml', ct)
        zf.writestr('_rels/.rels', rl)
        zf.writestr('3D/3dmodel.model', xml)
    return str(path)


def export_printer_kit(panels, out_dir, printer_name='bambu_p1s', jobs=None, render_sheet=True,
                       bed_mm=None, nozzle_mm=None, max_overhang_deg=None, write_panels=True):
    """Optimize panel orientations in parallel, pack plates via MaxRects, write STLs/3MFs and DFM report."""
    printer = printer_spec(printer_name, bed_mm=bed_mm, nozzle_mm=nozzle_mm, max_overhang_deg=max_overhang_deg)
    root = pathlib.Path(out_dir)
    pan_dir, plt_dir = root / 'panels', root / f'{printer["name"]}_plates'
    if write_panels:
        pan_dir.mkdir(parents=True, exist_ok=True)
    plt_dir.mkdir(parents=True, exist_ok=True)
    tasks = [(i, nm, ts, grp, printer, str(pan_dir) if write_panels else '')
             for i, (nm, (ts, grp)) in enumerate(panels.items(), start=1)]
    nw = min(len(tasks), max(1, int(jobs) if jobs else min(16, os.cpu_count() or 4)))
    if nw > 1 and len(tasks) >= 4:
        mf = getattr(sys.modules.get('__main__'), '__file__', None)
        ex_cls = concurrent.futures.ProcessPoolExecutor if (mf and os.path.isfile(str(mf))) else concurrent.futures.ThreadPoolExecutor
        with ex_cls(max_workers=nw) as pool:
            results = list(pool.map(_opt_worker, tasks))
    else:
        results = [_opt_worker(t) for t in tasks]

    panel_man, by_grp, dfm_map = [], {}, {}
    for idx, nm, grp, stl_nm, bed_yup, sz, dfm in results:
        panel_man.append({'index': idx, 'name': nm, 'group': grp, 'stl': stl_nm, **dfm})
        dfm_map[nm] = dfm
        if grp != 'electronic_oled':
            by_grp.setdefault(grp, []).append((nm, bed_yup, sz))

    all_plates = [(g, pit) for g in _PRINT_ORDER if g in by_grp for pit in pack_plates_maxrects(by_grp[g], printer)]
    bx, by, bz = (1e-3 * float(v) for v in printer['bed_mm'])
    ex, ey = (1e-3 * float(v) for v in printer['exclude_mm'])
    mar = 1e-3 * float(printer['margin_mm'])
    px, cols_g = 640, min(3, max(1, len(all_plates)))
    sheet = Image.new('RGB', (px * cols_g, (px + 38) * (-(-len(all_plates) // cols_g))), (16, 18, 22)) if (render_sheet and all_plates) else None
    pen = ImageDraw.Draw(sheet) if sheet is not None else None
    bed_sq = np.array([(0.0, 0.0), (bx, 0.0), (bx, by), (0.0, by)])
    cut_sq = np.array([(0.0, 0.0), (ex, 0.0), (ex, ey), (0.0, ey)]) if (ex > 1e-6 and ey > 1e-6) else None

    plate_man = []
    for p_i, (grp, pit) in enumerate(all_plates, start=1):
        ptag = f'{printer["name"]}_plate_{p_i:02d}_{grp}'
        pdraw = em._rounded(bed_sq, -0.003, 0.0, pr.BED, r=0.001, steps=1)
        if cut_sq is not None:
            pdraw += em._rounded(cut_sq, 0.0, 0.0006, (120, 46, 46), r=0.0005, steps=1)
        objs_3mf, stl_mm, pcs, over = [], [], [], []
        used_m2 = 0.0
        for nm, bed_yup, x, z, a, d, tl, r90, orig_ac in pit:
            tr = [(t[:, (2, 1, 0)] * (1.0, 1.0, -1.0) + (0.0, 0.0, orig_ac), c) for t, c in bed_yup] if r90 else bed_yup
            pl_y = [(t + (x, 0.0, z), c) for t, c in tr]
            pdraw += pl_y
            pl_z = [(1e3 * np.stack([t[:, 0], t[:, 2], t[:, 1]], axis=1), c) for t, c in pl_y]
            objs_3mf.append((nm, pl_z, pl_y[0][1] if pl_y else (200, 200, 200)))
            stl_mm += pl_z
            used_m2 += a * d
            if x + a > bx - mar + 1e-5 or z + d > by - mar + 1e-5 or tl > bz + 1e-5:
                over.append(nm)
            pcs.append({'name': nm, 'at_mm': [round(1e3 * x, 1), round(1e3 * z, 1)],
                        'footprint_mm': [round(1e3 * a, 1), round(1e3 * d, 1)], 'tall_mm': round(1e3 * tl, 1),
                        'supports': dfm_map[nm]['supports'], 'brim_mm': dfm_map[nm]['brim_mm']})
        write_3mf(objs_3mf, plt_dir / f'{ptag}.3mf')
        csg.stl(stl_mm, str(plt_dir / f'{ptag}.stl'), scale=1.0)
        pm = round(sum(dfm_map[it[0]]['mass_g'] for it in pit), 1)
        pt = round(sum(dfm_map[it[0]]['est_min'] for it in pit), 1)
        plate_man.append({'plate': p_i, 'filament': grp, 'polymer': GROUP_MATERIALS[grp]['polymer'],
                          'file_3mf': f'{ptag}.3mf', 'file_stl': f'{ptag}.stl', 'piece_count': len(pit),
                          'bed_util_pct': round(100.0 * used_m2 / max(1e-6, bx * by), 1),
                          'mass_g': pm, 'est_min': pt, 'over_bounds': over, 'pieces': pcs})
        if sheet is not None and pen is not None:
            vimg = m_draw.draw(pdraw, yaw=28.0, pitch=48.0, px=px, half=0.62 * max(bx, by), centre=(0.5 * bx, 0.02, 0.5 * by))
            gx, gy = px * ((p_i - 1) % cols_g), (px + 38) * ((p_i - 1) // cols_g)
            sheet.paste(vimg, (gx, gy + 38))
            pen.text((gx + 12, gy + 10), f'{printer["label"].upper()} P{p_i}/{len(all_plates)} [{grp}] {len(pit)}pcs {pm}g {pt:.0f}m', fill=(232, 236, 244))

    spath = plt_dir / f'{printer["name"]}_build_plates.png'
    if sheet is not None:
        sheet.save(spath)
    pr_p = [p for p in panel_man if p['group'] != 'electronic_oled']
    pca_ov, opt_ov = round(sum(p['pca_over_cm2'] for p in pr_p), 2), round(sum(p['over_cm2'] for p in pr_p), 2)
    rep = {
        'printer': printer, 'panel_count': len(panel_man), 'printable_count': len(pr_p),
        'plate_count': len(plate_man), 'open_edge_panels': [p['name'] for p in panel_man if p['open_edges'] > 0],
        'over_bounds_panels': [n for p in plate_man for n in p['over_bounds']],
        'pca_overhang_cm2': pca_ov, 'optimized_overhang_cm2': opt_ov,
        'overhang_reduction_pct': round(100.0 * (1.0 - opt_ov / max(1e-6, pca_ov)), 1),
        'total_bed_contact_cm2': round(sum(p['bed_cm2'] for p in pr_p), 2),
        'support_free_count': sum(1 for p in pr_p if p['supports'] == 'none'),
        'total_mass_g': round(sum(p['mass_g'] for p in pr_p), 1),
        'total_print_hours': round(sum(p['est_min'] for p in pr_p) / 60.0, 2),
        'plates_sheet': str(spath) if sheet is not None else '', 'plates': plate_man, 'panels': panel_man,
    }
    (root / f'print_report_{printer["name"]}.json').write_text(json.dumps(rep, indent=2), encoding='utf-8')
    return rep
