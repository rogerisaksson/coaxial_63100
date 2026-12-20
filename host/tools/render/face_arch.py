"""The crown's arch against the no-pancake rule: curvatures, drops, rows, its arc by the tiara's."""
import numpy as np

from tools.render import face_contours as fcon, face_cranium as fc, face_facets as ff, face_laid as fl, face_ray as fr


def _crown_panel_min_k():
    return round(float(min(crown_curvatures())), 2)


def crown_curvatures():
    """Normal curvatures (1/m) along s and c at the six crown sample points (`crown_min_k` is their least)."""
    ks = []
    for s0, c0 in ((0.45, 0.0), (-0.15, 0.0), (-0.78, 0.0), (0.45, 0.55), (-0.15, 0.55), (-0.78, 0.55)):
        p1 = np.asarray(fc.eval_crown_dome_mm(s0, c0), float)
        ps = (np.asarray(fc.eval_crown_dome_mm(s0 + 0.02, c0), float) - np.asarray(fc.eval_crown_dome_mm(s0 - 0.02, c0), float)) / 0.04
        pc = (np.asarray(fc.eval_crown_dome_mm(s0, c0 + 0.02), float) - np.asarray(fc.eval_crown_dome_mm(s0, c0 - 0.02), float)) / 0.04
        pss = (np.asarray(fc.eval_crown_dome_mm(s0 + 0.02, c0), float) - 2.0 * p1 + np.asarray(fc.eval_crown_dome_mm(s0 - 0.02, c0), float)) / 4e-4
        pcc = (np.asarray(fc.eval_crown_dome_mm(s0, c0 + 0.02), float) - 2.0 * p1 + np.asarray(fc.eval_crown_dome_mm(s0, c0 - 0.02), float)) / 4e-4
        nv = np.cross(pc, -ps)
        nv /= max(float(np.linalg.norm(nv)), 1e-12)
        ks.extend((-1000.0 * float(np.dot(pss, nv)) / max(float(np.dot(ps, ps)), 1e-9),
                   -1000.0 * float(np.dot(pcc, nv)) / max(float(np.dot(pc, pc)), 1e-9)))
    return ks


def _circle_r(x, y):
    a = np.linalg.lstsq(np.c_[2 * x, 2 * y, np.ones_like(x)], x * x + y * y, rcond=None)[0]
    return float(np.sqrt(a[2] + a[0] ** 2 + a[1] ** 2))


def crown_tiara_arc_audit():
    """Measure the crown's front arc against the tiara's: radius ratio over |x| <= 50 mm and flank sag (mm)."""
    off, op = fc.cfg()['crown_off'] + 2.05, []
    for s in np.linspace(fc.s_seam(5, 0.0), fc.s_seam(0, 0.0), 90):
        for c in np.linspace(0.0, fc.c_outer_arch(s), 61):
            p0, nn = fc.sample_crown_dome_mm(float(s), float(c))
            op.append(1e3 * fr.canon_to_head(p0 + off * nn))
    op = np.asarray(op)
    hx = np.arange(0.0, op[:, 0].max() - 1.0, 1.0)
    hy = np.array([op[np.abs(op[:, 0] - x) < 0.6, 1].max() for x in hx])
    tl, wing = np.asarray(ff.round_eye_loop('TIARA_LOOP', fcon.active_loop('TIARA_LOOP')), float), fl.plate_z('forehead-wings')
    dense = np.vstack([tl[i] + (tl[(i + 1) % len(tl)] - tl[i]) * s for i in range(len(tl)) for s in np.linspace(0, 1, 8, endpoint=False)])
    ti = 1e3 * np.array([fr.canon_to_head(fr.project_ray_z(u, v, fr.CANONICAL_CAMERAS['front'], wing)[0]) for u, v in dense])
    tx = np.arange(-50.0, 50.1, 2.0)
    rt = _circle_r(tx, np.array([ti[np.abs(ti[:, 0] - x) < 1.0, 1].max() for x in tx]))
    m, k = hx <= 50.0, hx <= 0.7 * hx[-1]
    rc = _circle_r(np.r_[-hx[m], hx[m]], np.r_[hy[m], hy[m]])
    sag = hy[0] - rt + np.sqrt(rt * rt - hx[k] ** 2) - hy[k]
    return {'crown_tiara_arc_ratio': round(rc / rt, 3), 'crown_flank_sag_mm': round(float(sag.max()), 2)}


#: Crown arch bounds (the no-pancake rule): least plate curvature (1/m), apex drop (mm), shoulder drop band (mm).
CROWN_K_MIN, CROWN_APEX_MIN, CROWN_SH_BAND = 8.0, 0.55, (15.0, 18.5)


def crown_drops():
    """Apex and shoulder drops (mm): the crown's fall from the midline to |c| 0.12 and 0.65 at s -0.15."""
    y_c0 = fc.eval_crown_dome_mm(-0.15, 0.0)[1]
    return float(y_c0 - fc.eval_crown_dome_mm(-0.15, 0.12)[1]), float(y_c0 - fc.eval_crown_dome_mm(-0.15, 0.65)[1])


def crown_arch_audit():
    """Crown arch terms of the form invariants with `crown_arch_ok`: the crown never flattens.

    Apex and shoulder drops, row gap, plate arches, plate curvature and the tiara arc (the no-pancake rule)."""
    apex, sh = (round(v, d) for v, d in zip(crown_drops(), (3, 2)))
    row_gap = round(float(max(fc.s_seam(i, 0.0) - fc.s_seam(i + 1, 0.0) for i in (1, 3, 5, 7))), 4)
    c_arch, c_front = round(float(fc.c_outer_arch(-0.30)), 4), round(float(fc.c_outer_arch(0.65)), 4)
    side_dc = round(float(max(abs(fc.c_outer_arch(fc.s_seam(i + 1, 0.85)) - fc.c_outer_arch(fc.s_seam(i, 0.85)))
                              for i in (1, 3, 5, 7))), 4)
    min_k, ca = _crown_panel_min_k(), crown_tiara_arc_audit()
    ok = bool(apex >= CROWN_APEX_MIN and CROWN_SH_BAND[0] <= sh <= CROWN_SH_BAND[1] and 0.045 <= row_gap <= 0.07 and 0.73 <= c_arch <= 0.87 and c_front <= 0.76
              and min_k >= CROWN_K_MIN and side_dc <= 0.015 and 0.95 <= ca['crown_tiara_arc_ratio'] <= 1.05 and ca['crown_flank_sag_mm'] <= 2.0)
    return {'crown_arch_ok': ok, 'crown_apex_drop_mm': apex, 'crown_shoulder_drop_mm': sh, 'crown_row_gap_rad': row_gap,
            'crown_c_arch_rad': c_arch, 'crown_c_front_rad': c_front, 'crown_min_k_inv_m': min_k, 'crown_side_dc_max_rad': side_dc, **ca}
