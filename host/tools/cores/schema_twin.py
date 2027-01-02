"""Exact Python twin of `wbc_schema.c`, `wbc_schema_geom.c`, and `wbc_schema_qp.c`.

    d, n, s = schema_twin.cap_box_twin(p0, p1, r0, r1, c, h, R)  # exact tapered capsule-OBB twin
    out = schema_twin.room_step_twin(state)                      # exact Python room-shield twin
"""
import functools
import math
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import blas
from machine.body import capsules
from machine.law import room as sr
from machine.law.schema import KIND_DOOR
from machine.stack import qp


@functools.cache
def _parents():
    """Static parent link index table of `wbc_body_t` for payload adjacency checks."""
    from tools.cores import model
    return tuple(r['parent'] for r in model.links())


def _twin_eval_s(a, d, h, r0, dr, sv):
    """Evaluate tapered-capsule clearance and local outward normal at `sv` (twin of `eval_box_s`)."""
    q = a + sv * d
    w = q - np.clip(q, -h, h)
    w2 = float(w[0] * w[0] + w[1] * w[1] + w[2] * w[2])
    rad = r0 + sv * dr
    if w2 > sr.W2_EPS:
        dist = math.sqrt(w2)
        return dist - rad, w * (1.0 / dist)                 # as the C divides once: w / dist parts from that in its last bit
    gaps = h - np.abs(q)
    jm = int(np.argmin(gaps))
    nw = np.zeros(3)
    nw[jm] = 1.0 if q[jm] >= 0.0 else -1.0
    return -float(gaps[jm]) - rad, nw


def _twin_axis_pts(a, d, ha):
    """Collect 2 endpoint and 9 face/midplane clamped breakpoints in `[0, 1]`."""
    pts = [0.0, 1.0]
    for j in range(3):
        inv = (1.0 / float(d[j])) if abs(float(d[j])) > sr.TINY else 0.0
        for bnd in (-float(ha[j]), float(ha[j]), 0.0):
            pts.append(min(1.0, max(0.0, (bnd - float(a[j])) * inv)))
    return pts


def _twin_diag_pts(a, d, ha):
    """Collect 12 equal-face-gap diagonal clamped breakpoints in `[0, 1]`."""
    pts = []
    for j in range(3):
        for k in range(j + 1, 3):
            for s_idx in range(4):
                sj = 1.0 if (s_idx & 1) else -1.0
                sk = 1.0 if (s_idx & 2) else -1.0
                den = sj * float(d[j]) - sk * float(d[k])
                inv = (1.0 / den) if abs(den) > sr.TINY else 0.0
                num = (float(ha[j]) - sj * float(a[j])) - (float(ha[k]) - sk * float(a[k]))
                pts.append(min(1.0, max(0.0, num * inv)))
    return pts


def _twin_interval_pts(a, d, ha, dr, sa, sb):
    """Return the two smooth exterior stationary-point candidates on `(sa, sb)`."""
    sm = 0.5 * (sa + sb)
    qm = a + sm * d
    ml, mh = qm < -ha, qm > ha
    w0 = np.where(ml, a + ha, np.where(mh, a - ha, 0.0))
    v = np.where(ml | mh, d, 0.0)
    av, bv, cv = float(blas.mm(v, v)), float(blas.mm(w0, v)), float(blas.mm(w0, w0))
    s0 = (-bv / av) if av > sr.A_EPS else sa
    disc = max(0.0, av * cv - bv * bv)
    den = av - dr * dr
    taper = abs(dr) > sr.TINY and den > dr * dr * sr.TAPER_EPS and av > sr.A_EPS
    off = ((abs(dr) / av) * math.sqrt(disc / den)) if taper else 0.0
    return min(sb, max(sa, s0 - off)), min(sb, max(sa, s0 + off))


def cap_box_twin(p0, p1, r0, r1, c, h, R):
    """Python twin of `wbc_schema_geom.c::wbc_schema_cap_box`: exact clearance, normal, `s`."""
    p0a, p1a = np.asarray(p0, float), np.asarray(p1, float)
    ca, ha, Ra = np.asarray(c, float), np.asarray(h, float), np.asarray(R, float).reshape(3, 3)
    a = blas.mm(Ra.T, p0a - ca)
    d = blas.mm(Ra.T, p1a - p0a)
    dr = float(r1) - float(r0)
    pts = sorted(_twin_axis_pts(a, d, ha) + _twin_diag_pts(a, d, ha))
    best_d, best_s, best_n = math.inf, 0.0, np.array([0.0, 1.0, 0.0])
    for sv in pts:
        clr, nw = _twin_eval_s(a, d, ha, float(r0), dr, sv)
        if clr < best_d:
            best_d, best_s, best_n = clr, sv, nw
    for idx in range(len(pts) - 1):
        for st in _twin_interval_pts(a, d, ha, dr, pts[idx], pts[idx + 1]):
            clr, nw = _twin_eval_s(a, d, ha, float(r0), dr, st)
            if clr < best_d:
                best_d, best_s, best_n = clr, st, nw
    return float(best_d), blas.mm(Ra, best_n), float(best_s)


def _twin_slab_mask(ylo, yhi, slabs):
    """3-bit foliated SDF slab occupancy mask matching `wbc_schema_geom.c::wbc_schema_slab_mask`."""
    mask = 0
    for s_i, (slo, shi) in enumerate(slabs):
        if yhi >= slo and ylo <= shi:
            mask |= (1 << s_i)
    return mask


def _twin_synergy(ci, link):
    """Upper-body synergy joint indices for capsule `ci` matching `wbc_schema_qp.c::cap_synergy_bits`."""
    pay = ci >= capsules.NUM_BODY
    if ci == sr.CAP_HEAD or (pay and link == sr.LINK_HEAD):
        return sr.HEAD_SYN
    return sr.UPPER_SYN


def _twin_jac_qvel(core, link, r_loc, nw):
    """Point Jacobian row along `nw` in MuJoCo `qvel` coordinates matching `wbc_schema.c::jac_row_qvel`."""
    j6 = core.jacobian(link, r_loc)
    row = np.zeros(j6.shape[1], dtype=np.float64)
    row[:3] = nw
    row[3:6] = blas.mm(nw, j6[3:6, :3])
    row[6:] = blas.mm(nw, j6[3:6, 6:])
    return row


def _twin_pose_caps(core, state):
    """Pose 18 body capsules and up to 4 carried payload slots via `core`."""
    base, q = np.asarray(state['base'], float), np.asarray(state['q'], float)
    t = core.pose(base, q)
    n_caps = capsules.TOTAL_CAPS
    p0, p1 = np.zeros((n_caps, 3)), np.zeros((n_caps, 3))
    lp0, lp1 = np.zeros((n_caps, 3)), np.zeros((n_caps, 3))
    r0, r1 = np.zeros(n_caps), np.zeros(n_caps)
    links, links1, sources = [-1] * n_caps, [-1] * n_caps, [-1] * n_caps
    cap_on = np.zeros(n_caps, dtype=np.uint8)
    for i in range(capsules.NUM_BODY):
        lk0, lk1 = capsules.CAP_LINKS[i], capsules.CAP_LINKS1[i]
        links[i], links1[i], cap_on[i] = lk0, lk1, 1
        lp0[i], lp1[i] = capsules.ROOM_P0[i], capsules.ROOM_P1[i]
        r0[i], r1[i] = capsules.ROOM_R0[i], capsules.ROOM_R1[i]
        p0[i], p1[i] = core.point(lk0, lp0[i]), core.point(lk1, lp1[i])
    payloads = state.get('payloads', ())
    for k in range(min(len(payloads), capsules.NUM_PAYLOAD)):
        ci, pl = capsules.NUM_BODY + k, payloads[k]
        lk = int(pl['link'])
        if 0 <= lk < len(t):
            links[ci] = links1[ci] = lk
            sources[ci], cap_on[ci] = int(pl.get('source_slot', -1)), 1
            lp0[ci], lp1[ci] = np.asarray(pl['p0'], float), np.asarray(pl['p1'], float)
            r0[ci], r1[ci] = float(pl['r0']), float(pl['r1'])
            p0[ci], p1[ci] = core.point(lk, lp0[ci]), core.point(lk, lp1[ci])
    return {'p0': p0, 'p1': p1, 'lp0': lp0, 'lp1': lp1, 'r0': r0, 'r1': r1, 't': t,
            'links': links, 'links1': links1, 'sources': sources, 'cap_on': cap_on}


def _twin_box_mode(b, yhi, state):
    """Resolve affordance permeability mode for room box `b` matching `wbc_schema.c::foliate`."""
    bperm = state.get('box_perm')
    if bperm is not None:
        return int(bperm[b])
    bkind, dopen = state.get('box_kind'), int(state.get('door_open', 0))
    if dopen == sr.DOOR_PUSH and bkind is not None and int(bkind[b]) == KIND_DOOR:
        return sr.PERM_OPEN
    if dopen == sr.DOOR_AJAR and yhi > float(state['furn_max_h']):
        return sr.PERM_RAMP
    tgt, fmode = int(state.get('target_slot', -1)), int(state.get('furn_mode', 0))
    if (tgt >= 0 and int(state['box_slot'][b]) == tgt) or (fmode and yhi <= float(state['furn_max_h'])):
        return sr.PERM_OPEN if fmode == sr.PERM_OPEN else sr.PERM_RAMP
    return sr.PERM_FULL


def _twin_foliate(geom, state):
    """Assign 3-slab occupancy masks and permeability modes onto posed `geom`."""
    nb, floor_y, slabs = int(state['n_box']), float(state['floor_y']), state['slabs']
    thresh = float(state['floor_room']) + float(state['influence'])
    box_slab = np.zeros(nb, dtype=np.uint8)
    box_mode = np.zeros(nb, dtype=np.uint8)
    bc, bh, br = state['box_c'], state['box_h'], state['box_r']
    for b in range(nb):
        ry = float((np.abs(br[b][1, :]) * bh[b]).sum())
        ylo, yhi = float(bc[b][1]) - ry - floor_y, float(bc[b][1]) + ry - floor_y
        box_slab[b] = _twin_slab_mask(ylo, yhi, slabs) if yhi > float(state['step_min_m']) else 0
        box_mode[b] = _twin_box_mode(b, yhi, state)
    cap_slab = np.zeros(capsules.TOTAL_CAPS, dtype=np.uint8)
    for i in range(capsules.TOTAL_CAPS):
        if geom['cap_on'][i]:
            rm = max(float(geom['r0'][i]), float(geom['r1'][i]))
            ylo = min(float(geom['p0'][i, 1]), float(geom['p1'][i, 1])) - rm - thresh - floor_y
            yhi = max(float(geom['p0'][i, 1]), float(geom['p1'][i, 1])) + rm + thresh - floor_y
            cap_slab[i] = _twin_slab_mask(ylo, yhi, slabs)
    geom['cap_slab'], geom['box_slab'], geom['box_mode'] = cap_slab, box_slab, box_mode
    return geom


def _twin_cap_jac(core, geom, ci, sv, nw):
    """Exact capsule Jacobian row at `sv` along `nw` matching `wbc_schema.c::cap_jac_row`."""
    lk0, lk1 = geom['links'][ci], geom['links1'][ci]
    if lk0 == lk1:
        rloc = geom['lp0'][ci] + sv * (geom['lp1'][ci] - geom['lp0'][ci])
        return _twin_jac_qvel(core, lk0, rloc, nw)
    return (1.0 - sv) * _twin_jac_qvel(core, lk0, geom['lp0'][ci], nw) + sv * _twin_jac_qvel(core, lk1, geom['lp1'][ci], nw)


def _twin_cap_fn(geom, skin, ci, nw):
    """World-frame tactile force component on capsule `ci` along normal `nw` (twin of `cap_normal_force`)."""
    if skin is None or ci < 0 or ci >= capsules.NUM_BODY:
        return 0.0
    s0, s1 = sr.CAP_SKIN0[ci], sr.CAP_SKIN1[ci]
    fw = blas.mm(geom['t'][geom['links'][ci], :9].reshape(3, 3), skin[3 * s0:3 * s0 + 3])
    if s1 >= 0:
        fw = fw + blas.mm(geom['t'][sr.CAP_SLINK1[ci], :9].reshape(3, 3), skin[3 * s1:3 * s1 + 3])
    return float(fw[0] * nw[0] + fw[1] * nw[1] + fw[2] * nw[2])


def _twin_broad(geom, ci, c, h, R, thresh):
    """OBB midpoint broadphase matching `wbc_schema_geom.c::wbc_schema_broadphase`."""
    p0, p1 = geom['p0'][ci], geom['p1'][ci]
    mid = 0.5 * (p0 + p1)
    dp = p1 - p0
    bound = 0.5 * math.sqrt(float(blas.mm(dp, dp))) + max(float(geom['r0'][ci]), float(geom['r1'][ci])) + thresh
    loc = np.abs(blas.mm(R.T, mid - c)) - h
    ex = np.maximum(loc, 0.0)
    return float(ex[0] * ex[0] + ex[1] * ex[1] + ex[2] * ex[2]) <= bound * bound


def _twin_crural(geom, state):
    """Evaluate crural capsule clearances and outward normals matching `wbc_schema.c::scan_crural`."""
    nb, thresh = int(state['n_box']), float(state['floor_room']) + float(state['influence'])
    bc, bh, br = state['box_c'], state['box_h'], state['box_r']
    crural_d = np.full(len(capsules.CRURAL), np.finfo(float).max)
    crural_n = np.tile(np.array([0.0, 1.0, 0.0]), (len(capsules.CRURAL), 1))
    for k, ci in enumerate(capsules.CRURAL):
        for b in range(nb):
            if not ((geom['cap_slab'][ci] & geom['box_slab'][b]) and _twin_broad(geom, ci, bc[b], bh[b], br[b], thresh)):
                continue
            clr, nw, _s = cap_box_twin(geom['p0'][ci], geom['p1'][ci], geom['r0'][ci], geom['r1'][ci], bc[b], bh[b], br[b])
            if clr < crural_d[k]:
                crural_d[k], crural_n[k] = clr, nw
    return crural_d, crural_n


def _twin_try_row(rows, minv, jrow, state, info):
    """Append one ECBF row if its permeability-weighted shortfall is positive."""
    ci, bid, clr, perm, nw, blo, bhi, act, v, qacc0 = info
    rate = float(blas.mm(jrow, v))
    qdd0 = float(blas.mm(jrow, qacc0))
    c_vec = blas.mm(minv[act], jrow)
    # one after another, as the C sums them: numpy's own sum goes by pairs, and parts from it in the last bit
    reach = max(float(blas.mm(np.ones(len(blo)), np.maximum(c_vec * blo, c_vec * bhi))), sr.REACH_MIN)
    closing = max(0.0, -rate)
    h_val = clr - float(state['floor_room']) - min((closing * closing) / (2.0 * reach), closing * float(state['horizon']))
    sh = perm * (-float(state['kd']) * rate - float(state['kp']) * h_val - qdd0)
    if sh > 0.0 and len(rows) < sr.MAX_ROWS:
        rows.append((ci, bid, clr, h_val, rate, sh, nw, jrow))


def _twin_is_adj(parents, lp, lb, lb1):
    """Return True if payload link `lp` equals or borders body capsule links `(lb, lb1)`."""
    par_p = parents[lp] if lp > 0 else -1
    return lb == lp or lb1 == lp or lb == par_p or (lb > 0 and parents[lb] == lp)


def _twin_payload_self(core, geom, state, minv, rows, extra):
    """Append payload-vs-body self-collision rows matching `wbc_schema.c::check_payload_body`."""
    blo, bhi, act, v, qacc0, min_d = extra
    if not state.get('payloads'):
        return min_d
    parents = _parents()
    thresh = float(state['floor_room']) + float(state['influence'])
    caps = {'p0': geom['p0'], 'p1': geom['p1'], 'r0': geom['r0'], 'r1': geom['r1']}
    for ci in range(capsules.NUM_BODY, capsules.TOTAL_CAPS):
        lp = geom['links'][ci]
        if not geom['cap_on'][ci] or lp < 0:
            continue
        for j in range(capsules.NUM_BODY):
            if _twin_is_adj(parents, lp, geom['links'][j], geom['links1'][j]):
                continue
            near = capsules.nearest(caps, np.array([[ci, j]]))
            clr = float(near['d'][0])
            min_d = min(min_d, clr)
            if clr < thresh and len(rows) < sr.MAX_ROWS:
                nw, sv, tv = near['n'][0], float(near['s'][0]), float(near['t'][0])
                jrow = _twin_cap_jac(core, geom, ci, sv, nw) - _twin_cap_jac(core, geom, j, tv, nw)
                _twin_try_row(rows, minv, jrow, state, (ci, -(j + 1), clr, 1.0, nw, blo, bhi, act, v, qacc0))
    return min_d


def _twin_collect(core, geom, state, minv):
    """Collect active room ECBF rows for non-crural capsules and payloads (twin of `collect_rows`)."""
    nb, thresh = int(state['n_box']), float(state['floor_room']) + float(state['influence'])
    bc, bh, br, bslot = state['box_c'], state['box_h'], state['box_r'], state['box_slot']
    cyield, skin, act, v, qacc0 = state.get('cap_yield'), state.get('skin_touch'), state['act'], state['v'], state['qacc0']
    sn_thr = float(state.get('surprise_n', sr.SURPRISE_N))
    blo = np.maximum(-sr.PEAK, np.minimum(0.0, state['bemf_lo']))
    bhi = np.minimum(sr.PEAK, np.maximum(0.0, state['bemf_hi']))
    rows, min_d, lse_vals = [], np.finfo(float).max, []
    for ci in range(sr.CAP_UPPER_FIRST, capsules.TOTAL_CAPS):
        if ci in (sr.CAP_KNEE_L, sr.CAP_KNEE_R) or not geom['cap_on'][ci]:
            continue
        for b in range(nb):
            if geom['sources'][ci] >= 0 and int(bslot[b]) == geom['sources'][ci]:
                continue
            if not ((geom['cap_slab'][ci] & geom['box_slab'][b]) and _twin_broad(geom, ci, bc[b], bh[b], br[b], thresh)):
                continue
            clr, nw, sv = cap_box_twin(geom['p0'][ci], geom['p1'][ci], geom['r0'][ci], geom['r1'][ci], bc[b], bh[b], br[b])
            min_d = min(min_d, clr)
            if clr >= thresh:
                continue
            lse_vals.append(clr)
            fn = _twin_cap_fn(geom, skin, ci, nw)
            yld = bool(cyield[ci]) if cyield is not None else False
            perm = sr.permeability(clr, int(geom['box_mode'][b]), floor_room=state['floor_room'],
                                   approach_window=state['approach_window'], yielded=yld, fn=fn, surprise_n=sn_thr)
            if perm > 0.0 and len(rows) < sr.MAX_ROWS:
                jrow = _twin_cap_jac(core, geom, ci, sv, nw)
                _twin_try_row(rows, minv, jrow, state, (ci, b, clr, perm, nw, blo, bhi, act, v, qacc0))
    min_d = _twin_payload_self(core, geom, state, minv, rows, (blo, bhi, act, v, qacc0, min_d))
    return rows, min_d, lse_vals


def _twin_solve_qp(geom, state, minv, rows):
    """Solve Khatib contact + ankle-null ECBF QP (twin of `wbc_schema_qp.c`)."""
    act, ankles, M = state['act'], state['ankles'], state['M']
    syn = sorted({j for r in rows for j in _twin_synergy(r[0], geom['links'][r[0]])})
    nsyn, fz, kr = len(syn), len(syn) - len(ankles), len(rows)
    nc_mat = np.eye(len(M))
    if int(state['n_c']) > 0:
        jc = state['jc'][:int(state['n_c'])]
        jc_m = blas.mm(jc, minv)
        damp = float(state['damp'])
        lam = blas.mm(jc_m, jc.T) + (damp * damp) * np.eye(len(jc))
        nc_mat = nc_mat - blas.mm(jc_m.T, blas.solve(lam, jc))
    phi = blas.mm(nc_mat, minv[:, act])
    q_mat, _r = qp.householder(np.ascontiguousarray(phi[act[ankles], :][:, syn].T))
    z_mat = q_mat[:, len(ankles):]
    j_rows = np.vstack([r[7] for r in rows])
    jz = blas.mm(j_rows, blas.mm(phi[:, syn], z_mat))
    w_syn = 1.0 / np.maximum(np.diag(M)[act[syn]], sr.METRIC_FLOOR)
    nvar, mcon = fz + kr, 2 * kr + 2 * nsyn
    h_qp, g_qp = np.zeros((nvar, nvar)), np.zeros(nvar)
    h_qp[:fz, :fz] = blas.mm(z_mat.T * w_syn, z_mat) + sr.REG_EPS * np.eye(fz)
    h_qp[fz:, fz:] = float(state['spill_kg']) * np.eye(kr)
    a_qp, b_qp = np.zeros((mcon, nvar)), np.zeros(mcon)
    a_qp[:kr, :fz], a_qp[:kr, fz:], b_qp[:kr] = -jz, -np.eye(kr), -np.array([r[5] for r in rows])
    a_qp[kr:2 * kr, fz:] = -np.eye(kr)
    a_qp[2 * kr:2 * kr + nsyn, :fz] = z_mat
    b_qp[2 * kr:2 * kr + nsyn] = np.maximum(0.0, state['hi'][syn] - state['tau0'][syn])
    a_qp[2 * kr + nsyn:, :fz] = -z_mat
    b_qp[2 * kr + nsyn:] = np.maximum(0.0, state['tau0'][syn] - state['lo'][syn])
    x, held, u = qp.solve(h_qp, g_qp, a_qp, b_qp)
    if x is None:
        return None
    dtau = np.zeros(len(act))
    dtau[syn] = blas.mm(z_mat, x[:fz])
    dtau[ankles] = 0.0
    dqdd = blas.mm(phi, dtau)
    dqdd[act[ankles]] = 0.0
    tau = np.clip(state['tau0'] + dtau, state['lo'], state['hi'])
    qacc = state['qacc0'] + dqdd
    kkt, n_held = np.zeros(kr), 0
    for idx_a, r_id in enumerate(held):
        if 0 <= r_id < kr:
            kkt[r_id], n_held = float(u[idx_a]), n_held + 1
    sat = max(abs(float(dtau[dj])) / max(float(state['hi'][dj] - state['tau0'][dj]) if dtau[dj] >= 0.0
              else float(state['tau0'][dj] - state['lo'][dj]), sr.MARGIN_FLOOR) for dj in syn)
    over = min(1.0, max(0.0, (sat - float(state['priority_ratio'])) / max(1.0 - float(state['priority_ratio']), 1e-6)))
    cx, cz = 0.0, 0.0
    for r_i, r in enumerate(rows):
        if sr.CAP_TRUNK_LO <= r[0] <= sr.CAP_SH_HI:
            raw = max(0.0, -float(state['kp']) * r[3] - float(state['kd']) * r[4])
            mag = float(x[fz + r_i]) + over * raw
            cx += mag * float(r[6][0])
            cz += mag * float(r[6][2])
    cn = math.hypot(cx, cz)
    sc = (sr.COM_CAP / cn) if cn > sr.COM_CAP else 1.0
    return (tau, dtau, qacc, dqdd, np.array([cx * sc, 0.0, cz * sc]), x[fz:].copy(), kkt, n_held)


def room_step_twin(state):
    """Exact Python twin of `wbc_schema.c::wbc_schema_room_step` and `wbc_schema_qp.c::wbc_schema_solve_qp`."""
    from tools.cores import wbc as core_wbc
    core = core_wbc.Core()
    geom = _twin_foliate(_twin_pose_caps(core, state), state)
    minv = blas.inv(state['M'])
    crural_d, crural_n = _twin_crural(geom, state)
    rows, min_d, lse_vals = _twin_collect(core, geom, state, minv)
    lse_d = capsules.smooth(lse_vals, float(state['alpha'])) if lse_vals else float(min_d)
    solved = _twin_solve_qp(geom, state, minv, rows) if rows else None
    if solved is None:
        return {
            'tau': np.asarray(state['tau0'], float).copy(), 'dtau': np.zeros(len(state['act'])),
            'qacc': np.asarray(state['qacc0'], float).copy(), 'dqdd': np.zeros(len(state['qacc0'])),
            'com_acc': np.zeros(3), 'lse_d': lse_d, 'min_d': float(min_d),
            'crural_d': crural_d, 'crural_n': crural_n,
            'row_d': np.zeros(0), 'row_h': np.zeros(0), 'row_spill': np.zeros(0),
            'row_kkt': np.zeros(0), 'row_n': np.zeros((0, 3)),
            'row_cap': np.zeros(0, dtype=np.int32), 'row_box': np.zeros(0, dtype=np.int32),
            'cap_slab': geom['cap_slab'], 'box_slab': geom['box_slab'],
            'n_rows': 0, 'n_held': 0, 'evaded': False,
        }
    tau, dtau, qacc, dqdd, com_acc, spill, kkt, n_held = solved
    return {
        'tau': tau, 'dtau': dtau, 'qacc': qacc, 'dqdd': dqdd, 'com_acc': com_acc,
        'lse_d': lse_d, 'min_d': float(min_d), 'crural_d': crural_d, 'crural_n': crural_n,
        'row_d': np.array([r[2] for r in rows]), 'row_h': np.array([r[3] for r in rows]),
        'row_spill': spill, 'row_kkt': kkt, 'row_n': np.vstack([r[6] for r in rows]),
        'row_cap': np.array([r[0] for r in rows], dtype=np.int32),
        'row_box': np.array([r[1] for r in rows], dtype=np.int32),
        'cap_slab': geom['cap_slab'], 'box_slab': geom['box_slab'],
        'n_rows': len(rows), 'n_held': n_held, 'evaded': True,
    }
