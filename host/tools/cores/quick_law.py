"""C-API glue bindings for the robot's law pass and 1 kHz loop (quick_law.c, quick_loop.c).

Each factory lays its CPython C-API entry point once on `g` (or `s`) and falls back to the exact Python
reference where `_quick` is unavailable, `g` or a hook was rebound (tests/twins), or C returns `MISS`.
"""
import ctypes
from typing import Any

import numpy as np

from machine.carried import carrying
from tools.cores import quick, quick_glue

_ONES3 = np.ones(3, dtype=np.float64)
KEYS = quick_glue.KEYS
twins = quick_glue.twins


def given_laid(orig_g, knees, bend, fr, pitched_fn):
    """Bind `modal.given` to `_quick.given` (quick_law.c), falling back to `modal.given`."""
    from machine.law import modal
    q = quick.module()
    if q is None:
        return lambda g, a, y, posed: modal.given(a, y, posed, g['body'].knees, g['bend'], g['fr'], g['pitched'])
    offsets = (modal.ST0, modal.LG0, modal.COM_ACC.start, modal.TURNED, modal.KDOT.start, modal.BEND_RATE,
               modal.SETTLE.start, modal.ED0, modal.STRIDES, modal.BORNE, modal.RS0, modal.FL0, modal.SW0,
               modal.FD0, modal.FR0, modal.VSOLE.start, modal.SOLE_ACC.start, modal.ROT.start)
    ctx = q.given_ctx(offsets, float(modal.RECLINED_RAD), quick.MISS)
    k0, k1, run, miss = int(knees[0]), int(knees[1]), q.given, quick.MISS

    def given(g, a, y, posed):
        if g is not orig_g or g['pitched'] is not pitched_fn:
            return modal.given(a, y, posed, g['body'].knees, g['bend'], g['fr'], g['pitched'])
        sw_at, pose, turns, tips = posed
        got = run(ctx, a, y, sw_at, pose, turns, tips, k0, k1, bend, fr, pitched_fn)
        if got is not miss:
            return got
        return modal.given(a, y, posed, g['body'].knees, g['bend'], g['fr'], g['pitched'])
    return carrying(given, ctx=ctx)


def shielded_laid(orig_g, body, shield_fn):
    """Bind `schema.shielded` fast path to `_quick.shielded` (quick_law.c), falling back to `schema.shielded`."""
    from machine.law import schema
    q = quick.module()
    if q is None:
        return lambda g, near, s, ask, volts: schema.shielded(g['body'], near, s, ask, volts, g['shield'])
    act, thresh = body.act, np.ascontiguousarray(schema.THRESH, dtype=np.float64)
    run, miss = q.shielded, quick.MISS

    def shielded(g, near, s, ask, volts):
        if g is not orig_g or g['shield'] is not shield_fn:
            return schema.shielded(g['body'], near, s, ask, volts, g['shield'])
        got = run(near['d'], near['J'], s['M'], s['v'], s['q'], ask['posture'], volts, act, thresh,
                  shield_fn, miss)
        if got is not miss:
            return got
        return schema.shielded(g['body'], near, s, ask, volts, g['shield'])
    return shielded


def held_laid(orig_g):
    """Bind `emancipation.held` + `observer.bearing` scan to `_quick.held` (quick_law.c)."""
    from machine.law import modal
    from machine.moves import emancipation, leap
    q = quick.module()
    touch_n, strides_idx = float(leap.TOUCH_N), modal.STRIDES
    buf = orig_g['_held_pts'] = np.empty((8, 3), dtype=np.float64)
    if q is None:
        def held_py(g, s, unfelt):
            ld = g['loads']
            return emancipation.held(g, s, (ld[0] >= touch_n, ld[1] >= touch_n), unfelt)
        return held_py
    obs = orig_g['observer']
    cols, skin_, row, pushes = obs['cols'].tolist(), obs['skin'], obs['row'].tolist(), int(obs['pushes'])
    n = len(cols)
    rows_plan = [(p, row[p], cols[p], cols[p + 1] if p + 1 < n else pushes) for p in range(n) if skin_[p]]
    plan = np.ascontiguousarray(rows_plan, dtype=np.int32).reshape(-1, 4)
    run, miss = q.held, quick.MISS

    def held(g, s, unfelt):
        ld = g['loads']
        if g is not orig_g:
            return emancipation.held(g, s, (ld[0] >= touch_n, ld[1] >= touch_n), unfelt)
        feet, o = s['feet'], g['observer']
        got = run(ld[0], ld[1], touch_n, g['emancipation']['iota'], o['latched'], plan, o['f'], o['points'],
                  feet[0]['pts'], feet[1]['pts'], buf, float(g['a'][strides_idx]), unfelt, miss)
        if got is not miss:
            return got
        return emancipation.held(g, s, (ld[0] >= touch_n, ld[1] >= touch_n), unfelt)
    return held


def beside_fill_laid(orig_g):
    """Bind `observer._beside_fill` plus `_sense_mid` `grip_xmat` / `v_act` gather to `_quick.beside_fill`."""
    q = quick.module()
    body, limbs = orig_g['body'], orig_g['limbs']
    nq, nd = int(body.m.nq), int(len(body.act))
    h0, h1 = int(limbs['hips'][0]), int(limbs['hips'][1])
    s0, s1 = int(limbs['shoulders'][0]), int(limbs['shoulders'][1])
    e0, e1 = int(limbs['elbows'][0]), int(limbs['elbows'][1])
    idx6 = (h0, h1, s0, s1, e0, e1)
    g4, act = tuple(int(v) for v in orig_g['grip_at'].ravel()), body.act
    slots = tuple((np.empty((2, 3)), np.empty(2), np.empty(2), np.empty(nq), np.empty((2, 2, 3, 3)), np.empty(nd))
                  for _ in range(2))
    orig_g['_grip_xmat'], orig_g['_v_act'] = slots[0][4], slots[0][5]
    turn = [0]
    run = None if q is None else q.beside_fill

    def fill(g, body_, s, qpos):
        t = turn[0] ^ 1
        turn[0] = t
        hips, arms, elbows, qp, gx, va = slots[t]
        if (g is orig_g and run is not None and len(qpos) == nq
                and run(body_.d.xpos, s['q'], qpos, idx6, hips, arms, elbows, qp,
                        body_.d.xmat, g4, gx, s['v'], act, va)):
            s['hips'], s['arms'], s['elbows'], s['qpos'] = hips, arms, elbows, qp
            g['_grip_xmat'], g['_v_act'] = gx, va
            return
        xpos, sq = body_.d.xpos, s['q']
        hips[0], hips[1] = xpos[h0], xpos[h1]
        arms[0], arms[1] = sq[s0], sq[s1]
        elbows[0], elbows[1] = sq[e0], sq[e1]
        if len(qpos) == nq:
            np.copyto(qp, qpos)
            s['qpos'] = qp
        else:
            s['qpos'] = qpos.copy()
        s['hips'], s['arms'], s['elbows'] = hips, arms, elbows
        g['_grip_xmat'] = body_.d.xmat[g['grip_at']].reshape(2, 2, 3, 3)
        g['_v_act'] = s['v'][body_.act]
    return fill


def _overlapped(orig_g, overlap):
    """What `observer.beside` runs while its C is out: the grip felt, the InEKF's points laid and, the robot not seated,
    what bears it read - the points, their shares and whether it was read in `overlap`."""
    from machine.law import latent, modal, postures
    from machine.senses import edge
    from machine.texts import ortho
    palmar_off = latent.MANIFOLD.start + ortho.PALMAR
    to_sl, ischial, wt_idx, lg_sl = latent.TO, postures.ISCHIAL, modal.WEIGHT, modal.LET_GO
    palmar_idx, orig_glue = ortho.PALMAR, orig_g['inekf_glue']

    def _mid(g_, body_, s, dt):
        y_in, wt = g_['sense'], float(g_['fr'][wt_idx])
        gx = g_['_grip_xmat'] if g_ is orig_g else body_.d.xmat[g_['grip_at']].reshape(2, 2, 3, 3)
        tv = g_['_touch_v'] if g_ is orig_g else y_in[edge.TOUCH].reshape(-1, 3)
        va = g_['_v_act'] if g_ is orig_g else s['v'][body_.act]
        g_['grip'] = g_['felt'](g_['grip'], g_['grip_seen'], g_['grip_settled'], gx,
                                tv, g_['est']['slip'], wt, dt, g_['grip_prior'])
        g_['loads'] = y_in[edge.LOAD].tolist()
        g_['held'] = g_['outside'](g_['grip'], g_['situations']['grips'])
        g_['_mu'] = g_['sloped'](g_['grip'], g_['situations']['grips'])
        g_['_bounds'] = g_['bounds'](va, float(y_in[edge.LINK][0]))
        glue = g_['inekf_glue']
        if g_ is orig_g and glue is orig_glue and glue is not None:
            f = g_['inekf']
            local, weights, sh = glue.bearing(y_in, _ONES3)
            pts_fn = g_['inekf_points']
            anchors = pts_fn(body_, y_in, local, weights)
            soles = pts_fn(body_, y_in, *f['last']) if 'last' in f else anchors
            f['last'] = (local, weights)
            overlap[0], overlap[1], overlap[2] = soles, anchors, sh
        else:
            overlap[0] = None
        told = g_['told']
        if g_ is orig_g and float(told[ischial]) <= 0.0:
            palmar = g_['palmar'] = min(float(told[palmar_idx]), float(g_['st'][to_sl][palmar_off]))
            s['prop'], s['contacts'], s['palms'] = g_['borne'](body_, s, y_in, wt, palmar, g_['a'][lg_sl], g_)
            overlap[3] = True
        else:
            overlap[3] = False
    return _mid


def seen_laid(orig_g):
    """Overlap `inekf_points` and non-seated `borne` with `wbc_gmo_step` inside `observer.beside`."""
    from machine.law import latent, modal, motion
    from machine.senses import inekf, observer
    from machine.texts import ortho
    r1, r2, r3 = motion.OBS_R1, motion.OBS_R2, motion.OBS_R3
    palmar_off = latent.MANIFOLD.start + ortho.PALMAR
    to_sl, wt_idx, lg_sl, palmar_idx = latent.TO, modal.WEIGHT, modal.LET_GO, ortho.PALMAR
    overlap: list[Any] = [None, None, None, False]
    mid = _overlapped(orig_g, overlap)

    def seen(g, dt):
        body, limbs = g['body'], g['limbs']
        qpos, qvel = g['estimated'](g['est'], body, g['sense'], dt)
        s = observer.beside(g['observer'], g, body, limbs, qpos, qvel, dt, mid=mid)
        obs = g['observer']
        soles_n, un, nrm, wt = obs['soles'], g['unanchored'], obs['normal'], float(g['fr'][wt_idx])
        s0, s1 = float(soles_n[0]) * float(un[0]) / wt, float(soles_n[1]) * float(un[1]) / wt
        s2 = float((nrm[r1] + nrm[r2]) + nrm[r3]) / wt
        if g is orig_g and overlap[0] is not None:
            soles, anchors, sh = overlap[0], overlap[1], overlap[2]
            sh[0], sh[1], sh[2] = s0, s1, s2 * float(sh[2])
            f, y_in = g['inekf'], g['sense']
            g['inekf_glue'].rolled(f, soles, anchors, sh, dt)
            g['inekf_step'](f, y_in, soles, anchors, sh, dt)
        else:
            shares = g['_shares']
            shares[0], shares[1], shares[2] = s0, s1, s2
            inekf.stepped(g['inekf'], body, g['sense'], shares, dt, g['inekf_points'], g['inekf_step'], glue=g['inekf_glue'])
        if not (g is orig_g and overlap[3]):
            palmar = g['palmar'] = min(float(g['told'][palmar_idx]), float(g['st'][to_sl][palmar_off]))
            s['prop'], s['contacts'], s['palms'] = g['borne'](body, s, g['sense'], wt, palmar, g['a'][lg_sl], g)
        return s
    return seen


def drives_laid(orig_g):
    """Bind `motion.drives` C call + surety/left dict sync to `_quick.drives` (quick_loop.c)."""
    from machine.law import se2
    from tools.cores import tick as c_tick
    q = quick.module()
    off_s = c_tick.Tick.surety.offset
    if q is None or c_tick.Tick.left.offset != off_s + 8 or c_tick.Tick.vec.offset != off_s + 16:
        def drives_py(g, dt, step):
            _at, _tick, t_s, vec = g['tick']
            at, fn = step
            t_s.surety, t_s.left = g['surety'], g['left']
            fn(at, dt, g['t'], g['wo'], se2.limp(g))
            s_ax, s_lat, d_ax, d_lat, g['surety_probe'] = vec.tolist()
            g['surety'], g['surety_vec'], g['left'] = t_s.surety, (s_ax, s_lat, d_ax, d_lat), t_s.left
        return drives_py
    td_ptr, run, limp_fn, fn_cache = orig_g['tick'][0] + off_s, q.drives, se2.limp, {}

    def addressed(fn):
        """The address of the step `fn` in C, 0 where it has none, kept by its identity."""
        try:
            fp = ctypes.cast(fn, ctypes.c_void_p).value or 0
        except (TypeError, ctypes.ArgumentError):
            fp = 0
        fn_cache[id(fn)] = (fn, fp)
        return fp

    def drives(g, dt, step):
        at, fn = step
        held = fn_cache.get(id(fn)) if g is orig_g else (fn, 0)
        fp = held[1] if held is not None and held[0] is fn else addressed(fn)
        if fp:
            run(fp, at, td_ptr, dt, g['t'], g['wo'], limp_fn(g), g)
            return
        _at, _tick, t_s, vec = g['tick']
        t_s.surety, t_s.left = g['surety'], g['left']
        fn(at, dt, g['t'], g['wo'], limp_fn(g))
        s_ax, s_lat, d_ax, d_lat, g['surety_probe'] = vec.tolist()
        g['surety'], g['surety_vec'], g['left'] = t_s.surety, (s_ax, s_lat, d_ax, d_lat), t_s.left
    return drives


def told_laid(orig_g):
    """Bind `motion._told` 4 array copies to `_quick.told` (quick_loop.c)."""
    q = quick.module()
    kept = orig_g['drives'][1]
    dq, dt_, dj, do = kept['qacc'], kept['tau'], kept['jeff'], kept['over']
    run = None if q is None else q.told

    def told(g):
        got = g['got']
        if g is orig_g and run is not None and run(got, dq, dt_, dj, do, g['jeff']):
            return
        k = g['drives'][1]
        k['qacc'][:], k['tau'][:], k['jeff'][:], k['over'][:] = got['qacc'], got['tau'], g['jeff'], got['over']
    return told


def seat_f_laid(orig_g):
    """Bind `motion.control` seat-corner force sum to `_quick.seat_f` (quick_loop.c)."""
    q = quick.module()
    run = None if q is None else q.seat_f

    def sum_seat(g, s, got):
        out = g['seat_f']
        contacts, borne = s.get('contacts', ()), got.get('borne', ())
        if run is not None and run(contacts, borne, out):
            return
        vals = [0.0] * len(out)
        for c, f in zip(contacts, borne):
            vals[c.get('corner', 0)] += float(f[1]) * float('corner' in c)
        out[:] = vals
    return sum_seat


def post_laid(s, k_avg):
    """Bind `worker.stepped` post-step (fallen + averaged + drawn) to `_quick.post` (quick_loop.c)."""
    from machine.body import heat
    from machine.world import referee
    from tools.cores import world as c_world
    q = quick.module()
    g = s['g']
    world = g['world']
    avg_fn, p_ref, t_at, p_at = s['_avg']
    if q is None:
        def post_py():
            if s['fallen_at'] is None and referee.fallen(g, world):
                s['fallen_at'] = g['t']
            s['passes'] += 1
            avg_fn(p_ref, k_avg, t_at, p_at)
            s['watts'] += k_avg * (world.drawn() - s['watts'])
        return post_py
    p_fn_ptr = ctypes.cast(c_world.typed().wbh_world_paired, ctypes.c_void_p).value
    a_fn_ptr = ctypes.cast(avg_fn, ctypes.c_void_p).value
    d_fn_ptr = ctypes.cast(world._drawn, ctypes.c_void_p).value
    pass_at = ctypes.addressof(world.passing)
    d0, d1, d2, d3 = world._drawn_of
    hk, sw = float(heat.HOUSEKEEPING_W), float(heat.SWITCHING_W)
    run, fallen_py, below_of, model = q.post, referee.fallen, referee.below, world.model

    def post():
        sprung = world.sprung
        dm = world._at(world.motor) if sprung else world.passing.ctrl
        dv = world._at(world.boxes.w) if sprung else None
        check_fall = False
        steps_at = a_at = b_at = 0
        below = 0.0
        stands, w_steps = s['fallen_at'] is None, world._steps
        st = g.get('_ref_st') if stands else None
        if (st is not None and st[0] is model and g['told'] is st[6]
                and g.get('active_entry') is st[8] and not st[9] and w_steps is not None):
            check_fall = True
            steps_at, a_at, b_at = w_steps[0], st[2], st[3]
            below = below_of(g, world)
        elif stands and fallen_py(g, world):
            s['fallen_at'] = g['t']
        fallen, watts = run(check_fall, p_fn_ptr, steps_at, a_at, b_at, below,
                            a_fn_ptr, pass_at, k_avg, t_at, p_at,
                            d_fn_ptr, dm, dv, d0, d1, d2, d3, hk, sw)
        if fallen:
            s['fallen_at'] = g['t']
        s['passes'] += 1
        s['watts'] += k_avg * (watts - s['watts'])
    return post


def laid(g):
    """Lay every C-API law and 1 kHz glue callable onto `g` (called once from `motion.laid`)."""
    from machine.senses import edge
    body, q = g['body'], quick.module()
    g['_touch_v'] = g['sense'][edge.TOUCH].reshape(-1, 3)
    g['_w_sw'] = np.empty_like(g['weighed_w'])
    g['given'] = given_laid(g, body.knees, g['bend'], g['fr'], g['pitched'])
    g['shielded'] = shielded_laid(g, body, g['shield'])
    g['em_held'] = held_laid(g)
    g['beside_fill'] = beside_fill_laid(g)
    g['seen_fn'] = seen_laid(g)
    g['quick_drives'] = drives_laid(g)
    g['told_fn'] = told_laid(g)
    g['seat_sum'] = seat_f_laid(g)
    quick_glue.loop_laid(g, q)
    quick_glue.glue_laid(g, q)
