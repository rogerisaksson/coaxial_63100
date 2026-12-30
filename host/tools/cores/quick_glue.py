"""C-API glue bindings for the robot's law sub-steps (quick_loop.c, quick_glue.c).

Binds `field.due`, `se2.step_physical_twist`, `touch.step`, `waits.backs`, `motion.surety`,
`emancipation.step`, `emancipation.opened`, `somatic.asked`, and pure-Python twins.
"""
import ctypes
import math

import numpy as np

from tools.cores import quick

_ZERO_F = 0.0

#: Keys laid on `g` by `quick_law.laid(g)` (rebound to pure-Python twins by `twins(g)`).
KEYS = ('given', 'shielded', 'em_held', 'beside_fill', 'seen_fn', 'quick_drives', 'told_fn', 'seat_sum',
        'unfelt_lean', 'field_due', 'twist_fn', 'touch_fn', 'waits_backs', 'surety_fn', 'melt_step',
        'em_step', 'em_settled', 'em_opened', 'somatic_asked')


def _twins_laid(orig_g):
    """Bind `unfelt_lean` and `melt_step`, python's own with the extension or without."""
    from machine.law import composer, melt
    from machine.senses import observer
    from machine.texts import ortho
    furn = ortho.FURNITURE

    def unfelt_lean(told, weighed):
        if not any(told.tolist()):
            return float(weighed[0]) - 1.0, 0.0
        return float(weighed[0] - observer.said(told)[0]), float(told[furn].sum())
    orig_g['unfelt_lean'] = unfelt_lean

    def melt_step(g, out, told, weighed, dt):
        # at rest - told none, its melt and rest at zero: `melting` - its call skipped, its working set's 0 laid as
        # its composed call lays it (`composer.rested`): 0.5 us a law pass at rest
        if (not any(told.tolist()) and not g.get('melt', 0.0) and not g.get('rested', 0.0)
                and not g.get('melt_was', 0.0) and not g.get('rested_was', 0.0)):
            composer.rested(g, melt.step)
            return
        melt.step(g, out, told, weighed, dt)
    orig_g['melt_step'] = melt_step


def _steps_laid(orig_g, q):
    """Bind `field_due`, `twist_fn` and `touch_fn` to the extension's, each python's own where what it was laid on moved."""
    from machine.law import latent, modal, se2
    from machine.senses import field, touch
    miss = quick.MISS
    c_col, a_col, edge_s, fd_run = latent.CONTACT, latent.AT, float(latent.EDGE_S), q.field_due

    def field_due(g, dt):
        t = g['t']
        got = fd_run(g['tab'], c_col, a_col, t - dt + edge_s, t + dt + edge_s, miss)
        return field.due(g['tab'], t, dt) if got is miss else got
    orig_g['field_due'] = field_due

    orig_tw = orig_g['twist_step']
    t_at, t_tp, t_fn, _t_keep = orig_tw.laid
    tw_fp = ctypes.cast(t_fn, ctypes.c_void_p).value
    tw_idx = (se2.W_HEADING, se2.W_TARGET, se2.W_HAS, se2.W_TWIST.start, se2.W_ACTUAL.start, se2.W_ACTIVE,
              se2.W_STOP, se2.W_T, se2.W_BACK, se2.W_BACKING, se2.W_CLEAR, modal.FLOOR)
    tw_words, tw_fr, tw_run = orig_g['words'], orig_g['fr'], q.twist_step
    orig_g['twist_fn'] = lambda g, dt, out: (
        None if (g is orig_g and g['twist_step'] is orig_tw
                 and tw_run(tw_fp, t_at, t_tp, tw_words, tw_idx, g, dt, tw_fr))
        else se2.step_physical_twist(g, dt, out))

    orig_tc = orig_g['touched_step']
    tc_at, tc_tp, tc_fn, _tc_keep = orig_tc.laid
    tc_fp, tc_run = ctypes.cast(tc_fn, ctypes.c_void_p).value, q.touch_step
    orig_g['touch_fn'] = lambda g, out, dt: (
        None if (g is orig_g and g['touched_step'] is orig_tc and tc_run(tc_fp, tc_at, tc_tp, g, dt))
        else touch.step(g, out, dt))


def _waits_laid(orig_g, q):
    """Bind `waits_backs` to the extension's: the robot's waits shifted back, its labels and its jump's times with them."""
    from machine.law import waits
    miss = quick.MISS
    orig_w = orig_g['waits']
    wb_fp = ctypes.cast(orig_w.backs_c, ctypes.c_void_p).value
    wb_wp, wb_run = ctypes.addressof(orig_w.w), q.waits_backs
    a0, a1, a2, a3, a4, empty_t = orig_w.at

    def waits_backs(g, dt):
        if g is not orig_g or g['waits'] is not orig_w:
            waits.backs(g, dt)
            return
        shifts = wb_run(wb_fp, orig_w.k, wb_wp, a0, a1, a2, a3, a4, empty_t, orig_w.rows, g, dt, miss)
        if shifts is None:
            return
        if shifts is miss:
            waits.backs(g, dt)
            return
        t = g['t']
        labels = []
        for wt_, nm in g['labels']:
            for sh, first in shifts:
                wt_ = wt_ + sh * (wt_ >= first)
            labels.append((wt_, nm))
        g['labels'] = labels
        held_, _r, landed, sunk, _b = (sh for sh, _f in shifts)
        g['_jump_until'] = g.get('_jump_until', 0.0) + held_ * (g.get('_jump_until', 0.0) > t)
        g['_jump_until'] = g['_jump_until'] + landed * (g['_jump_until'] > t)
        g['_jump_throw'] = g.get('_jump_throw', 0.0) + sunk * (g.get('_jump_throw', 0.0) > t)
        g['_jump_until'] = g['_jump_until'] + sunk * (g['_jump_until'] > t)
    orig_g['waits_backs'] = waits_backs


def _surety_laid(orig_g, q):
    """Bind `surety_fn` to the extension's on the surety's field as laid."""
    from machine.law import motion
    from tools.cores import surety as c_surety
    orig_sf = orig_g['surety_field']
    s_at, s_sp, _s_keep = orig_sf.laid
    s_fp, s_run = ctypes.cast(c_surety.typed(), ctypes.c_void_p).value, q.surety
    orig_g['surety_fn'] = lambda g, dt: (
        s_run(s_fp, s_at, s_sp, g, dt, math.nan) if (g is orig_g and g['surety_field'] is orig_sf)
        else motion.surety(g, dt))


def loop_laid(orig_g, q):
    """Bind `field.due`, `twist_step`, `touch_step`, `waits.backs`, `surety`, and `melt.step`."""
    from machine.law import motion, se2, waits
    from machine.senses import field, touch
    _twins_laid(orig_g)
    if q is None:
        orig_g['field_due'] = lambda g, dt: field.due(g['tab'], g['t'], dt)
        orig_g['twist_fn'] = lambda g, dt, out: se2.step_physical_twist(g, dt, out)
        orig_g['touch_fn'] = lambda g, out, dt: touch.step(g, out, dt)
        orig_g['waits_backs'] = lambda g, dt: waits.backs(g, dt)
        orig_g['surety_fn'] = lambda g, dt: motion.surety(g, dt)
        return
    _steps_laid(orig_g, q)
    _waits_laid(orig_g, q)
    _surety_laid(orig_g, q)


def _release_laid(orig_g, q):
    """Bind `em_step` and `em_opened` to the extension's, each python's own where what it was laid on moved."""
    from machine.law import modal
    from machine.moves import cascade, emancipation
    fl_idx = modal.FLOOR
    miss = quick.MISS
    loads_buf = orig_g['_loads_buf'] = np.empty(2, dtype=np.float64)
    leg_idx = np.ascontiguousarray(np.vstack([emancipation.REF_LEG, emancipation.RATE_LEG, emancipation.ACC_LEG]),
                                   dtype=np.intp)
    no_rel = emancipation.NO_RELEASE
    orig_asked, em_gated, orig_rel = orig_g['em_asked'], emancipation.gated, orig_g['em_released']
    w_idx, lg_idx, em_run = modal.WEIGHT, modal.LET_GO.start, q.em_step

    def em_step(g, s, out, told, dt):
        if g is not orig_g or g['em_asked'] is not orig_asked or g['em_released'] is not orig_rel:
            return emancipation.step(g, s, out, told, dt)
        got = em_run(g, s, out, told, dt, loads_buf, no_rel, orig_asked, em_gated, orig_rel,
                     w_idx, fl_idx, lg_idx, leg_idx, miss)
        if got is not miss:
            return got
        return emancipation.step(g, s, out, told, dt)
    orig_g['em_step'] = em_step

    orig_open, hip_fn = orig_g['em_opening'], emancipation.hipped
    let_view = orig_g['a'][modal.LET_GO]
    kp_o, kd_o, hr_o, op_run = cascade.OPEN['kp'], cascade.OPEN['kd'], cascade.HANG_RATE, q.em_opened

    def em_opened(g, s, ask, dt):
        if (g is orig_g and g['em_opening'] is orig_open
                and op_run(g, s, ask, dt, orig_open, hip_fn, let_view, kp_o, kd_o, hr_o, (g['out'], g['told']))):
            return
        emancipation.opened(g, s, ask, dt)
    orig_g['em_opened'] = em_opened


def _somatic_laid(orig_g, q):
    """Bind `somatic_asked` to the extension's on the soma's parts as laid."""
    from machine.law import impedance, latent, modal, somatic
    from machine.moves import seated
    from machine.texts import ortho
    from tools.cores import borne as c_borne
    edge_buf = orig_g['_edge_buf'] = np.empty(2, dtype=np.float64)
    fists_init = orig_g.setdefault('fists', np.zeros(somatic.FIST_STATE_LEN, dtype=np.float64))
    way_view, rot_view = orig_g['fr'][somatic.ALONG_SL], orig_g['fr'][modal.ROT]
    orig_capped, orig_leaned, orig_kept = orig_g['capped'], orig_g['leaned'], orig_g['kept']
    nc_ptr = ctypes.addressof(orig_g['borne'].kept[0]) + c_borne.Borne.nc.offset
    s_consts = (latent.SLID, modal.WEIGHT, ortho.PALMAR, float(impedance.PROP_ON),
                float(somatic.ROW_BPM), 2.0 * float(seated.RESTS))
    som_run = q.somatic_asked

    def somatic_asked(g, s, out, told, ask):
        if (g is orig_g and g['capped'] is orig_capped and g['leaned'] is orig_leaned and g['kept'] is orig_kept
                and som_run(g, s, out, told, ask, edge_buf, way_view, rot_view, orig_capped, orig_leaned, orig_kept,
                            nc_ptr, s_consts, fists_init, _ZERO_F)):
            somatic.equinus_ankle(g, s, told, ask)
            return
        somatic.asked(g, s, out, told, ask)
    orig_g['somatic_asked'] = somatic_asked


def glue_laid(orig_g, q):
    """Bind `emancipation.step`, `emancipation.settled`, `emancipation.opened`, and `somatic.asked`."""
    from machine.law import composer, modal, somatic
    from machine.moves import emancipation
    fl_idx = modal.FLOOR

    def em_settled(g, acc, s):
        iota = g['emancipation']['iota']
        if iota[0] or iota[1]:
            acc = emancipation.counterweighted(acc, g)
        else:                       # at rest its rest, the ask as it was: the call skipped, its working set's 0 laid
            composer.rested(g, emancipation.counterweighted)
        obs = g['observer']
        return g['settling'](acc, obs['soled'], obs['row'], obs['latch_of'], obs['points'], g['told'],
                             float(g['fr'][fl_idx]), g['sat'], float(s['prop'][0]), s['vcom'])
    orig_g['em_settled'] = em_settled

    if q is None:
        orig_g['em_step'] = lambda g, s, out, told, dt: emancipation.step(g, s, out, told, dt)
        orig_g['em_opened'] = lambda g, s, ask, dt: emancipation.opened(g, s, ask, dt)
        orig_g['somatic_asked'] = lambda g, s, out, told, ask: somatic.asked(g, s, out, told, ask)
        return
    _release_laid(orig_g, q)
    _somatic_laid(orig_g, q)


def twins(g):
    """Rebind `KEYS` on `g` to pure-Python reference callables (called from `tools.cores.motion.twins`)."""
    from machine.law import melt, modal, motion, schema, se2, somatic, waits
    from machine.moves import emancipation, leap
    from machine.senses import field, observer, touch
    from machine.texts import ortho
    touch_n = float(leap.TOUCH_N)

    def seat_py(g_, s, got):
        out = g_['seat_f']
        vals = [0.0] * len(out)
        for c, f in zip(s.get('contacts', ()), got.get('borne', ())):
            vals[c.get('corner', 0)] += float(f[1]) * float('corner' in c)
        out[:] = vals

    def told_py(g_):
        got, kept = g_['got'], g_['drives'][1]
        kept['qacc'][:], kept['tau'][:], kept['jeff'][:], kept['over'][:] = got['qacc'], got['tau'], g_['jeff'], got['over']

    g.update(
        given=lambda g_, a, y, posed: modal.given(a, y, posed, g_['body'].knees, g_['bend'], g_['fr'], g_['pitched']),
        shielded=lambda g_, near, s, ask, volts: schema.shielded(g_['body'], near, s, ask, volts, g_['shield']),
        em_held=lambda g_, s, unfelt: emancipation.held(g_, s, (g_['loads'][0] >= touch_n, g_['loads'][1] >= touch_n), unfelt),
        beside_fill=None,
        seen_fn=motion.seen,
        told_fn=told_py,
        seat_sum=seat_py,
        unfelt_lean=lambda told, weighed: (float(weighed[0] - observer.said(told)[0]), float(told[ortho.FURNITURE].sum())),
        field_due=lambda g_, dt: field.due(g_['tab'], g_['t'], dt),
        twist_fn=lambda g_, dt, out: se2.step_physical_twist(g_, dt, out),
        touch_fn=lambda g_, out, dt: touch.step(g_, out, dt),
        waits_backs=waits.backs,
        surety_fn=motion.surety,
        melt_step=melt.step,
        em_step=emancipation.step,
        em_settled=lambda g_, acc, s: emancipation.settled(emancipation.counterweighted(acc, g_), g_, s),
        em_opened=emancipation.opened,
        somatic_asked=somatic.asked,
    )
