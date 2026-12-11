"""The robot's upper-body yield, shank recoil and ask in C: support.couple and impedance.ask."""
import os
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
import numpy as np

from machine.law import latent, modal
from machine.senses import edge, touch

_SHANK_L, _SHANK_R = edge.SKIN.index('left_shank'), edge.SKIN.index('right_shank')


def step_modal(g, s, y, y_in, out):
    """The robot's upper body's yield and the loop's ask: `support.couple` and `impedance.ask` in C bit
    for bit (`g['couple']`, `g['impedance']`, `laid`), recoiling laterally off an airborne shank strike."""
    a, fr = g.get('a'), g.get('fr')
    if (a is not None and fr is not None and type(y_in) is np.ndarray
            and y_in.size >= edge.TOUCH.stop):
        dt, st_f, target = float(fr[modal.DT]), float(g.get('_flank_lat', 0.0)), 0.0
        if 1.0 - float(a[modal.BORNE]) > 0.5 and float(a[modal.STRIDES]) > 0.25:
            t_arr, wt = y_in[edge.TOUCH].reshape(-1, 3), float(fr[modal.WEIGHT])
            fl = (1.0 - float(a[modal.STANCE][0])) * float(np.linalg.norm(t_arr[_SHANK_L]))
            fr_ = (1.0 - float(a[modal.STANCE][1])) * float(np.linalg.norm(t_arr[_SHANK_R]))
            ul = min(1.0, max(0.0, (fl - 0.25 * wt) / (0.25 * wt)))
            ur = min(1.0, max(0.0, (fr_ - 0.25 * wt) / (0.25 * wt)))
            target = -(ul - ur) * 0.25
        tau = touch.T['act_ramp_s'] if abs(target) > abs(st_f) else touch.T['stand_off_s']
        st_f += min(1.0, dt / tau) * (target - st_f)
        st_f = 0.0 if abs(st_f) < 1e-9 and target == 0.0 else st_f
        g['_flank_lat'] = st_f
        if st_f != 0.0:
            out[latent.REF][modal.LATERAL] += st_f
    qd_buf = g.get('_qd_j')
    if qd_buf is not None and type(y_in) is np.ndarray and y_in.dtype == np.float64:
        qd = y_in[edge.QD].take(g['_joints_i'], out=qd_buf)
    else:
        qd = y_in[edge.QD][g['joints']]
        if not (type(qd) is np.ndarray and qd.dtype == np.float64 and qd.flags.c_contiguous):
            qd = np.ascontiguousarray(qd, dtype=np.float64)
    sq = s['q']
    if not (type(sq) is np.ndarray and sq.dtype == np.float64 and sq.flags.c_contiguous):
        sq = np.ascontiguousarray(sq, dtype=np.float64)
    return g['couple'](sq, qd, g['ref_q'], g['ref_v'], g['eso'][2], out), g['impedance'](out, y, g['fr'], g['a'])
