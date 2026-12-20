"""A handover run's log as its row: its landings' medians, the hip's passes, the worst it reached.

    row = handover_row.summed(log, seen, row, trace, from_s, to_s)      # `handover.ran`'s log, a column a quantity

`A` is the log as arrays, `at` the landings [(sample, the sole that lands)], `dt` the log's step, s.
"""
import math

import numpy as np

from tools.sim.handovers import LANDED, planned

#: A stance before a landing, s, the moment just before one and the time on from one.
STANCE_S, JUST_S, ON_S = 0.45, 0.05, 0.15
#: A pass is counted where the hip asks past this, N m; the percentile the worst of a walk is told by.
HIP_NM, WORST = 108.0, 99
#: A sole rolls on its heel past this, deg; a landing's early third, and its middle ends, s.
HEELED_DEG, MIDDLE_S = 0.03, 0.3
#: The trace round a landing: from eight of these before to three after, s.
TRACE_S = 0.03
#: The trace's columns: `o` the sole that lets go, `b` the one that lands.
TRACED = ('t ld_o ld_b qp_o qp_b st_o off_o knee_o knee_b tilt_o tipped_o hip acc pre_o tauk_o taua_o tauh_o tauh_b sole_o_up '
          'sacc_up sacc_along along_o heeled_o hip_o hip_b dip_o dip_b zmp_o zmp_b acc_along vx drive cruise push leaf_o hat_o '
          'feed_o drive_o ratek_o rel_o')


def _worst(values, digits):
    """The WORST percentile of `values`, rounded."""
    return round(float(np.percentile(values, WORST)), digits)


def _median(values, digits):
    return round(float(np.median(values)), digits)


def _spaced(times):
    """The median time between `times`, None of two or fewer."""
    return _median(np.diff(times), 3) if len(times) > 2 else None


def _landed(A, back, b10, b5, fwd):
    """(the landings' events, a dict each, `at`): a sole's load crossing LANDED, read `back`, `b10` and `b5` samples
    before and `fwd` after."""
    events, at = [], []
    for b in (0, 1):
        o = 1 - b
        for i in range(b10 + 1, len(A['t'])):
            if A['ld'][i - 1, b] < LANDED <= A['ld'][i, b]:
                lo, hi = max(0, i - back), min(len(A['t']), i + fwd)
                at.append((i, b))
                events.append(dict(
                    hip_mid=A['hip'][lo:i].max(), hip_10=A['hip'][i - b10], hip_land=A['hip'][i], vcom_10=A['vcom'][i - b10], vcom_land=A['vcom'][i],
                    acc_10=A['acc'][i - b10], acc_5=A['acc'][i - b5], ld_10=A['ld'][i - b10, o], ld_5=A['ld'][i - b5, o], ld_land=A['ld'][i, o],
                    leg_mid=A['leg'][lo:i, o].max(), leg_10=A['leg'][i - b10, o], leg_land=A['leg'][i, o], knee_10=A['knee'][i - b10, o],
                    trail_knee=A['knee'][i, o], tauk_10=A['tau_k'][i - b10, o], tauk_5=A['tau_k'][i - b5, o], taua_5=A['tau_a'][i - b5, o],
                    tauh_5=A['tau_h'][i - b5, o], land_knee=A['knee'][i, b], knee_min=A['knee'][i:hi, b].min(), land_vs=A['vs'][i, b],
                    ahead=A['along'][i, b], behind=A['along'][i, o], trail_tilt=A['tilt'][i, o], trail_heeled=A['heeled'][i, o],
                    peak_ld=A['ld'][i:hi, b].max()))
    return events, at


def _since(A, lands, i):
    """How long after the last landing sample `i` lies, s, -1 before the first."""
    return min([A['t'][i] - t for t in lands if t <= A['t'][i]] or [-1.0])


def _hip_passes(A, lands):
    """{what the leg did, the way its hip asked, when in the stride: passes} where the hip asks past HIP_NM."""
    passes = {}
    for i, b in zip(*np.nonzero(A['tau_h'] > HIP_NM)):
        since = _since(A, lands, i)
        kind = '%s %s %s' % ('swing' if A['st'][i, b] < 0.5 else ('heel' if A['heeled'][i, b] > HEELED_DEG else 'flat'),
                             '+' if A['tau_hs'][i, b] > 0 else '-', 'early' if since < 0.1 else ('mid' if since < MIDDLE_S else 'late'))
        passes[kind] = passes.get(kind, 0) + 1
    return passes


def _swung(A, at):
    """The body's turns: how far each swings, peak to peak, and when each was most, deg."""
    out = {}
    for name, column in (('pelvis_pitch_pp', 0), ('head_pitch_pp', 2), ('pelvis_roll_pp', 3)):
        turn = A['pitch'][:, column]
        out[name] = round(float(np.percentile(turn, WORST) - np.percentile(turn, 1)), 1)
    for name, turn in (('pitch_max_at', A['pitch'][:, 0]), ('head_max_at', A['pitch'][:, 2])):
        i = int(np.argmax(np.abs(turn)))
        out[name] = [round(float(A['t'][i]), 2), round(float(turn[i]), 1)]
    i = int(np.argmax(A['tilt_g']))
    out['tilt_g_max_at'] = [round(float(A['t'][i]), 2), round(float(A['tilt_g'][i]), 1)]
    out['land_tilt_max'] = round(float(max(abs(A['pitch'][i, 0]) for i, _b in at)), 1) if at else None
    return out


def _wound(A):
    """The ankles' leaves and their boards' wound-ahead asks."""
    leaf, ahead = np.abs(A['leaf']), np.abs(A['ahead'])
    return {'leaf_deg_p99': _worst(leaf, 1), 'ahead_p99': _worst(ahead[:, :2], 4), 'motor_p99': _worst(ahead[:, 2:4], 1),
            'drive_p99': _worst(ahead[:, 4:6], 1), 'ankle_kp': round(float(A['ahead'][-1, 6]), 1), 'pd_err_p99': _worst(ahead[:, 7], 4),
            'feed_p99': _worst(ahead[:, 8], 1),
            'leaf_J_p99': round(float(0.5 * A['leaf_k'].max() * np.radians(np.percentile(leaf, WORST)) ** 2), 1)}


def _released(A, offs, lands):
    """A sole's release `offs` [(sample, sole)]: its toe's tilt, the double support before it, how far it had begun."""
    if not offs or not lands:
        return {}
    last = len(A['t']) - 1
    return {'toe_tilt': _median([A['tilt'][i, b] for i, b in offs], 1),
            'double_s': _median([_since(A, lands, i) for i, _b in offs], 3),
            'begun': _median([max(A['begun'][min(i + 3, last), b], A['begun'][i, b]) for i, b in offs], 3)}


def _trace(A, i, b, dt):
    """The lines of the passes round sample `i`, where sole `b` lands: TRACED's columns."""
    o, span, out = 1 - b, int(round(TRACE_S / dt)), [TRACED]
    for j in range(max(0, i - 8 * span), min(len(A['t']), i + 3 * span + 1), max(1, int(round(0.01 / dt)))):
        out.append(' '.join('%.3g' % x for x in (
            A['t'][j] - A['t'][i], A['ld'][j, o], A['ld'][j, b], A['qp'][j, o], A['qp'][j, b], A['st'][j, o], A['off'][j, o],
            A['knee'][j, o], A['knee'][j, b], A['tilt'][j, o], A['sw'][j, 3 + o], A['hip'][j], A['acc'][j], A['pre'][j, o],
            A['tau_k'][j, o], A['tau_a'][j, o], A['tau_hs'][j, o], A['tau_hs'][j, b], A['vs'][j, o], A['sw'][j, o], A['sw'][j, 5 + o], A['along'][j, o],
            A['heeled'][j, o], A['hips'][j, o], A['hips'][j, b], A['dip'][j, o], A['dip'][j, b], A['zmp'][j, o], A['zmp'][j, b], A['zmp'][j, 2], A['vx'][j],
            A['drive'][j, 0], A['drive'][j, 2], A['drive'][j, 3],
            A['leaf'][j, o], A['loop'][j, 5 * o], A['loop'][j, 5 * o + 1], A['loop'][j, 5 * o + 2], A['loop'][j, 5 * o + 3], A['loop'][j, 5 * o + 4])))
    return out


def _crossed(column, level=0.5):
    """[(sample, sole)] where a sole's share in `column` comes down through `level`, the left sole's first."""
    return [(i, b) for b in (0, 1) for i in range(1, len(column)) if column[i - 1, b] > level >= column[i, b]]


def _told_round(A, at, back, at_s, right):
    """The landings a trace may be told round: those whose sole was off the floor through half a STANCE_S before (no
    bounce, no flight); or the second `at_s` alone, its sole `o` the left one, or the `right`."""
    if at_s is not None:
        return [(min(int(np.searchsorted(A['t'], at_s)), len(A['t']) - 1), 1 - int(right))]
    return [(i, b) for i, b in at if (A['ld'][max(0, i - back // 2):i, b] < LANDED).all()]


def summed(log, seen, row, trace, from_s, to_s, at_s=None, *, right=False):
    """`row` with what `log` tells: the landings' medians, the hip's passes and, `trace`, the passes round one landing."""
    A = {k: np.array(v) for k, v in log.items()}
    pos = seen['pos']
    if from_s in pos and to_s in pos:
        row['v'] = round(math.hypot(pos[to_s][0] - pos[from_s][0], pos[to_s][1] - pos[from_s][1]) / (to_s - from_s), 3)
    dt = float(np.median(np.diff(A['t'])))
    back, b10, b5, fwd = (int(round(s / dt)) for s in (STANCE_S, 0.10, JUST_S, ON_S))
    events, at = _landed(A, back, b10, b5, fwd)
    row.update(events=len(events), hip_passes=int((A['tau_h'] > HIP_NM).sum()), hip_p99=_worst(A['tau_h'], 1),
               ank_p99=_worst(np.abs(A['tau_a']), 1), knee_p99=_worst(np.abs(A['tau_k']), 1))
    if events:
        row.update({k: _median([e[k] for e in events], 3) for k in events[0]})
    row['clamp'] = seen['clamp']
    row.update(planned(A, at, dt, fwd, b10, LANDED))
    lands = sorted(A['t'][i] for i, _b in at)
    row['passes'] = _hip_passes(A, lands)
    row.update(_swung(A, at))
    offs = _crossed(A['st'])
    if offs:
        row.update(rel_knee=_median([A['knee'][i, b] for i, b in offs], 1), rel_ld=_median([A['ld'][i, b] for i, b in offs], 2))
    row.update(_wound(A))
    row.update(_released(A, offs, lands))
    row['lead_p99'] = _worst(np.abs(A['lead']), 3)
    row['period'] = _spaced(lands)
    starts = sorted(A['t'][i] for i, _b in _crossed(-A['off'], -0.5))
    row['rhythm_s'] = _spaced(starts)
    clean = _told_round(A, at, back, at_s, right) if trace else []
    if clean:
        row['trace'] = _trace(A, *clean[min(6, len(clean) - 1)], dt)
    return row
