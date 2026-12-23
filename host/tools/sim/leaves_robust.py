"""Control-theoretic robustness and margin probes (`leaves.py --robust`) across R1..R5 contracts."""
import math
import os

HOST = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

#: Robustness probe tasks (`--robust`): R1 Bode, R2 Lyapunov tube, R4/R5 continuous contract margins.
ROBUST_TASKS = ('r1_bode', 'r2_wob_0', 'r2_wob_p', 'r2_wob_n', 'r5_walk', 'r5_101', 'r5_walk_leap',
                'r5_run_leap', 'r5_lodge', 'r5_doorway')
#: The Bode's band, Hz; the share of its stiffness a leaf is off by; the inertias past an ankle's spring, kg m^2.
FROM_HZ, TO_HZ, OFF_X, PAST_KG_M2 = 0.2, 160.0, (0.80, 1.00, 1.20), (0.04, 1.5)
#: A drive is at its limit past this share of it; the pelvis's turn is kept once in this, ms.
SATURATED, KEPT_MS = 0.95, 50
#: The spec's examples 101-103 played to here, s; a leap's play measured to here, s.
EXAMPLES_S, LEAP_TO_S = 5.8, 14.0
#: The margins' zeros: the pelvis's bob, m, least and most; a leap with its every stumble allowed; the pelvis in from the
#: seat's front, m; none read.
BOB_LEAST, BOB_MOST, LEAP_ROOM, SEAT_IN_M, UNREAD = 0.020, 0.070, 0.15, 0.180, -9.0
#: What a unit of the seat's margin is, m.
SEAT_M = 0.050


def _bode_r1():
    """R1 frequency-domain sensitivity and resonance worst-case over +-20 percent leaf stiffness uncertainty."""
    import numpy as np
    from machine.body import gearbox
    from machine.body.figure import JOINTS
    from machine.process import sprung
    bx, g = gearbox.Boxes(np), sprung.laid(sprung.STACK_EVERY)
    wo, dnames = float(g['wo']), [JOINTS[int(j)] for j in g['joints']]
    sea_arr = g['drives'][1]['sea']
    freqs = np.geomspace(FROM_HZ, TO_HZ, 320)
    s = 1j * 2.0 * np.pi * freqs
    i_3hz = int(np.argmin(np.abs(freqs - 3.0)))
    out = {}
    for jn in ('left_ankle', 'left_ankle_roll'):
        ji, di = JOINTS.index(jn), dnames.index(jn)
        if not bx.sprung[ji]:
            out[jn] = {'sprung': False, 's_inf': 1.0, 'g_stance_inf': 1.0, 'g_3hz_min': 1.0, 'pm_min_deg': 90.0}
            continue
        k0, c0, jm = float(bx.k[ji]), float(bx.c[ji]), float(bx.j[ji])
        trk, obs0 = float(bx.track[ji]), float(bx.observe[ji])
        wc0, jeff = (float(sea_arr[0, di]) if sea_arr.ndim == 2 else 0.0), float(g['jeff'][di])
        s_inf, g_inf, g3_min, pm_min = 0.0, 0.0, math.inf, 180.0
        for scale in OFF_X:
            k = k0 * scale
            c = c0 * math.sqrt(scale)
            obs = obs0 * math.sqrt(scale)
            c_cl = 2.0 * math.sqrt(k * (1.0 + trk) * jm) - (1.0 + trk) * c
            c_eng = max(trk * c, c_cl) if trk > 0.0 else 0.0
            z_spr = k + c * s
            h_obs = obs / (s + obs)
            a_ff = 1.0 + trk + (c_eng / k) * (s / (1.0 + gearbox.RATE_S * s))
            g_st = z_spr * a_ff / (jm * s * s + c_eng * s + z_spr * (1.0 + trk * h_obs))
            g_inf = max(g_inf, float(np.abs(g_st).max()))
            d_ref_tf = (wc0 * wc0 / ((s + wc0) ** 2)) / k0 if wc0 > 0.0 else 0.0
            for j_l in PAST_KG_M2:
                d_2m = jm * s * s * (1.0 / z_spr + 1.0 / (j_l * s * s)) + 1.0 + trk * h_obs + c_eng * s / z_spr
                p_pass = a_ff / d_2m
                q_obs = p_pass * (1.0 / z_spr + 1.0 / (j_l * s * s)) - d_ref_tf
                l_eso = jeff * (wo ** 3 / (s + wo) ** 3) * (s * s) * q_obs
                s_inf = max(s_inf, float(np.abs(1.0 / (1.0 + l_eso)).max()))
                if j_l > 1.0:
                    g3_min = min(g3_min, float(np.abs((p_pass / (1.0 + l_eso))[i_3hz])))
                cross = np.where(np.diff(np.sign(np.abs(l_eso) - 1.0)) != 0)[0]
                for idx in cross:
                    pm_min = min(pm_min, 180.0 + math.degrees(float(np.angle(l_eso[idx]))))
        out[jn] = {'sprung': True, 's_inf': round(s_inf, 3), 'g_stance_inf': round(g_inf, 3),
                   'g_3hz_min': round(g3_min, 3), 'pm_min_deg': round(pm_min, 1)}
    return out


def _probe_tube(task):
    """R2: the walk's leap laid straight or turned either way: its pelvis's turn, its surety's least, how long its ankles'
    rolls sat at their limit."""
    from machine.body.figure import JOINTS
    from tools.sim import WOBBLE_RAD, scenarios
    wob = {'r2_wob_0': 0.0, 'r2_wob_p': WOBBLE_RAD, 'r2_wob_n': -WOBBLE_RAD}[task]
    q_trace, sr_min, sat_n, tot_n, peak_sat = [], 1.0, 0, 0, 0.0
    iar, rar = JOINTS.index('left_ankle_roll'), JOINTS.index('right_ankle_roll')

    def laid(s):
        nonlocal sr_min, sat_n, tot_n, peak_sat
        g = s['g']
        w = g['world']
        sr_min = min(sr_min, float(g['surety']))
        bx = getattr(w, 'boxes', None)
        if bx is not None:
            tot_n += 1
            lim = max(float(w.limit[iar]), 1.0)
            ratio = max(abs(float(bx.drive[iar])), abs(float(bx.drive[rar]))) / lim
            peak_sat = max(peak_sat, ratio)
            sat_n += int(ratio >= SATURATED)
        if int(round(float(g['t']) * 1000)) % KEPT_MS == 0:
            q_trace.append([round(float(g['t']), 3)] + [float(x) for x in w.data.qpos[3:7]])

    res = scenarios.ran('play_walk_leap', wobble=wob, laid=laid)
    return {'wob': wob, 'fell': res['fell_at'], 'sr_min': round(sr_min, 4),
            'sat_pct': round(100.0 * sat_n / max(tot_n, 1), 3), 'peak_sat': round(peak_sat, 3),
            'q_trace': q_trace}


def _probe_examples():
    """R5: the spec's examples 101-103: the pelvis's bob and the tilt against their bounds."""
    from machine.body import mechatronics
    from tools.sim import ortho as sim_ortho
    with open(mechatronics.EXAMPLES, encoding='utf-8') as f:
        text = f.read()
    plan = sim_ortho.planned(['#101@1', '#102@3', '#103@6'], text)
    went = sim_ortho.went(plan, to=EXAMPLES_S)
    looked = sim_ortho.looked(plan, EXAMPLES_S)
    bob = float(looked.get('band', {}).get('pelvis bob', 0.0))
    tilt = float(went['tilt'])
    return {'bob': round(bob, 5), 'tilt': tilt, 'stood': went['stood'],
            'margins': {'101_bob': round(min(bob - BOB_LEAST, BOB_MOST - bob) / 0.010, 4),
                        '101_tilt': round((8.0 - tilt) / 2.0, 4) if went['stood'] else -2.0}}


def _probe_play(play_name):
    """R5: a leap's play from each of the ensemble's starts: how many stood, how many stumbled."""
    from tools.sim import player
    from tools.sim.handover import parsed, ran
    from tools.sim.handovers import ENSEMBLE
    rows = [ran(parsed('drive=%g,ax=%g' % da), play=player.PLAYS[play_name], window=(1.0, LEAP_TO_S))
            for da in zip(*ENSEMBLE)]
    stood = sum(bool(r.get('stood')) for r in rows)
    stumbles = sorted(t for r in rows for t in (r.get('stumbles') or ()))
    cap = 2 if play_name == 'walk_leap' else 0
    margin = -1.0 if stood < len(rows) else (cap - len(stumbles)) / 2.0 + LEAP_ROOM
    return {'stood': stood, 'n': len(rows), 'stumbles': len(stumbles), 'margins': {play_name: round(margin, 4)}}


def _probe_seat(probe_one):
    """R5: the lodge's chair: the pelvis in from the seat's front."""
    r = probe_one('lodge')
    ok = bool(r['judge']['ok'])
    dep = float(r['seat']['pel_front_min_m'])
    return {'ok': ok, 'dep': dep, 'reasons': r['judge']['reasons'][:2],
            'margins': {'lodge': round((dep - SEAT_IN_M) / SEAT_M, 4) if ok else -1.0}}


def _probe_doorway():
    """R5: the doorway's arm yields and the robot walks on, as its suite holds it."""
    from gynoid_kit import Report
    import test_errands
    rep = Report()
    test_errands.test_doorway_arm_yields_and_the_robot_walks_on(rep)
    ok = rep.failed == 0 and rep.passed == 2
    return {'ok': ok, 'passed': rep.passed, 'failed': rep.failed, 'margins': {'doorway': 0.25 if ok else -1.0}}


def _probe_walk(probe_one):
    """R5: the gym's walk: its pelvis's roll, its soles' bounces."""
    r = probe_one('walk')
    roll = float(r['band'].get('pelvis roll', 0.0))
    bnc = int(r['bounces'])
    return {'roll': roll, 'bnc': bnc,
            'chat': r['ankles']['left_ankle']['chat'] + r['ankles']['right_ankle']['chat'],
            'qar_pp': r['ankles']['left_ankle_roll']['q_pp'],
            'margins': {'walk_roll': round((roll - 4.0) / 1.0, 4), 'walk_bnc': round((10 - bnc) / 10.0, 4)}}


def probe_robust_task(task, probe_one):
    """Execute one atomic `--robust` worker task read-only and return a JSON-serializable dict."""
    from machine.body import mechatronics
    probes = {'r1_bode': lambda: {'bode': _bode_r1()}, 'r5_walk': lambda: _probe_walk(probe_one), 'r5_101': _probe_examples,
              'r5_walk_leap': lambda: _probe_play('walk_leap'), 'r5_run_leap': lambda: _probe_play('run_leap'),
              'r5_lodge': lambda: _probe_seat(probe_one), 'r5_doorway': _probe_doorway}
    if task.startswith('r2_wob_'):
        probes[task] = lambda: _probe_tube(task)
    if task not in probes:
        raise ValueError('unknown robust task %r' % (task,))
    return {'robot': mechatronics.ROBOT, 'task': task, **probes[task]()}


def summarize_robust(robot_label, parts):
    """Aggregate R1..R5 worker outputs for `robot_label` into a unified robustness report."""
    import numpy as np
    from machine import blas
    by_task = {p['task']: p for p in parts}
    bode = by_task['r1_bode']['bode']
    w0, wp, wn = by_task['r2_wob_0'], by_task['r2_wob_p'], by_task['r2_wob_n']
    base_q = {r[0]: np.array(r[1:]) for r in w0['q_trace']}
    lyap = 0.0
    for w in (wp, wn):
        for row in w['q_trace']:
            if row[0] in base_q:
                lyap = max(lyap, float(blas.norm(np.array(row[1:]) - base_q[row[0]])) / 1e-4)
    srs = [w0['sr_min'], wp['sr_min'], wn['sr_min']]
    fells = sum(w['fell'] is not None for w in (w0, wp, wn))
    sat_pct = max(w0['sat_pct'], wp['sat_pct'], wn['sat_pct'])
    peak_sat = max(w0['peak_sat'], wp['peak_sat'], wn['peak_sat'])
    margins: dict[str, float] = {}
    for p in parts:
        margins.update(p.get('margins', {}))
    mu_min = round(min(margins.values()), 4) if margins else UNREAD
    worst_k = min(margins.items(), key=lambda kv: kv[1])[0] if margins else 'none'
    return {
        'robot': robot_label, 'mu_min': mu_min, 'worst_contract': worst_k, 'margins': margins,
        'r1_bode': bode,
        'r2_lyapunov': {'gain_max': round(lyap, 1), 'sr_min': round(min(srs), 3),
                        'sr_spread': round(max(srs) - min(srs), 3), 'fells': fells},
        'r4_chatter': {'sat_pct': sat_pct, 'peak_sat': peak_sat,
                       'walk_chat': by_task['r5_walk']['chat'], 'walk_qar_pp': by_task['r5_walk']['qar_pp']},
        'raw': {k: {mk: mv for mk, mv in v.items() if mk != 'q_trace'} for k, v in by_task.items()},
    }


def format_robust(rep):
    """Format unified R1..R5 robustness report as compact human-readable lines."""
    b_a, b_ar = rep['r1_bode']['left_ankle'], rep['r1_bode']['left_ankle_roll']
    r2, r4 = rep['r2_lyapunov'], rep['r4_chatter']
    m_str = ' '.join('%s=%+.3f' % (k, v) for k, v in sorted(rep['margins'].items()))
    return '\n'.join((
        'ROBUST %-28s | mu_min=%+.4f (%s) | R2: lyap=%6.1fx sr_min=%.3f d_sr=%.3f fells=%d' % (
            rep['robot'], rep['mu_min'], rep['worst_contract'],
            r2['gain_max'], r2['sr_min'], r2['sr_spread'], r2['fells']),
        '  R1 Bode (+-20%% k) : ankle ||S||=%.2f ||G_st||=%.2f |G_3Hz|=%.3f | roll ||S||=%.2f ||G_st||=%.2f PM=%.1fdeg' % (
            b_a['s_inf'], b_a['g_stance_inf'], b_a['g_3hz_min'],
            b_ar['s_inf'], b_ar['g_stance_inf'], b_ar['pm_min_deg']),
        '  R4 Actuator       : roll peak_sat=%.2f sat_pct=%.2f%% q_ar_pp=%.2fdeg pitch_chat=%d' % (
            r4['peak_sat'], r4['sat_pct'], r4['walk_qar_pp'], r4['walk_chat']),
        '  R5 Margins        : ' + m_str,
    ))
