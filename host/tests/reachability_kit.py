"""Equinus ankle reachability and forefoot-first seat step-down invariant checks."""
import math

#: Warm-up pass count, lodge/scene seat-approach budgets s, hold duration s, and rise budgets s for step-down checks.
WARM_STEPS, MAX_SIT_S, SCENE_SIT_S, SHORT_HOLD_S, RISE_WAIT_S, RISE_MIN_S = 500, 40.0, 12.0, 2.0, 12.0, 1.0
#: Standing soles share floor, chair tilt ceiling deg, forefoot contact threshold N, `:vault` index, and yaw wobble rad.
RISE_SOLES_MIN, RISE_TILT_MAX_DEG, STEP_TOUCH_N, VAULT_PHASE, WOBBLE_RAD = 0.85, 8.0, 25.0, 2, 2e-4
#: Equinus unit probe parameters: tilt rate rad/s, manifold shares, half-window factor, weight N, and sole spacing m.
TILT_RATE_RAD_S, PLANTAR_SHARE, ISCHIAL_SHARE, HALF_WINDOW, WEIGHT_N, SOLE_X_M = 0.4, 0.15, 0.85, 0.5, 300.0, 0.2
#: Equinus reach ratios probed across the reachability window (`RHO` = 0.86..0.98) and seated rest.
RHO_EQUINUS, RHO_FULL, RHO_SEATED = (0.92, 0.98), (0.98, 0.98), (0.75, 0.70)
#: Kernel equinus plantarflexion slew ceiling rad and Achilles series-elastic quality factor (`modulate-kinematic-reachability`).
WANT_SLEW_RAD, WANT_ACHILLES_Q = 0.58, 1.65


def test_equinus_ankle_slews_on_achilles_elastic(report):
    """Over the upright equinus reach window (`somatic.RHO`), `somatic.equinus_ankle` drives standing soles onto the
    ball toward `SLEW_HI` (0.58 rad) with Achilles quality factor `ACHILLES_Q` (1.65) and shifts non-hanging open-chain
    ankles in plantarflexion, leaving supine, hanging, and unborne poses untouched."""
    import numpy as np
    from machine.law import modal, somatic, stride
    from machine.stack import rounds, wbc
    from machine.texts import ortho
    fr, y = np.zeros(modal.FRAME), np.zeros(modal.SENSED)
    fr[modal.ROT], fr[modal.WEIGHT] = np.eye(3).ravel(), WEIGHT_N
    y[modal.TILT_RATE] = np.array([TILT_RATE_RAD_S, TILT_RATE_RAD_S])
    g = {'fr': fr, 'y': y}
    told = np.zeros(len(ortho.MANIFOLDS))
    told[0], told[1] = PLANTAR_SHARE, ISCHIAL_SHARE

    def probe(rho, stance, hang=(0.0, 0.0), dorsal=0.0):
        t = told.copy()
        t[somatic.DORSAL] = dorsal
        hips = [np.array([0.0, rho[0] * somatic.LEG_M, 0.0]), np.array([SOLE_X_M, rho[1] * somatic.LEG_M, 0.0])]
        soles = [{'sole': np.zeros(3)}, {'sole': np.array([SOLE_X_M, 0.0, 0.0])}]
        ask = {'stance': stance, 'strides': 0.0, 'settle': np.zeros((2, 6)),
               'posture': np.zeros(len(rounds.DRIVEN)), 'hang': hang}
        somatic.equinus_ankle(g, {'hips': hips, 'feet': soles}, t, ask)
        return ask

    st = probe(RHO_EQUINUS, (True, True))
    damp = (wbc.CONTACT_K - somatic.OMEGA_A / somatic.ACHILLES_Q) * TILT_RATE_RAD_S
    want0 = stride.FLAT_K * (ISCHIAL_SHARE * HALF_WINDOW * somatic.SLEW_HI) + damp
    want1 = stride.FLAT_K * (ISCHIAL_SHARE * somatic.SLEW_HI) + damp
    op = probe(RHO_EQUINUS, (False, False), hang=(0.0, 0.0))
    hung = probe(RHO_EQUINUS, (False, False), hang=(1.0, 1.0))
    supine = probe(RHO_FULL, (True, True), dorsal=ISCHIAL_SHARE)
    low = probe(RHO_SEATED, (True, True))
    got0, got1 = float(st['settle'][0, stride.LEFT]), float(st['settle'][1, stride.LEFT])
    report.check('standing equinus slew (0.58 rad) and Achilles Q (1.65) act upright, open-chain plantarflexes, supine/hung stay 0',
                 abs(somatic.SLEW_HI - WANT_SLEW_RAD) < 1e-9 and abs(somatic.ACHILLES_Q - WANT_ACHILLES_Q) < 1e-9
                 and abs(got0 - want0) < 1e-9 and abs(got1 - want1) < 1e-9
                 and abs(float(op['posture'][somatic.ANKLES[1]]) - ISCHIAL_SHARE * somatic.SLEW_HI) < 1e-9
                 and float(np.abs(hung['posture']).max()) == 0.0
                 and float(np.abs(supine['settle']).max()) == 0.0
                 and float(np.abs(low['settle']).max()) == 0.0,
                 'settle=(%.2f, %.2f) want=(%.2f, %.2f) open=%.3f' % (
                     got0, got1, want0, want1, float(op['posture'][somatic.ANKLES[1]])))


def _record_touchdown(out, y_in, dt):
    """Record first forefoot, metatarsal ball, and heel touchdown times plus heel load at ball contact."""
    from machine.senses import edge
    cells, press = y_in[edge.CELLS], y_in[edge.PRESS]
    balls_n, heels_n = float(cells[1] + cells[3]), float(cells[0] + cells[2])
    fore_n = float(press[1] + press[3]) + balls_n
    if out['t_fore'] is None and fore_n >= STEP_TOUCH_N:
        out['t_fore'] = dt
    if out['t_ball'] is None and balls_n >= STEP_TOUCH_N:
        out['t_ball'], out['heel_at_ball'] = dt, heels_n
    if out['t_heel'] is None and heels_n >= STEP_TOUCH_N:
        out['t_heel'] = dt


def _measure_step_down(s, g, d, gid, wt, t_hold):
    """Run `rise_chair` from seated hold and record forefoot, metatarsal ball, heel times and chair tilt."""
    from machine.moves import sensed as py_sensed
    from machine.process import sprung, worker
    out = {'fell': s['fallen_at'], 'stood': False, 't_fore': None, 't_ball': None, 't_heel': None,
           'heel_at_ball': None, 'max_tilt': 0.0}
    if s['fallen_at'] is not None or t_hold is None:
        return out
    worker.apply(s, {'say': 'rise_chair'})
    t_r0, t_vault = g['t'], None
    while g['t'] < t_r0 + RISE_WAIT_S and s['fallen_at'] is None and s['epoch'] == 0:
        worker.stepped(s)
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(d.geom_xmat[gid].reshape(3, 3)[1, 1])))))
        out['max_tilt'] = max(out['max_tilt'], tilt)
        p = g.get('played')
        ph = int(p['state'][py_sensed.PHASE]) if p is not None and 'state' in p else -1
        if t_vault is None and ph >= VAULT_PHASE:
            t_vault = g['t']
        if t_vault is not None:
            _record_touchdown(out, g['sense'], g['t'] - t_vault)
        stands = sprung.doing(g) in ('stand', 'rest') and g.get('played') is None
        out['stood'] = out['stood'] or stands
        if stands and g['t'] >= t_r0 + RISE_MIN_S and sum(g['loads']) / wt >= RISE_SOLES_MIN:
            break
    out['fell'] = s['fallen_at']
    return out


def _step_down(room_on, scene, geom, at, wobble=0.0):
    """Sit on an over-knee chair (`scene`) at yaw perturbation `wobble` rad and step down: return touchdown metrics."""
    from machine.law import modal
    from machine.process import sprung, worker
    from machine.world import physics
    prev = (physics.ROOM, physics.SIGHT)
    physics.ROOM, physics.SIGHT = float(room_on), 0.0
    try:
        s = worker.session()
        if not room_on:
            worker.apply(s, {'scenario': scene})
        g = s['g']
        w = g['world']
        m, d = w.model, w.data
        if wobble:
            q = d.qpos[3:7].copy()
            cw, sw = math.cos(wobble / 2.0), math.sin(wobble / 2.0)
            d.qpos[3:7] = (q[0] * cw - q[2] * sw, q[1] * cw + q[3] * sw, q[2] * cw + q[0] * sw, q[3] * cw - q[1] * sw)
            w._mj.mj_forward(m, d)
        gid = m.geom(geom).id
        for _ in range(WARM_STEPS):
            worker.stepped(s)
        wt = float(g['fr'][modal.WEIGHT])
        worker.apply(s, {'say': 'sit_chair', **({'at': at} if at else {})})
        t_hold, limit = None, MAX_SIT_S if room_on else SCENE_SIT_S
        while g['t'] < limit and s['fallen_at'] is None and s['epoch'] == 0:
            worker.stepped(s)
            if t_hold is None and sprung.doing(g) == 'seated' and g.get('played') is None:
                t_hold = g['t']
            if t_hold is not None and g['t'] > t_hold + SHORT_HOLD_S:
                break
        return _measure_step_down(s, g, d, gid, wt, t_hold)
    finally:
        physics.ROOM, physics.SIGHT = prev


def test_step_down_over_knees_catches_on_forefoot_first(report):
    """Stepping down off seats over the robot's knees (0.45 m fixed chair across wobbles and 0.47 m loose 5 kg lodge
    chair), the robot's forefoot catches first before the heels load and the robot stands cleanly without tipping."""
    from machine.world import room
    cases = (
        ('0.45 m chair_behind', False, 'chair_behind', 'chair_seat', None, 0.0),
        ('0.45 m chair_behind +2e-4', False, 'chair_behind', 'chair_seat', None, WOBBLE_RAD),
        ('0.45 m chair_behind -2e-4', False, 'chair_behind', 'chair_seat', None, -WOBBLE_RAD),
        ('0.47 m lodge chair', True, 'lodge', 'seat', room.CHAIR_AT, 0.0),
    )
    for label, room_on, scene, geom, at, wobble in cases:
        got = _step_down(room_on, scene, geom, at, wobble)
        ok = (got['fell'] is None and got['stood'] and got['max_tilt'] < RISE_TILT_MAX_DEG
              and got['t_fore'] is not None and got['t_ball'] is not None and got['t_heel'] is not None
              and got['t_fore'] <= got['t_ball'] < got['t_heel'] and got['heel_at_ball'] == 0.0)
        report.check('step down off %s catches on forefoot before heel and stands' % label, ok,
                     'fore=%s ball=%s heel=%s heel@ball=%s tilt=%.2f deg fell=%s stood=%s' % (
                         got['t_fore'], got['t_ball'], got['t_heel'], got['heel_at_ball'],
                         got['max_tilt'], got['fell'], got['stood']))
