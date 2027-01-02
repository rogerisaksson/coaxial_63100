"""The phase-margin probe: its lock-in on a known loop, its monitor on the loop (test_shield)."""
#: How many turns the walking hip is heard for: one lies 6 deg off the next, sd, their mean 2.
HEARD = 10
#: How many walks a monitor is judged on.
WALKS = 100


def test_the_lock_in_reads_a_known_loop(report):
    """The insert's phase-margin probe (`machine.law.margin`) on a known loop at 1 kHz - a drive's PD on
    an inertia, its torque three passes late, the probe's sine in its torque, each frequency in its
    turn: its gain and phase at each as the loop's own L(e^jwT); the text's rollback where a margin falls short, to
    its floors, none where all hold."""
    import cmath
    import math
    from machine.law import margin
    inertia, kp, kd, dt, late = 0.02, 40.0, 0.8, 1e-3, 3
    probe, x, v, t, past = margin.laid(), 0.0, 0.0, 0.0, [0.0] * late
    while t < 4 * margin.DWELL_S + 0.01:
        d = margin.injected(probe, t, 0.2)
        c = past.pop(0)
        u = c + d
        v += u / inertia * dt
        x += v * dt
        past.append(-(kp * x + kd * v))
        margin.step(probe, u, c, t, dt)
        t += dt
    got = margin.read(probe)

    def own(f):
        z = cmath.exp(1j * 2.0 * math.pi * f * dt)
        plant = dt * dt * z / (inertia * (z - 1.0) ** 2)
        return (kp + kd * (z - 1.0) / (dt * z)) * plant * z ** (1 - late)
    off = [(abs(r['gain_db'] - 20.0 * math.log10(abs(own(r['hz'])))),
            abs((r['phase_deg'] - math.degrees(cmath.phase(own(r['hz']))) + 180.0) % 360.0 - 180.0)) for r in got]
    short = [{'gain_db': 0.0, 'margin_deg': 19.0}, {'gain_db': -10.0, 'margin_deg': 5.0}]
    dead = margin.read({'taken': [(0.0j, -1.0 + 0.0j)] * len(margin.HZ)})
    report.check('at %s Hz its gain within %.2f dB and phase within %.2f deg of the loop\'s own; a 19 deg margin at '
                 'crossover rolls K_d and gamma to 0.5, 5 deg or a dead probe to their floors, held margins none'
                 % ('/'.join('%g' % f for f in margin.HZ), max(o[0] for o in off), max(o[1] for o in off)),
                 max(o[0] for o in off) < 0.25 and max(o[1] for o in off) < 2.5
                 and margin.derated(short) == (0.5, 0.5)
                 and margin.derated([{'gain_db': 0.0, 'margin_deg': 5.0}]) == (margin.KD_FLOOR, margin.GAMMA_FLOOR)
                 and margin.derated(dead) == (margin.KD_FLOOR, margin.GAMMA_FLOOR)
                 and margin.derated([{'gain_db': 0.0, 'margin_deg': 60.0}, {'gain_db': -10.0, 'margin_deg': 1.0}]) == (1.0, 1.0),
                 str(got))


def test_a_walking_loop_is_told_by_its_sweeps(report):
    """A walk's sweeps lie 3 dB and 20 deg off each other: told by them together a loop with its margin is never rolled back, one
    10 deg from its border is, nearly every walk; told by one sweep, the sound one was in every seventh."""
    import random
    from machine import sown
    from machine.law import margin
    rng = random.Random(63100)

    def sweep(gain, short):
        at = lambda hz: {'hz': hz, 'gain_db': gain + sown.uniform(rng, -5.0, 5.0), 'phase_deg': short - 180.0 + sown.uniform(rng, -35.0, 35.0)}
        return [at(hz) for hz in margin.HZ]

    def rolled(gain, short):
        heard = [sweep(gain, short) for _ in range(margin.KEPT)]
        return any(margin.derated(margin.doubted(heard[:n])) != (1.0, 1.0) for n in range(margin.STRODE, margin.KEPT + 1))
    sound, near = (sum(rolled(*loop) for _ in range(WALKS)) for loop in ((-3.5, 46.0), (2.0, 10.0)))
    report.check('of %d walks a loop 46 deg off its border is rolled back in %d, one 10 deg off in %d' % (WALKS, sound, near),
                 sound <= 0.02 * WALKS and near >= 0.9 * WALKS, (sound, near))


def _check_dead_and_raising_rollback(report):
    """A silenced C probe channel never cancels `u` into a sound loop, and rolling back an under-margined boxed
    standing hip scales `wo`, `K_d`, and `gamma` so the next sweep reads a genuinely raised phase margin."""
    from machine.law import barrier, margin, supervisor
    from machine.process import sprung
    from machine.stack.wbc import POSTURE_KD
    g_dead = sprung.laid(sprung.STACK_EVERY)
    margin.monitor(g_dead, ('left_hip',))
    orig_probe = g_dead['_probe']
    import ctypes
    dummy = (ctypes.c_long(-1), ctypes.c_double(0.0))
    g_dead['_probe'] = dummy
    while g_dead['t'] < margin.SETTLE_S + margin.CYCLE_S + 0.01:
        orig_probe[0].value, orig_probe[1].value = -1, 0.0
        sprung.passed(g_dead)
    dead_got = g_dead['margin']['got']['left_hip']
    dead_ok = ((g_dead['margin']['kd'], g_dead['margin']['gamma']) == (margin.KD_FLOOR, margin.GAMMA_FLOOR)
               and all(abs(r['gain_db']) < 1e-9 and abs(r['margin_deg']) < 1e-9 for r in dead_got))
    report.check('a probe that fed nothing does not cancel motor torque u: reads 0 dB / 0 deg and rolls back to %.2f/%.2f'
                 % (g_dead['margin']['kd'], g_dead['margin']['gamma']), dead_ok, str(dead_got))
    g_hot = sprung.laid(sprung.STACK_EVERY)
    wo_hot = 250.0
    g_hot['wo'] = wo_hot
    margin.monitor(g_hot, ('left_hip',))
    while g_hot['t'] < margin.SETTLE_S + margin.CYCLE_S + 0.01:
        sprung.passed(g_hot)
    sweep1 = list(g_hot['margin']['got']['left_hip'])
    scale1 = (g_hot['margin']['kd'], g_hot['margin']['gamma'])
    while g_hot['t'] < margin.SETTLE_S + 2 * margin.CYCLE_S + 0.01:
        sprung.passed(g_hot)
    sweep2 = list(g_hot['margin']['got']['left_hip'])
    scale2 = (g_hot['margin']['kd'], g_hot['margin']['gamma'])
    raised = (scale1 == (margin.KD_FLOOR, margin.GAMMA_FLOOR) and scale2 == scale1
              and abs(g_hot['wo'] - wo_hot * scale1[0]) < 1e-12
              and abs(g_hot['solves'][0].args[0].posture_kd[1] - scale1[0] * POSTURE_KD[1]) < 1e-12
              and abs(g_hot['drives'][0].posture_kd - scale1[0] * supervisor.POSTURE_KD) < 1e-12
              and abs(g_hot['gamma'] - scale1[1] * barrier.GAMMA) < 1e-12
              and any(r['gain_db'] > margin.NEAR_DB and r['margin_deg'] < margin.MARGIN_DEG for r in sweep1)
              and all(r['gain_db'] < margin.NEAR_DB and r['margin_deg'] > margin.MARGIN_DEG for r in sweep2))
    report.check('under-margined boxed hip rolls back K_d/wo to %.2f and gamma to %.2f, raising 22 Hz margin %.1f -> %.1f deg'
                 % (scale2[0], scale2[1], sweep1[1]['margin_deg'], sweep2[1]['margin_deg']),
                 raised, 'sweep1=%s sweep2=%s' % (sweep1, sweep2))


def test_the_monitor_on_the_loop_reads_standing_and_walking(report):
    """The discrete phase-margin monitor on the robot's loop (`machine.law.margin`, `tools/sim/margin.py`):
    play-clearing probe amplitude when boxed, rigid standing and walking matching the offline tool with no
    rollback, dead-probe detection without `u` cancellation, margin-raising rollback reaching `wo`, `K_d`, and
    `gamma`, boxed standing and steady walking matching the offline tool, and the walk solved under the monitor."""
    import numpy as np
    from machine.body import drives
    from machine.law import barrier, margin, supervisor
    from machine.process import sprung
    from machine.stack.wbc import POSTURE_KD
    from machine.world import physics
    from tools.sim import margin as sim_margin
    was_boxed = physics.BOXED
    try:
        amp_rigid = margin.amplitude('left_hip', False)
        amp_boxed = margin.amplitude('left_hip', True)
        hip_mesh = drives.mesh('left_hip')
        report.check('probe amplitude %.2f N m rigid, %.2f N m boxed past %.2f N m mesh friction'
                     % (amp_rigid, amp_boxed, hip_mesh),
                     amp_rigid == margin.AMPS and amp_boxed > hip_mesh, '')
        physics.BOXED = 0.0
        rigid_ok, rigid_rows = True, []
        for walk in (False, True):
            off = sim_margin.probed('left_hip', walk=walk)
            on = sim_margin.online('left_hip', walk=walk)
            rigid_ok = (rigid_ok and all(r['gain_db'] < margin.NEAR_DB for r in off + on)
                        and margin.derated(off) == (1.0, 1.0) and margin.derated(on) == (1.0, 1.0))
            rigid_rows.append((walk, max(r['gain_db'] for r in off), max(r['gain_db'] for r in on)))
        report.check('rigid hip standing and walking stay below %.1f dB with (1.0, 1.0) rollback (%s)'
                     % (margin.NEAR_DB, rigid_rows), rigid_ok, '')
        physics.BOXED = 1.0
        _check_dead_and_raising_rollback(report)
        hip_off = sim_margin.probed('left_hip')
        g = sprung.laid(sprung.STACK_EVERY)
        wo0 = float(g['wo'])
        margin.monitor(g, ('left_hip',))
        while g['t'] < margin.SETTLE_S + margin.CYCLE_S + 0.01:
            sprung.passed(g)
        hip_on = g['margin']['got']['left_hip']
        db_err = max(abs(hip_on[i]['gain_db'] - hip_off[i]['gain_db']) for i in (1, 2))
        deg_err = max(abs(hip_on[i]['margin_deg'] - hip_off[i]['margin_deg']) for i in (1, 2))
        asked, rolled = margin.derated(hip_off), (g['margin']['kd'], g['margin']['gamma'])
        if asked == (1.0, 1.0):
            margin.roll_back(g, margin.KD_FLOOR, margin.GAMMA_FLOOR)
        sq = np.array([[-0.1, 0.0, -0.1], [0.1, 0.0, -0.1], [0.1, 0.0, 0.1], [-0.1, 0.0, 0.1]])
        com, vcom, om = np.array([0.0, 0.9, 0.0]), np.array([0.1, 0.0, 0.0]), 3.0
        h_edge = 0.1 - (com[0] + vcom[0] / om) - barrier.MARGIN_M
        acc_in = np.array([10.0, 0.0, 0.0])
        held_py = barrier.barred(acc_in, com, vcom, om, sq, 1.0, gamma=g['gamma'])
        held_c = barrier.barred(acc_in, com, vcom, om, sq, 1.0, g['ringed'], hull_=g['hull'], gamma=g['gamma'])
        held_full = barrier.barred(acc_in, com, vcom, om, sq, 1.0)
        cbf_res = max(abs(-(vcom[0] + float(a[0]) / om) + g['gamma'] * h_edge) for a in (held_py, held_c))
        rb_ok = (rolled == asked and (g['margin']['kd'], g['margin']['gamma']) == (margin.KD_FLOOR, margin.GAMMA_FLOOR)
                 and abs(g['wo'] - margin.KD_FLOOR * wo0) < 1e-12
                 and abs(g['gamma'] - margin.GAMMA_FLOOR * barrier.GAMMA) < 1e-12
                 and abs(g['solves'][0].args[0].posture_kd[1] - margin.KD_FLOOR * POSTURE_KD[1]) < 1e-12
                 and abs(g['braced'].s.kd1 - margin.KD_FLOOR * POSTURE_KD[1]) < 1e-12
                 and abs(g['drives'][0].posture_kd - margin.KD_FLOOR * supervisor.POSTURE_KD) < 1e-12
                 and cbf_res < 1e-9 and float(held_c[0]) < float(held_full[0]))
        report.check('boxed standing hip matches tool within %.2f dB / %.2f deg at 22 & 30 Hz, rolls back what the tool\'s rows '
                     'ask (K_d=%.2f, gamma=%.2f), and a rollback to K_d=%.2f, gamma=%.2f reaches the law (CBF err %.1e)'
                     % (db_err, deg_err, rolled[0], rolled[1], g['margin']['kd'], g['margin']['gamma'], cbf_res),
                     db_err < 1.5 and deg_err < 5.0 and rb_ok,
                     'asked=%s on=%s off=%s' % (asked, hip_on, hip_off))
        safe = [margin.derated(sim_margin.online('left_shoulder', walk=walk)) for walk in (False, True)]
        report.check('boxed shoulder standing and walking keeps (1.0, 1.0) on the loop (%s)' % safe,
                     safe == [(1.0, 1.0), (1.0, 1.0)], '')
        physics.BOXED = 0.0
        rigid_g = sprung.laid(sprung.STACK_EVERY)
        report.check('rigid, the loop lays no probe: the drives fed as before, K_d and gamma whole',
                     rigid_g.get('margin') is None and rigid_g['gamma'] == barrier.GAMMA
                     and rigid_g['_probe'][0].value == -1, '')
        physics.BOXED = 1.0
        hip_walk_off = sim_margin.probed('left_hip', walk=True, settle=13.0)
        hip_walk_on = sim_margin.online('left_hip', walk=True, settle=13.0)
        g_walk = sprung.laid(sprung.STACK_EVERY)
        sprung.walked(g_walk)
        while g_walk['t'] < margin.SETTLE_S + 3 * margin.CYCLE_S + 1.0:         # the hip's turn is the sweep's third
            sprung.passed(g_walk)
        t_deg = sprung.tilt(g_walk)
        got_names = sorted(g_walk['margin']['got'])
        scale = (g_walk['margin']['kd'], g_walk['margin']['gamma'])
        hip_live = sim_margin.meant(sim_margin.turned(g_walk, 'left_hip', HEARD))
        w_db_err = max(abs(r[1]['gain_db'] - hip_walk_off[1]['gain_db']) for r in (hip_walk_on, hip_live))
        w_deg_err = max(abs(r[1]['margin_deg'] - hip_walk_off[1]['margin_deg']) for r in (hip_walk_on, hip_live))
        walk_match = (w_db_err < 2.5 and w_deg_err < 10.0
                      and margin.derated(hip_walk_on) == (1.0, 1.0)
                      and margin.derated(hip_live) == (1.0, 1.0)
                      and scale == (1.0, 1.0))
        report.check('boxed walking hip matches offline tool at 22 Hz crossover within %.2f dB / %.2f deg and stands '
                     'past its sweep (tilt %.2f deg, swept %s, scale %.2f/%.2f)'
                     % (w_db_err, w_deg_err, t_deg, ', '.join(got_names), scale[0], scale[1]),
                     t_deg < 12.0 and {'left_ankle', 'left_knee', 'left_hip'} <= set(got_names) and walk_match,
                     'off=%s on=%s live=%s' % (hip_walk_off, hip_walk_on, hip_live))
    finally:
        physics.BOXED = was_boxed
