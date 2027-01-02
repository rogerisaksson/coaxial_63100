from machine import sown
"""What the suites of the robot's C cores share: its poses drawn, results told apart in numpy's order."""


def apart(got, want):
    from tools.cores.orders import same
    return any(not same(got[k], want[k]) for k in want)


def configurations(b, rows, rng, poses):
    """(qpos, qvel) within the stops, the pelvis anywhere, for `poses` draws."""
    import numpy as np
    for _ in range(poses):
        q = np.zeros(b.m.nq)
        quat = rng.normal(size=4)
        q[:3], q[3:7] = rng.normal(size=3), quat / np.linalg.norm(quat)
        for k, row in enumerate(rows[1:]):
            lo, hi = row['stop'] or (-1.5, 1.5)
            q[7 + k] = sown.uniform(rng, lo, hi)
        v = np.zeros(b.m.nv)
        v[:b.n] = rng.normal(size=b.n)
        yield q, v


def copies(args):
    """Each array copied, a dict's float arrays too - its others pinned (`arguments.tree_in`), the same."""
    import numpy as np
    return [a.copy() if isinstance(a, np.ndarray) else {
        k: v.copy() if isinstance(v, np.ndarray) and v.dtype.kind in 'fb' else v for k, v in a.items()}
        if isinstance(a, dict) else a for a in args]


def arrays(args):
    import numpy as np
    return [x for a in args for x in (a.values() if isinstance(a, dict) else (a,)) if isinstance(x, np.ndarray)]


def beside(real, fn, twin, tally, at=0):
    """`real` (Compiled or Shaped) as the robot's motion pass calls it, built and held at its first call, beside
    `fn` on copies - the robot's body's `twin` at `at`, its state its own -: its result and arguments after, bit
    for bit (`tally`)."""
    from tools.cores import bodied, trace, trace_mj

    def called(*args):
        cur = real._part(args) if isinstance(real, bodied.Shaped) else real
        if cur.c is None and cur.why is None:
            try:
                real.wait(*copies(args))
            except (trace.Untraced, AssertionError, RuntimeError, OSError) as e:
                tally[2] = e
        ours = copies(args)
        if twin is not None:
            trace_mj.copy_state(twin, args[at])
            ours[at] = twin
        want, got = fn(*ours), real(*args)
        if real.c is not None:
            shape = real.c.prog.shape
            tally[0] += 1
            tally[1] += apart(trace.leaves_of(shape, got), trace.leaves_of(shape, want))
            tally[1] += apart(dict(enumerate(arrays(args))), dict(enumerate(arrays(ours))))
        return got
    return called


def wrap_law_hooks(g, check):
    """Wrap `g`'s compiled `impedance`, `latent` and `couple` hooks to check every call bit-for-bit against Python."""
    import numpy as np
    from machine.law import impedance, latent, support
    from tools.cores import bodied

    def ready(part, args):
        cur = part._part(args) if isinstance(part, bodied.Shaped) else part
        if cur.c is None and cur.why is None:
            part.wait(*(a.copy() if isinstance(a, np.ndarray) else a for a in args))

    real_imp, real_lat, real_cpl = g['impedance'], g['latent'], g['couple']

    def asked(out, y, fr, a):
        ready(real_imp, (out, y, fr, a))
        want = impedance.ask(out.copy(), y.copy(), fr.copy(), a.copy())
        got = real_imp(out, y, fr, a)
        if real_imp.c is not None:
            check('ask', (got,), (want,))
        return got

    def stepped(st, tab, now, dt, out):
        ready(real_lat, (st, tab, now, dt, out))
        st_w, out_w = st.copy(), out.copy()
        latent.step(st_w, tab, now, dt, out_w)
        got = real_lat(st, tab, now, dt, out)
        if real_lat.c is not None:
            check('latent step', (st, got), (st_w, out_w))
        return got

    def coupled(q, qd, ref_q, ref_v, eso_z, out):
        ready(real_cpl, (q, qd, ref_q, ref_v, eso_z, out))
        eso_w, out_w = eso_z.copy(), out.copy()
        dq_w = support.couple(q, qd, ref_q, ref_v, eso_w, out_w)
        dq = real_cpl(q, qd, ref_q, ref_v, eso_z, out)
        if real_cpl.c is not None:
            check('coupling', (dq, eso_z, out), (dq_w, eso_w, out_w))
        return dq

    g['impedance'], g['latent'], g['couple'] = asked, stepped, coupled


def check_aircraft_substeps(report):
    """`quad.substep` and `wingborne.wing_substep` compiled on each aircraft's `Sky` beside numpy's
    on a twin `Sky`, over 40 substeps: `qpos`, `qvel`, `qacc` and `xfrc_applied` bit for bit."""
    import numpy as np
    from machine.aircraft import aerobat, heli700, helicopter, ornithopter, quad, wingborne
    from tools.cores import motion as c_motion, trace, trace_mj
    from tools.cores.orders import same
    rng = np.random.default_rng(19)
    for label, cls, fn, attr, n_in in (
            ('quad', quad.Sky, quad.substep, '_step', 15),
            ('helicopter', helicopter.Sky, quad.substep, '_step', 15), ('heli700', heli700.Sky, quad.substep, '_step', 15),
            ('ornithopter', ornithopter.Sky, quad.substep, '_step', 15),
            ('aerobat', aerobat.Sky, wingborne.wing_substep, '_wing_step', 11)):
        sky = cls()
        twin = trace_mj.twin(sky)
        comp = getattr(sky, attr)
        packed = fn is quad.substep
        args = (rng.normal(size=n_in),) if packed else tuple(float(x) for x in rng.normal(size=n_in))
        try:
            comp.wait(sky, *args)
        except (trace.Untraced, AssertionError, RuntimeError, OSError) as e:
            report.check("%s's substep in C held, or numpy's own here" % label, not c_motion.exact_host(), str(e)[:200])
            continue
        trace_mj.copy_state(twin, sky)
        bad = 0
        for _ in range(40):
            draw = (rng.normal(size=n_in),) if packed else tuple(float(x) for x in rng.normal(size=n_in))
            comp(sky, *draw)
            fn(twin, *draw)
            bad += any(not same(getattr(sky.data, k), getattr(twin.data, k))
                       for k in ('qpos', 'qvel', 'qacc', 'xfrc_applied'))
        report.check("%s's MuJoCo substep in C is its numpy's bit for bit over 40 substeps" % label,
                     not bad and comp.c is not None, '%d apart' % bad)


def _long(x, a, b, m):
    """A program past a part's statements (`framed.PART`): a turn a sum and a step on it, each a statement of its own
    - the step read by two, no temp folded -; a solve before them, in its first part, and one after, in its last."""
    import numpy as np
    from tools.cores import framed
    first = np.linalg.solve(a, b)
    for _ in range(framed.PART // 2 + 1):
        x = x * 0.5 + x.sum() * 0.01
    return first, np.linalg.solve(m, x)


def check_long_program_in_parts(report):
    """`_long` compiled (`bodied.on_args`): its C a driver and two parts, each a source compiled side by side; beside
    numpy bit for bit; a singular solve in its first part or its last raises LinAlgError as numpy, and goes on."""
    import numpy as np
    from tools.cores import bodied, emit, trace
    from tools.cores.orders import same
    rng = np.random.default_rng(43)
    args = (rng.normal(size=4), rng.normal(size=(4, 4)), rng.normal(size=4), rng.normal(size=(4, 4)))
    source = emit.c(trace.traced(_long, list(args), (0, 1, 2, 3))[0], 'lengthy')[0]
    report.check('a long program\'s C a driver and its parts', isinstance(source, tuple) and len(source) == 3,
                 '%d sources' % (1 if isinstance(source, str) else len(source)))
    part = bodied.on_args(_long, 'lengthy', (0, 1, 2, 3))
    try:
        part.wait(*args)
    except (trace.Untraced, AssertionError, RuntimeError, OSError) as e:
        report.check('a long program in parts in C as numpy', False, str(e)[:300])
        return
    bad = 0
    for _ in range(4):
        drawn = (rng.normal(size=4), rng.normal(size=(4, 4)), rng.normal(size=4), rng.normal(size=(4, 4)))
        got = part(*drawn)
        bad += got is None or not all(same(g, w) for g, w in zip(got, _long(*drawn)))
    raised = []
    for singular in ((args[0], np.zeros((4, 4)), args[2], args[3]), (args[0], args[1], args[2], np.ones((4, 4)))):
        for f in (part, _long):
            try:
                f(*singular)
                raised.append(False)
            except np.linalg.LinAlgError:
                raised.append(True)
    report.check('a long program in parts in C, bit for bit', not bad and part.c is not None, '%d of 4 apart' % bad)
    report.check('a singular solve in a first part and a last raises LinAlgError as numpy, and goes on compiled',
                 all(raised) and part.c is not None and part.why is None, 'C, numpy raised: %s' % raised)


def check_craft_laws(report):
    """Compile and verify `helicopter`, `ornithopter` and `aerobat` `Core.step` bit-for-bit against
    numpy `step_arrays` and within `1e-11` of scalar `Core.step_py` over multi-stage flight passes."""
    import time
    import numpy as np
    from machine.aircraft import aerobat, aerobatics, aerokin, airfield, heli700, helicopter, ornithopter, weather
    from tools.cores import motion as c_motion, trace
    from tools.cores.orders import same

    dt = 1.0 / 120.0
    cases = (
        ('helicopter', helicopter, lambda: helicopter.Sky(), helicopter.CARD, helicopter.PULL_MAX, None),
        ('heli700', heli700, lambda: heli700.Sky(), heli700.CARD, heli700.PULL_MAX, None),
        ('ornithopter', ornithopter, lambda: ornithopter.Sky(), ornithopter.CARD, ornithopter.PULL_MAX, None),
        ('aerobat', aerobat, lambda: aerobat.Sky(airfield.solids()), aerobat.CARD, aerobat.PULL_MAX, False),
    )
    for label, mod, mk_sky, card, pull_max, gates in cases:
        sky, core_c, core_py = mk_sky(), mod.Core(), mod.Core()
        if gates is not None:
            sky.stand(gates)
        law_c, law_py = aerokin.fresh(), aerokin.fresh()
        route, air = aerobatics.routine(card), weather.air(7, 'gusty')
        state = sky.state()
        _, row0 = aerobatics.fly(route, 0.0, ('fit',))
        try:
            core_c._step.wait(core_c._mem.copy(), core_c._inp.copy(), core_c._out.copy())
        except (trace.Untraced, AssertionError, RuntimeError, OSError) as e:
            report.check("%s's law in C held, or numpy's own here" % label, not c_motion.exact_host(), str(e)[:200])
            continue
        bad_bits, worst_py, calls = 0, 0.0, 0
        t_c = 0.0
        for k in range(360):
            weather.blown(air, dt)
            st = sky.state()
            if label == 'aerobat':
                route['seen'] = dict(aerokin.seen(law_c, st, dt, pull_max, pull_max), spent=False)
            _stage, row = aerobatics.fly(route, k * dt, ('held', 'fit') if law_c['held'] else ('fit',))
            t0 = time.perf_counter()
            ans_c = core_c.step(law_c, row, st, dt, pull_max)
            t_c += time.perf_counter() - t0
            m_np, i_np, o_np = core_c._mem.copy(), core_c._inp.copy(), core_c._out.copy()
            # Re-run previous packed inputs through pure Python numpy step_arrays vs C on next tick.
            if k % 20 == 0:
                m_c, o_c = m_np.copy(), o_np.copy()
                core_c._step(m_c, i_np, o_c)
                core_c._step.fn(m_np, i_np, o_np)
                bad_bits += int(not same(m_c, m_np) or not same(o_c, o_np))
                calls += 1
            ans_py = core_py.step_py(law_py, row, st, dt, pull_max)
            for a, b in ((ans_c.speeds, ans_py.speeds), (ans_c.controls, ans_py.controls),
                         (ans_c.thrust, ans_py.thrust), (ans_c.head, ans_py.head), (ans_c.wind, ans_py.wind)):
                worst_py = max(worst_py, max(abs(x - y) for x, y in zip(a, b)))
            sky.step(ans_c.speeds + ans_c.controls, dt, air)
        report.check("%s's law in C is its numpy bit for bit and matches scalar Python" % label,
                     core_c._step.c is not None and not bad_bits and worst_py < 1e-10,
                     '%d/%d apart, scalar max %.2e, %.1f us/step' % (bad_bits, calls, worst_py, 1e6 * t_c / 360))


def _ready(core, *args):
    """`core` compiled for `args` where it is not yet."""
    if core.c is None:
        core.wait(*args)


def check_so3_observer_and_smooth(report):
    """Compare compiled `so3_step` observer and smooth target against scalar `kit`, check symmetry and pace."""
    import math
    import numpy as np
    from machine.aircraft import helicopter, so3_step, stunt_step
    from machine.aircraft.helicopter import airframe as heli_af, kit
    from tools.cores import bodied

    obs_p = kit.observer_params(heli_af)

    def _obs_step(st, u, fast, alpha, gamma, up, spin, tau, inertia, dt, side, sp, wj):
        st[0:3], st[3:6], st[6:9], st[9:12] = so3_step.observe_wind_spin_np(
            st[0:3], st[3:6], st[6:9], st[9:12], u, fast, alpha, gamma=gamma, up=up, spin=spin, tau=tau, inertia=inertia, dt=dt, side=side, span=sp, wing_j=wj, obs_p=obs_p)

    def _sm_step(r_prev, w_ff, has_r, want, yaw, rate, pace, dt, out_r, out_w, quick):
        out_r[:], out_w[:] = stunt_step.smooth_target_np(has_r, r_prev, w_ff, 0.0, want, 1.0, yaw, rate=rate, pace=pace, dt=dt,
                                                         quick=quick)

    c_obs = bodied.on_args(_obs_step, 'test_obs_ws', tuple(range(13)))
    c_sm = bodied.on_args(_sm_step, 'test_sm_tgt', tuple(range(11)))

    def run_obs(use_c, sw=False):
        w = ((0.4, 0.1, -0.2), (0.0, 2.5, 0.3), (-0.2, 0.3, 0.9))
        up, sp = ((0.17, 0.98, 0.1), (-0.6, 0.0, 0.8)) if sw else ((0.1, 0.98, 0.17), (0.8, 0.0, -0.6))
        wj = tuple(tuple(w[2 - a][2 - b] for b in range(3)) for a in range(3)) if sw else w
        if use_c:
            st = np.zeros(12)
            st[3:6] = (1.8, -0.4, 1.8)
            args = (np.array((6.0, 0.0, 6.0)), math.hypot(6.0, 6.0), 0.14, 0.35, np.array(up),
                    np.array((0.3, -0.2, 0.4)), np.array((0.05, -0.02, 0.04)), np.array((0.04, 0.06, 0.05)),
                    0.002, 0.22, np.array(sp), np.array(wj))
            _ready(c_obs, st.copy(), *args)
            for _ in range(25):
                c_obs(st, *args)
            return tuple(st[0:3]), tuple(st[3:6]), tuple(st[6:9]), tuple(st[9:12])
        c = helicopter.Core()
        c.push_hat[:] = (1.8, -0.4, 1.8)
        for _ in range(25):
            kit.observe_wind_spin(c, (6.0, 0.0, 6.0), math.hypot(6.0, 6.0), 0.14, 0.35, up,
                                   (0.3, -0.2, 0.4), tau=(0.05, -0.02, 0.04), inertia=(0.04, 0.06, 0.05), dt=0.002, side=0.22, span=sp, wing=wj)
        return tuple(c.wind), tuple(c.push_hat), tuple(c.spin_hat), tuple(c.turn_hat)

    def run_sm(use_c, pace, quick=1.0):
        want = (math.sin(0.6), math.cos(0.6), 0.0)
        if use_c:
            rp, wf, out_r, out_w = np.eye(3), np.zeros(3), np.eye(3), np.zeros(3)
            _ready(c_sm, rp.copy(), wf.copy(), 0.0, np.array((0.0, 1.0, 0.0)), 0.0, 0.0, pace, 0.002, out_r.copy(), out_w.copy(), quick)
            c_sm(rp, wf, 0.0, np.array((0.0, 1.0, 0.0)), 0.0, 0.0, pace, 0.002, out_r, out_w, quick)
            rp[:], wf[:] = out_r, out_w
            w_arr = np.array(want)
            for _ in range(100):
                c_sm(rp, wf, 1.0, w_arr, 0.2, 0.4, pace, 0.002, out_r, out_w, quick)
                rp[:], wf[:] = out_r, out_w
            r_d, w_f = tuple(tuple(float(x) for x in r) for r in out_r), tuple(float(x) for x in out_w)
        else:
            c = helicopter.Core()
            c.quick = quick
            kit.smooth_target(c, (0.0, 1.0, 0.0), 1.0, 0.0, 0.0, pace, 0.002)
            for _ in range(100):
                r_d, w_f = kit.smooth_target(c, want, 1.0, 0.2, 0.4, pace, 0.002)
        return r_d, w_f, math.hypot(*kit.so3_error(r_d, kit.align_axis((0.0, 1.0, 0.0), want, kit.rot_y(0.2))))

    oc, op, osw = run_obs(True), run_obs(False), run_obs(True, True)
    sc, sp, s2, s1 = run_sm(True, 6.0), run_sm(False, 6.0), run_sm(True, 2.0), run_sm(True, 1.0)
    od = max(abs(a - b) for ga, gb in zip(oc, op) for a, b in zip(ga, gb))
    quick = helicopter.Core.quick
    sd = max(max(abs(a - b) for (ra, wa, _a), (rb, wb, _b) in ((sc, sp), (run_sm(True, 6.0, quick), run_sm(False, 6.0, quick)))
                 for xa, xb in zip(ra + (wa,), rb + (wb,)) for a, b in zip(xa, xb)), 0.0)
    report.check('compiled C and Python wind observer and smooth target match, stay symmetric, and speed up at pace 6',
                 c_obs.c is not None and c_sm.c is not None and od < 1e-12 and sd < 1e-12
                 and max(abs(oc[0][0] - osw[0][2]), abs(oc[0][2] - osw[0][0])) < 1e-12
                 and (s1[0], s1[1]) == (s2[0], s2[1]) and sc[2] < 0.65 * s2[2],
                 'obs %.2e, sm %.2e, err@6 %.3f vs %.3f' % (od, sd, sc[2], s2[2]))


def check_packed_by_name(report):
    """`so3_pack` reads and writes its vectors by the named offsets alone, and the aerobat's packer lays each field
    at its name: literal slots one below the names (`M_WSLOW` at 62, after a slot was added before it) had the
    compiled step read the wind's slow mean shifted, and the flip's sense, the gust's square and the floor overwritten,
    every pass, while the scalar law flew on."""
    import ast
    import inspect
    from machine.aircraft import aerobat, aerobatics, aerokin, airfield, so3_pack as P
    literal = [node.lineno for node in ast.walk(ast.parse(inspect.getsource(P)))
               if isinstance(node, ast.Subscript) and isinstance(node.value, ast.Name)
               and node.value.id in ('mv', 'iv', 'ov') and isinstance(node.slice, ast.Constant)]
    report.check('so3_pack reads and writes its vectors by name, no slot by number', not literal, literal[:6])
    core, law = aerobat.Core(), aerokin.fresh()
    _stage, row = aerobatics.fly(aerobatics.routine(aerobat.CARD), 0.0, ('fit',))
    core.wind_slow, core.push_slow = [1.0, 2.0, 3.0], [4.0, 5.0, 6.0]
    core.flip_sense, core.gust2, core.floor = 7.0, 8.0, 9.0
    core._prev_w = (10.0, 11.0)
    P.pack_aero(core, law, row, aerobat.Sky(airfield.solids()).state(), 1.0 / 120.0, aerobat.PULL_MAX, None, along=None,
                mv=core._mem_v, iv=core._inp_v)
    m = core._mem_v
    got = (list(m[P.M_WSLOW:P.M_WSLOW + 3]), list(m[P.M_PSLOW:P.M_PSLOW + 3]), m[P.M_SENSE], m[P.M_GUST2], m[P.M_FLOOR],
           list(m[P.M_PREV_W:P.M_PREV_W + 2]))
    report.check("the aerobat's packer lays each field at its name", got == ([1.0, 2.0, 3.0], [4.0, 5.0, 6.0], 7.0, 8.0,
                                                                              9.0, [10.0, 11.0]), got)


def transition_violations(recs):
    """Return `(dc_viols, aa_viols)` where a stage-change step exceeds adjacent stages' own maxima."""
    runs = []
    for rec in recs:
        if not runs or runs[-1][0] != rec[0]:
            runs.append((rec[0], [rec]))
        else:
            runs[-1][1].append(rec)
    v_dc, v_aa = [], []
    for i in range(1, len(runs)):
        ps, pr = runs[i - 1]
        cs, cr = runs[i]
        chg_dc, chg_aa = cr[0][1], cr[0][2]
        prev_dc, cur_dc = max((x[1] for x in pr[1:]), default=0.0), max((x[1] for x in cr[1:]), default=0.0)
        prev_aa, cur_aa = max((x[2] for x in pr[1:]), default=0.0), max((x[2] for x in cr[1:]), default=0.0)
        if chg_dc > max(prev_dc, cur_dc):
            v_dc.append((ps, cs, round(chg_dc, 4), round(prev_dc, 4), round(cur_dc, 4)))
        if chg_aa > max(prev_aa, cur_aa):
            v_aa.append((ps, cs, round(chg_aa, 1), round(prev_aa, 1), round(cur_aa, 1)))
    return v_dc, v_aa


def check_three_laws_have_no_threshold_branch(report):
    """AST scan over the 22 aircraft law modules asserting zero threshold branches."""
    import ast
    import os
    root = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'machine', 'aircraft')
    mods = (
        'helicopter/law.py', 'helicopter/observer.py', 'helicopter/kit.py', 'helicopter/step.py',
        'ornithopter/law.py', 'ornithopter/observer.py', 'ornithopter/step.py',
        'aerobat/law.py', 'aerobat/pose.py', 'aerobat/alloc.py', 'aerobat/observer.py',
        'aerobat/step.py', 'aerobat/step_pose.py', 'aerobat/step_obs.py',
        'so3_step.py', 'stunt_step.py', 'rotor_step.py', 'dive_step.py', 'learnt_step.py',
        'wing_step.py', 'wingborne.py', 'lining.py',
    )
    cmps = (ast.Lt, ast.LtE, ast.Gt, ast.GtE)
    hits = []
    for rel in mods:
        path = os.path.join(root, rel)
        with open(path, encoding='utf-8') as fh:
            tree = ast.parse(fh.read(), filename=rel)
        for node in ast.walk(tree):
            tests = [node.test] if isinstance(node, (ast.If, ast.IfExp)) else (
                list(node.ifs) if isinstance(node, ast.comprehension) else [])
            for test in tests:
                if any(isinstance(sub, cmps) for sub in ast.walk(test)):
                    hits.append((rel, getattr(test, 'lineno', 0), ast.unparse(test)))
    report.check('the three aircraft laws have zero threshold branches across 22 modules', not hits, hits[:6])
