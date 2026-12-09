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
            q[7 + k] = rng.uniform(lo, hi)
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
