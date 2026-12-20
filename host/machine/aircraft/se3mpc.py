"""A plane's flight on SE(3) and its sampled predictive control, on the airframe's own forces.

    mpc = se3mpc.Mppi(aerobat)                    # on a CUDA card where one answers, else the CPU
    u = mpc.solve(se3mpc.observed(state), ref, w_p, wind)   # ref (h, REF): mppi.h's MR_*
    controls = se3mpc.blended(core, law, row, state, r_des, speeds, dt, law_u)   # a row's plan

The forces are the plant's (`aerobat.Sky.step`, `wingborne.Wing`): the propeller's thrust along
the nose through its inflow, the wing's lift and the side's, the surfaces' moments in the
propwash, the airframe's drag; the floor bears on the tail and the wheels. The rollouts are one
C source, `mppi/src/mppi_plane.c` (`tools.cores.mppi`); `Batch` is its numpy twin.
"""
import ctypes
import math

from machine.aircraft.se3mpc_batch import (
    MPC, COST_CAP, LOW_INIT, POS_SLOPE, SKIM_M, SP_EPS, V2_EPS,
    Batch, backend, constants, observed, points,
)
from tools.cores import defaults, mppi

K_FLOOR, C_FLOOR, TOUCH_M = MPC['k_floor'], MPC['c_floor'], MPC['touch_m']
#: The model's constants and cost weights generated into `mppi.h` (`tools.cores.defaults`).
CONSTS, WEIGHTS = defaults.CONSTS, defaults.WEIGHTS
SENTINELS = (POS_SLOPE, V2_EPS, SP_EPS, LOW_INIT, COST_CAP)
#: A step's reference, `mppi.h`'s `MR_*`: where each part starts in a row of `REF`.
PLACE, SPEED, BELLY, NOSE, W_BELLY, W_NOSE, SKIM, W_SKIM, W_HEIGHT, REF = defaults.REF_LAYOUT


def forces(craft, x, u, w_p, wind=(0.0, 0.0, 0.0)):
    """(force, torque): the world force on the frame, N, and the body torque, N m, of `craft`
    (`aerobat`) at `x` under `u`, its propeller at `w_p` rad/s,
    off the floor - through the craft's own functions, the twin's reference."""
    import numpy as np
    _p, v, r, w = x
    _pitch, elev, ail, rud = (float(k) for k in u)
    air = v - np.asarray(wind, float)
    along = float(air @ r[:, 1])
    share = craft.aero_inflow(along, math.hypot(air[0], air[2]), w_p)
    lift = craft.K_THRUST * w_p * w_p * share
    drag = 0.5 * craft.RHO * craft.aero_cda(elev, ail) * float(np.linalg.norm(air))
    force = lift * r[:, 1] + np.array(craft.WING.lift(tuple(air), r), float) - drag * air + np.array(
        [0.0, -craft.MASS_KG * craft.GRAVITY, 0.0])
    q_s = craft.slipstream(along, lift)
    ab = np.array((craft.K_PITCH_Q * q_s * elev,
                   craft.K_ROLL_Q * q_s * ail - craft.prop_drag(share, elev, ail, w_p),
                   craft.K_YAW_Q * q_s * rud))
    return force, ab + np.array(craft.WING.moments(tuple(air), r, (0.0, 0.0, 0.0) + tuple(w)), float)


class Mppi:

    """Sampled predictive control of `craft`: `k` rollouts of `h` steps of `dt`, the controls
    (throttle 0-1, the three surfaces -1-1) noised by `sigma` and correlated `ar` along the
    horizon, each weighed by exp(-cost / lam), lam the cost a `share` of them come within. Asked a
    place, a speed, the belly's and the nose's directions and the tail's lowest point a step; held
    off the floor but at the tail and the wheels, the surfaces within half where the plane can, the
    least thrust that does it."""

    #: The cost's weights in mppi.h's order, solved by Bryson's rule (`aircraft.compile.part('mpc')`).
    W = {n: float(MPC['weights'][n]) for n in WEIGHTS}

    def __init__(self, craft, k=None, h=MPC['horizon'], dt=None, sigma=MPC['sigma'],
                 share=MPC['share'], ar=MPC['ar'], *, xp=None, seed=0):
        dt = float(MPC['dt_s']) if dt is None else dt
        self.xp = xp = backend() if xp is None else xp
        card = xp.__name__ != 'numpy'
        self.k = k or (MPC['gpu_rollouts'] if card else MPC['cpu_rollouts'])
        self.h, self.dt, self.share, self.ar = h, dt, share, ar
        self.sigma = xp.asarray(sigma, dtype=xp.float64)
        self.lo, self.hi = xp.asarray([0.0, -1.0, -1.0, -1.0]), xp.asarray([1.0, 1.0, 1.0, 1.0])
        self.nominal = xp.zeros((h, 4))
        self.rng = xp.random.default_rng(seed)
        contacts, self.ns, rest = points(craft)
        self.contacts, self.rest = xp.asarray(contacts), xp.asarray(rest)
        named = constants(craft)
        self.consts = xp.asarray([named[n] for n in CONSTS])
        self.weights = xp.asarray([self.W[n] for n in WEIGHTS])
        self.model = Batch(craft, xp)
        if card:
            self._lib, self.run = None, mppi.kernel(xp)
        else:
            self._lib = mppi.library()
            self.run = self._lib.mppi_plane_costs
        self._bufs: tuple | None = None
        self._inv_cache: tuple | None = None
        self.cost = 0.0

    def _cpu_invariants(self):
        import numpy as np
        refs = (self.sigma, self.lo, self.hi, self.consts, self.contacts, self.rest, self.weights)
        if self._inv_cache is None or any(a is not b for a, b in zip(self._inv_cache[0], refs)):
            sig_a = np.asarray(self.sigma, dtype=np.float64)
            lo_a = np.asarray(self.lo, dtype=np.float64)
            hi_a = np.asarray(self.hi, dtype=np.float64)
            self._inv_cache = (
                refs,
                np.ascontiguousarray(np.broadcast_to(sig_a, (4,)) if sig_a.ndim == 0 or sig_a.shape == (1,) else sig_a),
                np.ascontiguousarray(np.broadcast_to(lo_a, (4,)) if lo_a.ndim == 0 or lo_a.shape == (1,) else lo_a),
                np.ascontiguousarray(np.broadcast_to(hi_a, (4,)) if hi_a.ndim == 0 or hi_a.shape == (1,) else hi_a),
                np.ascontiguousarray(self.consts, dtype=np.float64),
                np.ascontiguousarray(self.contacts, dtype=np.float64),
                np.ascontiguousarray(self.rest, dtype=np.float64),
                np.ascontiguousarray(self.weights, dtype=np.float64),
            )
        return self._inv_cache[1:]

    #: Flattened rigid-body state length passed to C11 MPPI: pos(3) + R(9) + vel(3) + omega(3).
    STATE_LEN = 18

    def _cpu_bufs(self, k: int, h: int):
        import numpy as np
        if self._bufs is None or self._bufs[0] != (k, h):
            self._bufs = (
                (k, h),
                np.empty((k, h, 4), dtype=np.float64),
                np.empty((k, h, 4), dtype=np.float64),
                np.empty((k, h, 4), dtype=np.float64),
                np.empty(k, dtype=np.float64),
                np.empty(self.STATE_LEN, dtype=np.float64),
                np.empty(4, dtype=np.float64),
                np.empty(3, dtype=np.float64),
            )
        return self._bufs[1:]

    def costs(self, x, u, ref, w_p, wind=(0.0, 0.0, 0.0)):
        """Each rollout's cost (k,) from `x` under the controls `u` (k, h, 4), asked `ref` (h, REF):
        mppi_plane.c on the card or the CPU."""
        import numpy as np
        xp, k, h = self.xp, len(u), self.h
        args = [np.concatenate([np.ravel(a) for a in x]), u, np.asarray(ref, float), self.consts, self.contacts,
                len(self.contacts), self.ns, self.rest, len(self.rest), self.weights, self.nominal[0], k, h,
                self.dt, w_p, np.asarray(wind, float)]
        if xp is not np:
            cost = xp.zeros(k)
            blk = int(MPC['cuda_block'])
            self.run(((k + blk - 1) // blk,), (blk,), tuple(
                np.int32(a) if isinstance(a, int) else np.float64(a) if isinstance(a, float)
                else xp.ascontiguousarray(xp.asarray(a, dtype=xp.float64)) for a in args) + (cost,))
            return cost
        cost, d = np.zeros(k), ctypes.POINTER(ctypes.c_double)
        laid = [a if isinstance(a, (int, float)) else np.ascontiguousarray(a, dtype=np.float64) for a in args]
        self.run(*(a if isinstance(a, (int, float)) else a.ctypes.data_as(d) for a in laid), cost.ctypes.data_as(d))
        return cost

    def twin(self, x, u, ref, w_p, wind=(0.0, 0.0, 0.0)):
        """`costs` on the numpy twin: its parity reference."""
        import numpy as np
        xp, k, W, c, ns = self.xp, len(u), self.W, self.contacts, self.ns
        p, v, r, w = (xp.broadcast_to(xp.asarray(a), (k,) + np.shape(a)).copy() for a in x)
        rf, wind = xp.asarray(ref, dtype=xp.float64), xp.asarray(wind, dtype=xp.float64)
        cost, last = xp.zeros(k), xp.broadcast_to(self.nominal[0], (k, 4))
        for t in range(self.h):
            p, v, r, w = self.model.stepped(p, v, r, w, u[:, t], w_p, self.dt, wind=wind, contacts=c)
            s = rf[t]
            cost += (W['x'] * (p[:, 0] - s[PLACE]) ** 2 + W['z'] * (p[:, 2] - s[PLACE + 2]) ** 2
                     + W['y'] * s[W_HEIGHT] * (p[:, 1] - s[PLACE + 1]) ** 2)
            cost += W['speed'] * ((v - s[SPEED:SPEED + 3]) ** 2).sum(1)
            cost += W['belly'] * s[W_BELLY] * (1.0 - (r[:, :, 2] * s[BELLY:BELLY + 3]).sum(1))
            cost += W['nose'] * s[W_NOSE] * (1.0 - (r[:, :, 1] * s[NOSE:NOSE + 3]).sum(1))
            cost += W['spin'] * (w * w).sum(1)
            cost += W['reserve'] * (xp.maximum(0.0, xp.abs(u[:, t, 1:]) - self.model.k['reserve_lim']) ** 2).sum(1)
            ys = p[:, 1, None] + xp.einsum('kj,nj->kn', r[:, 1, :], c[:, :3]) - c[:, 3]
            cost += W['touch'] * (xp.maximum(0.0, -self.model.k['touch'] - ys) ** 2).sum(1)
            cost += W['skim'] * s[W_SKIM] * (xp.minimum(LOW_INIT, ys[:, :ns].min(1)) - s[SKIM]) ** 2
            ys = p[:, 1, None] + xp.einsum('kj,nj->kn', r[:, 1, :], self.rest)
            cost += W['crash'] * (xp.maximum(0.0, self.model.k['skim'] - ys) ** 2).sum(1)
            cost += W['ease'] * ((u[:, t] - last) ** 2).sum(1) + W['thrust'] * u[:, t, 0] ** 2
            last = u[:, t]
        return xp.fmin(cost, COST_CAP)

    def _laid_for_c(self, x, ref, wind):
        """(mppi_plane.c, the nominal, ref, wind, the planner's own) as the C's sampler reads them, None where `costs` is not
        its, the planner is not on the CPU or a shape is not the C's."""
        lib = self._lib
        if not (lib is not None and getattr(self.costs, '__func__', None) is Mppi.costs
                and self.run is lib.mppi_plane_costs and self.k > 0 and self.h > 0):
            return None
        import numpy as np
        nom = np.ascontiguousarray(self.nominal, dtype=np.float64)
        own = self._cpu_invariants()
        ref_c = np.ascontiguousarray(ref, dtype=np.float64)
        wind_a = np.asarray(wind, dtype=np.float64)
        shapes = (nom.shape, own[0].shape, own[1].shape, own[2].shape, ref_c.shape, wind_a.shape)
        if (tuple(np.size(a) for a in x) != (3, 3, 9, 3)
                or shapes != ((self.h, 4), (4,), (4,), (4,), (self.h, REF), (3,))):
            return None
        return lib, nom, ref_c, wind_a, own

    def _sampled_in_c(self, laid, x, w_p, prior, ar_scale):
        """(each rollout's noise (k, h, 4), its cost (k,)) sampled and flown in mppi_plane.c on `laid` (`_laid_for_c`)."""
        import numpy as np
        k, h = self.k, self.h
        lib, nom, ref_c, wind_a, (sig, lo, hi, consts_c, contacts_c, rest_c, weights_c) = laid
        white, u, noise, cost, x0, pr_buf, wind_buf = self._cpu_bufs(k, h)
        self.rng.standard_normal(out=white)
        x0[0:3], x0[3:6], x0[6:15], x0[15:18] = x[0], x[1], np.ravel(x[2]), x[3]
        wind_buf[:] = wind_a
        dp = ctypes.POINTER(ctypes.c_double)
        pr_ptr = ctypes.cast(0, dp)
        pr_arr = None if prior is None else np.asarray(prior, dtype=np.float64)
        if pr_arr is not None and pr_arr.shape == (4,):
            pr_buf[:] = pr_arr
            pr_ptr = pr_buf.ctypes.data_as(dp)
        elif pr_arr is not None:
            pr_buf[:] = 0.0
        lib.mppi_sample_and_costs(
            x0.ctypes.data_as(dp), white.ctypes.data_as(dp), nom.ctypes.data_as(dp),
            sig.ctypes.data_as(dp), lo.ctypes.data_as(dp), hi.ctypes.data_as(dp), pr_ptr,
            float(self.ar), ar_scale, u.ctypes.data_as(dp), noise.ctypes.data_as(dp),
            ref_c.ctypes.data_as(dp), consts_c.ctypes.data_as(dp), contacts_c.ctypes.data_as(dp),
            len(contacts_c), self.ns, rest_c.ctypes.data_as(dp), len(rest_c),
            weights_c.ctypes.data_as(dp), nom.ctypes.data_as(dp), k, h, float(self.dt),
            float(w_p), wind_buf.ctypes.data_as(dp), cost.ctypes.data_as(dp))
        if pr_arr is not None and pr_arr.shape != (4,):
            u[0] = np.clip(pr_arr, lo, hi)
            noise[0] = u[0] - nom
            cost[0] = self.costs(x, u[:1], ref_c, w_p, wind_buf)[0]
        return noise, cost

    def _sampled(self, x, ref, w_p, wind, prior, ar_scale):
        """`_sampled_in_c` on the planner's own arrays, its costs `costs`'s: the card's, or any other shape's."""
        xp, k, h = self.xp, self.k, self.h
        white = self.rng.standard_normal((k, h, 4))
        for n in range(1, h):     # a manoeuvre, not a buzz: noise correlated along the horizon
            white[:, n] = self.ar * white[:, n - 1] + ar_scale * white[:, n]
        u = xp.clip(self.nominal[None] + white * self.sigma, self.lo, self.hi)
        if prior is not None:
            u[0] = xp.clip(xp.asarray(prior, dtype=xp.float64), self.lo, self.hi)
        return u - self.nominal[None], self.costs(x, u, ref, w_p, wind)

    def solve(self, x, ref, w_p, wind=(0.0, 0.0, 0.0), prior=None):
        """The controls for now at `x` (`observed`), asked `ref` (h, REF) at its steps; `prior`,
        a law's controls, weighed beside the samples, held over the horizon."""
        xp, k = self.xp, self.k
        ar_scale = math.sqrt(max(0.0, 1.0 - self.ar ** 2))
        laid = self._laid_for_c(x, ref, wind)
        noise, cost = (self._sampled(x, ref, w_p, wind, prior, ar_scale) if laid is None
                       else self._sampled_in_c(laid, x, w_p, prior, ar_scale))
        if not xp.isfinite(cost).all():
            cost = xp.where(xp.isfinite(cost), cost, COST_CAP)
        c_min = float(cost.min())
        gap = cost - c_min
        idx = min(k - 1, max(1, int(self.share * k)))
        lam = max(1e-6, float(xp.partition(gap, idx)[idx]))    # a share of them weighs
        weight = xp.exp(-gap / lam)
        w_sum = float(weight.sum())
        if w_sum > 0.0 and math.isfinite(w_sum):
            self.nominal = self.nominal + (weight[:, None, None] * noise).sum(0) / w_sum
        out = self.nominal[0].copy()
        self.nominal = xp.concatenate((self.nominal[1:], self.nominal[-1:]))
        self.cost = c_min
        return [float(a) for a in (out.get() if hasattr(out, 'get') else out)]


def reference(mpc, law, row, r_des, rest):
    """(h, REF): the law's spot carried on at its speed, the row's height over `rest`, the belly and
    the nose of the law's attitude `r_des`; the tail's lowest point at SKIM_M by the row's `skim`
    (0-1), the height and the nose let go as much: a skim's nose its own, its brake's the law's."""
    import numpy as np
    tau = mpc.dt * np.arange(1, mpc.h + 1)
    (x, z), (vx, vz) = law['spot'], law['speed']
    ref = np.zeros((mpc.h, REF))
    ref[:, PLACE], ref[:, PLACE + 1], ref[:, PLACE + 2] = x + vx * tau, rest + max(0.0, row['height']), z + vz * tau
    ref[:, SPEED], ref[:, SPEED + 2] = vx, vz
    ref[:, BELLY:BELLY + 3] = [r_des[a][2] for a in range(3)]
    ref[:, NOSE:NOSE + 3] = [r_des[a][1] for a in range(3)]
    skims = min(1.0, max(0.0, row.get('skim', 0.0)))
    ref[:, W_BELLY], ref[:, W_NOSE], ref[:, SKIM], ref[:, W_SKIM] = (
        MPC['ref_w_belly'], MPC['ref_w_nose_base'] - MPC['ref_w_nose_skim'] * skims, SKIM_M, skims)
    ref[:, W_HEIGHT] = 1.0 - MPC['ref_w_height_skim'] * skims
    return ref


def blended(core, law, row, state, r_des, speeds, dt, *, law_u):
    """The controls `core` flies `row` with: the law's `law_u` and the planner's mixed by the row's
    `plan`, 0 the law's alone."""
    plan = row.get('plan', 0.0)
    if plan <= 0.0:     # the law's alone: no solve
        core.mpc_on = False
        return law_u
    u = flown(core, law, row, state, r_des, speeds, dt, law_u=law_u)
    core.mpc_on = True
    return tuple((1.0 - plan) * a + plan * b for a, b in zip(law_u, u))


def flown(core, law, row, state, r_des, speeds, dt, *, law_u):
    """The controls `core` flies `row` with now on its planner: solved each of the planner's
    steps, held between; taken over from the law's controls `law_u` as its first nominal."""
    mpc = getattr(core, 'mpc', None)
    if mpc is None:
        from machine.aircraft import aerobat
        mpc = core.mpc = Mppi(aerobat)
    if not getattr(core, 'mpc_on', False):
        mpc.nominal[:] = mpc.xp.asarray(law_u)
        core.mpc_wait, core.mpc_u = 0.0, list(law_u)
    core.mpc_wait -= dt
    if core.mpc_wait <= 0.0:
        from machine.aircraft import aerobat
        core.mpc_wait += mpc.dt
        core.mpc_u = mpc.solve(observed(state), reference(mpc, law, row, r_des, aerobat.SKID_M + aerobat.FOOT_M),
                               speeds[0], core.wind, law_u)
    return core.mpc_u
