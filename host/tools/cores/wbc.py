"""wbc/ through ctypes: the robot's poses, Jacobians, mass matrix and bias on the static model.

The chain the firmware runs, on the arrays `tools.cores.model` writes; one library a process.
"""
import ctypes
import functools
from typing import Any

import numpy as np

from tools.cores.build import cached, is_built
from machine import blas
from machine.texts import ortho
from machine.stack.wbc import MU
from tools.cores.model import built, named, rotation
from tools.cores import quick
from tools.cores.wbc_sources import FLAGS, INCLUDES, SOURCES
from tools.cores import wbc_types as _types

DRIVEN, N, define = _types.DRIVEN, _types.N, _types.define
Ask, Contacts, Drives, Heat, OrthoRow, Out, World = (
    _types.Ask, _types.Contacts, _types.Drives, _types.Heat, _types.OrthoRow, _types.Out, _types.World)

_d, _i, _vp = ctypes.c_double, ctypes.c_int, ctypes.c_void_p


def plain(a):
    """`a`, a ctypes field's numpy view, in numpy's own dtype: as_array's is equal but another
    instance, and numpy copies an array of it where one of its own is asked."""
    return a.view(np.dtype(a.dtype.char))


#: The address of an ndarray's first element: read by the quick extension where it is built (`quick.data`, one C
#: call), else off its object through ctypes (`arrays.address`) - the same pointer. Through ctypes, a ctypes object
#: made each, the robot's pointers' 27 reads a pass of its world were 2.4% of it.
address = quick.addressing()


#: `a`'s address for a struct's pointer, `a` contiguous and of `dtype` (`quick.pointing`: checked and read at once).
pointer = quick.pointing()

#: The fields each of a pass's layout checks names, in its C's order (wbc_pass_laid.c).
PASS_LAID = {'contacts': ('sole_side', 'insole', 'foot', 'skin'), 'drives': ('knee', 'cervical', 'joints', 'act', 'y', 'bus'),
             'tick': ('st', 'out', 'a'), 'tapped': ('own', 'place', 'frame', 'force', 'friction', 'slips')}


def held(what, check, names, *args):
    """`what`'s layout held once as it is laid by its C's `check` of `args` (a wbh_*_laid; a pass never looks): a
    ValueError naming the first of its `names` that reads past what it indexes."""
    bad = check(*args)
    if bad:
        raise ValueError('%s lays its %s past what it indexes' % (what, names[bad - 1]))


def ask_of(ask, a=None):
    """An `Ask` from `machine.stack.wbc.step`'s dict: stance, com_acc, turns - none asked, all zeros
    -, swing, fold, posture, derate, wep, kdot; `machine.stack.wrench.step`'s settle, edge, strides and mu."""
    if a is None:
        a = Ask()
    else:
        ctypes.memset(ctypes.byref(a), 0, ctypes.sizeof(a))
    st = ask['stance']
    a.stance[0], a.stance[1] = int(bool(st[0])), int(bool(st[1]))
    for k, turn in enumerate(ask['turns']):
        a.turn[k][:] = turn
    a.com_acc[:] = ask['com_acc']
    swing = ask.get('swing')
    if swing:
        for k, (at, speed, acc, quat) in swing.items():
            a.swing[k] = 1
            a.swing_at[k][:] = at
            a.swing_speed[k][:] = speed
            a.swing_acc[k][:] = acc
            a.swing_quat[k][:] = quat
    fold = ask.get('fold')
    if fold:
        for k, (knee, rate, acc) in fold.items():
            a.fold[k], a.fold_knee[k], a.fold_rate[k], a.fold_acc[k] = 1, knee, rate, acc
    a.knee_rate[:] = ask.get('knee_rate', (0.0, 0.0))
    np.ctypeslib.as_array(a.posture)[:] = ask['posture']
    np.ctypeslib.as_array(a.derate)[:] = ask.get('derate', 1.0)
    a.wep = int(bool(ask.get('wep', False)))
    kdot = ask.get('kdot')
    if kdot is not None:
        a.kdot_given = 1
        a.kdot[:] = kdot
    settle = ask.get('settle')
    if settle is not None:
        for k, row in enumerate(settle):
            a.settle[k][:] = row
    edge = ask.get('edge')
    if edge is not None:
        a.edge[0], a.edge[1] = float(edge[0]), float(edge[1])
    a.strides = float(ask.get('strides', 0.0))
    mu = ask.get('mu')
    if mu is None:
        a.mu[0] = a.mu[1] = MU
    else:
        a.mu[0], a.mu[1] = float(mu[0]), float(mu[1])
    np.ctypeslib.as_array(a.lo)[:] = ask.get('lo', -np.inf)
    np.ctypeslib.as_array(a.hi)[:] = ask.get('hi', np.inf)
    a.hold = float(ask.get('hold', 1.0))
    return a


def _typed_solver(lib):
    """The harness's body's, stack's and wrench solver's calls typed."""
    d, i = ctypes.c_double, ctypes.c_int
    dp, u32p, fp = ctypes.POINTER(d), ctypes.POINTER(ctypes.c_uint32), ctypes.POINTER(ctypes.c_float)
    lib.wbh_links.restype = i
    lib.wbh_n.restype = i
    lib.wbh_name.restype = ctypes.c_char_p
    lib.wbh_name.argtypes = [i]
    lib.wbh_parent.restype = i
    lib.wbh_parent.argtypes = [i]
    lib.wbh_pose.argtypes = [dp, dp, dp]
    lib.wbh_mass.argtypes = [dp]
    lib.wbh_bias.argtypes = [dp, dp]
    lib.wbh_point.argtypes = [i, dp, dp]
    lib.wbh_jacobian.argtypes = [i, dp, dp]
    lib.wbh_com.argtypes = [dp, dp]
    lib.wbh_drift.argtypes = [i, dp, dp]
    lib.wbh_momentum.argtypes = [dp, dp]
    lib.wbh_seconds.restype = d
    lib.wbh_seconds.argtypes = [dp, dp, dp, i, i, i]
    lib.wbh_stack_init.argtypes = []
    lib.wbh_stack.argtypes = [dp, dp, dp, ctypes.POINTER(Ask), ctypes.POINTER(Out)]
    lib.wbh_stack_seconds.restype = d
    lib.wbh_stack_seconds.argtypes = [dp, dp, dp, ctypes.POINTER(Ask), i]
    lib.wbh_wrench_init.argtypes = []
    lib.wbh_wrench.argtypes = [dp, dp, dp, ctypes.POINTER(Ask), ctypes.POINTER(Out)]
    lib.wbh_wrench_seconds.restype = d
    lib.wbh_wrench_seconds.argtypes = [dp, dp, dp, ctypes.POINTER(Ask), i]
    lib.wbh_ortho_row_size.restype = i
    lib.wbh_ortho_row_size.argtypes = []
    lib.wbh_ortho_row.argtypes = [ctypes.c_void_p, u32p, fp]


def _typed_passes(lib):
    """The calls of a pass of the robot's world typed (wbc_pass.h)."""
    d, i = ctypes.c_double, ctypes.c_int
    lib.wbh_pass_drives.argtypes = [ctypes.POINTER(Drives), d, d, d, d, d, d, i, i]
    lib.wbh_pass_ctrl.argtypes = [ctypes.POINTER(World), d, _vp, _vp]
    lib.wbh_pass_motor.argtypes = [ctypes.POINTER(World), d]
    lib.wbh_pass_metered.argtypes = [ctypes.POINTER(World), _vp, d]
    lib.wbh_pass_felt.argtypes = [ctypes.POINTER(World), _vp, i, i, i, i, i, i]
    lib.wbh_pass_contacts.argtypes = [ctypes.POINTER(Contacts), i, _vp, _vp, _vp]
    lib.wbh_world_contacted.argtypes, lib.wbh_world_contacted.restype = [_vp, ctypes.POINTER(Contacts)], i
    lib.wbh_pass_tapped.argtypes, lib.wbh_pass_tapped.restype = [ctypes.POINTER(Contacts), i] + [_vp] * 4 + [i, i, _vp], i
    lib.wbh_pass_sensed.argtypes = [ctypes.POINTER(Contacts), _vp] + [i] * 8
    lib.wbh_pass_contacts_laid.argtypes = [ctypes.POINTER(Contacts)]
    lib.wbh_pass_drives_laid.argtypes = [ctypes.POINTER(Drives), i, i, i]
    lib.wbh_pass_tick_laid.argtypes, lib.wbh_pass_tapped_laid.argtypes = [_vp, i, i, i], [_vp, i]
    lib.wbh_pass_heat_load.argtypes = [ctypes.POINTER(Heat), _vp, _vp]
    lib.wbh_pass_heat.argtypes = [ctypes.POINTER(Heat), d, _vp, _vp, i]
    lib.wbh_pass_heat_peak.argtypes = [ctypes.POINTER(Heat), _vp]
    lib.wbh_pass_drawn.argtypes = [ctypes.POINTER(World), _vp, _vp, _vp, _vp, _vp, _vp, d, d]
    lib.wbh_pass_drawn.restype = d
    lib.wbh_pass_hem.argtypes = [i, d] + [_vp] * 9
    lib.wbh_pass_paired.argtypes, lib.wbh_pass_paired.restype = [_vp, _vp, ctypes.c_ssize_t, i, _vp, _vp, ctypes.c_double], i
    lib.wbh_pass_averaged.argtypes = [ctypes.POINTER(World), d, _vp, _vp]
    lib.wbh_pass_hem.restype = None


def _typed_bus(lib):
    """The simulated buses' and the shared rows' calls typed."""
    d, i = ctypes.c_double, ctypes.c_int
    lib.wbh_sil_init.argtypes = [ctypes.POINTER(World), i, _vp, _vp]
    lib.wbh_sil_drive.argtypes = [ctypes.POINTER(World), i, _vp, _vp, _vp, _vp, _vp]
    lib.wbh_sil_stats.argtypes = [i, _vp, _vp]
    lib.wbh_sil_noise.argtypes, lib.wbh_sil_burst.argtypes, lib.wbh_sil_off.argtypes = [d, i], [i, i], [_vp]
    lib.wbh_sil_stalest.argtypes, lib.wbh_sil_stalest.restype = [_vp], i
    lib.wbh_sil_line.argtypes = [i] + [d] * 15
    lib.wbh_sil_couple.argtypes = [_vp, i, d, d, d]
    lib.wbh_sil_terminate.argtypes = [i, d]
    lib.wbh_sil_health.argtypes = [i, _vp]
    lib.wbh_sil_wire.argtypes, lib.wbh_sil_wire.restype = [i, _vp, i, _vp], i
    lib.wbh_rcu_at.argtypes, lib.wbh_rcu_at.restype = [_vp, i, i], ctypes.c_longlong
    lib.wbh_rcu_tap.argtypes, lib.wbh_rcu_tap.restype = [_vp, i, _vp, i], i
    lib.wbh_rcu_taken.argtypes, lib.wbh_rcu_taken.restype = [_vp, _vp, _vp], ctypes.c_longlong
    lib.wbh_rcu_published.argtypes, lib.wbh_rcu_published.restype = [_vp, _vp, ctypes.c_longlong], ctypes.c_longlong
    lib.wbh_soa_offsets.argtypes, lib.wbh_soa_offsets.restype = [_vp], None
    lib.wbh_soa_biquad.argtypes, lib.wbh_soa_biquad.restype = [_vp, i, _vp, _vp, i], None


def typed(lib):
    """`lib`'s harness calls typed; `lib` back."""
    from tools.cores import gmo
    lib.wbh_world_size.restype = ctypes.c_int
    if lib.wbh_world_size() != ctypes.sizeof(World):
        raise ValueError('wbc_world_t is %d bytes, its mirror %d' % (lib.wbh_world_size(), ctypes.sizeof(World)))
    for part in (_typed_solver, _typed_passes, _typed_bus, gmo.typed):
        part(lib)
    for name in ('wbh_pass_drives', 'wbh_pass_ctrl', 'wbh_pass_motor', 'wbh_pass_metered', 'wbh_pass_averaged', 'wbh_pass_felt',
                 'wbh_pass_contacts', 'wbh_pass_sensed', 'wbh_pass_heat_load', 'wbh_pass_heat',
                 'wbh_pass_heat_peak', 'wbh_sil_init', 'wbh_sil_drive', 'wbh_sil_stats',
                 'wbh_sil_line', 'wbh_sil_couple', 'wbh_sil_terminate', 'wbh_sil_health'):
        getattr(lib, name).restype = None
    return lib


def current() -> bool:
    """Whether the `wbc` C11 shared library is already loaded or compiled on disk."""
    if library.cache_info().currsize > 0:
        return True
    sources = built(SOURCES)
    return is_built(sources, INCLUDES, named('wbc', sources), FLAGS)


def ensure():
    """Compile and load the `wbc` C11 shared library."""
    return library()


@functools.lru_cache(maxsize=None)
def library():
    """The core built once a process for its sources' bytes, its model the robot's build's (`model.built`)."""
    sources = built(SOURCES)
    return typed(ctypes.CDLL(cached(sources, INCLUDES, named('wbc', sources), FLAGS)[0]))


def _arr(a):
    return np.ascontiguousarray(a, dtype=np.float64)


def _ptr(a):
    return a.ctypes.data_as(ctypes.POINTER(ctypes.c_double))


class Core:

    """The chain behind its harness: one body, posed, then asked."""

    def __init__(self, lib=None):
        self.lib = lib or library()
        self.lib.wbh_stack_init()
        self.lib.wbh_wrench_init()
        self.links, self.n = int(self.lib.wbh_links()), int(self.lib.wbh_n())
        self.names = [self.lib.wbh_name(k).decode() for k in range(self.links)]
        self.parent = [int(self.lib.wbh_parent(k)) for k in range(self.links)]
        self._ask, self._out = Ask(), Out()
        #: The step's inputs laid once (`wrench_laid`): the pelvis's frame, the hinges, u.
        self.in_base, self.in_q, self.in_u = np.empty(12), np.empty(self.n - 6), np.empty(self.n)
        self._pb, self._pq, self._pu = _ptr(self.in_base), _ptr(self.in_q), _ptr(self.in_u)

    def reset(self):
        """The loop's memory cleared: the loads WEP is granted on, the warm set."""
        self.lib.wbh_stack_init()

    def ortho_row_size(self):
        """sizeof(ortho_row_t), bytes."""
        return int(self.lib.wbh_ortho_row_size())

    def ortho_row(self, wire):
        """(id, at, blend, flags, p) unpacked by `ortho_row_t` in C from `wire`."""
        head = np.zeros(4, dtype=np.uint32)
        p = np.zeros(ortho.P, dtype=np.float32)
        self.lib.wbh_ortho_row(
            ctypes.c_char_p(bytes(wire)),
            head.ctypes.data_as(ctypes.POINTER(ctypes.c_uint32)),
            p.ctypes.data_as(ctypes.POINTER(ctypes.c_float)))
        return int(head[0]), int(head[1]), int(head[2]), int(head[3]), p

    def pose(self, base, q):
        """Every link's frame in the world, (links, 12): R by rows, then p. `base` the pelvis's
        the same way, `q` the hinges' rad."""
        base, q, out = _arr(base), _arr(q), np.zeros((self.links, 12))
        self.lib.wbh_pose(_ptr(base), _ptr(q), _ptr(out))
        return out

    def mass(self):
        """The mass matrix at the pose, (n, n)."""
        out = np.zeros((self.n, self.n))
        self.lib.wbh_mass(_ptr(out))
        return out

    def bias(self, u):
        """C u + g at the pose, (n,); u the pelvis's twist (w, v) in its frame, then rad/s."""
        u, out = _arr(u), np.zeros(self.n)
        self.lib.wbh_bias(_ptr(u), _ptr(out))
        return out

    def point(self, link, r):
        """A point r of `link` in the world."""
        r, out = _arr(r), np.zeros(3)
        self.lib.wbh_point(link, _ptr(r), _ptr(out))
        return out

    def jacobian(self, link, r):
        """The point's Jacobian over u in the world, (6, n): rows w, then v."""
        r, out = _arr(r), np.zeros((6, self.n))
        self.lib.wbh_jacobian(link, _ptr(r), _ptr(out))
        return out

    def com(self):
        """The robot's centre of mass in the world and its Jacobian over u, ((3,), (3, n))."""
        com, j = np.zeros(3), np.zeros((3, self.n))
        self.lib.wbh_com(_ptr(com), _ptr(j))
        return com, j

    def drift(self, link, r):
        """The point's J-dot u in the world, (6,): rows w, then v; after `bias`."""
        r, out = _arr(r), np.zeros(6)
        self.lib.wbh_drift(link, _ptr(r), _ptr(out))
        return out

    def momentum(self, com):
        """The robot's angular momentum about `com`, world, (3,); after `mass` and `bias`."""
        com, out = _arr(com), np.zeros(3)
        self.lib.wbh_momentum(_ptr(com), _ptr(out))
        return out

    def seconds(self, base, q, u, a, b, reps=1000):
        """Seconds a step on this host: the pose, M, the bias, links a's and b's Jacobians."""
        base, q, u = _arr(base), _arr(q), _arr(u)
        return float(self.lib.wbh_seconds(_ptr(base), _ptr(q), _ptr(u), a, b, reps))

    def stack(self, base, q, u, ask) -> dict[str, Any]:
        """One tick of the loop for `ask` (`machine.stack.wbc.step`'s dict): {tau, udot, wrench, bears,
        held, passes, over, load, jeff}, udot in u's order."""
        base, q, u, out = _arr(base), _arr(q), _arr(u), self._out
        self.lib.wbh_stack(_ptr(base), _ptr(q), _ptr(u), ctypes.byref(ask_of(ask, self._ask)), ctypes.byref(out))
        return {'tau': np.ctypeslib.as_array(out.tau).copy(),
                'udot': np.ctypeslib.as_array(out.udot).copy(),
                'wrench': np.ctypeslib.as_array(out.wrench).copy(),
                'bears': [float(out.bears[0]), float(out.bears[1])],
                'held': int(out.held), 'passes': int(out.passes), 'guarded': list(out.guarded),
                'ids': [i for i in out.ids if i >= 0], 'residual': float(out.residual),
                'alpha': list(out.alpha),
                'over': np.ctypeslib.as_array(out.over).astype(bool),
                'load': np.ctypeslib.as_array(out.load).copy(),
                'jeff': np.ctypeslib.as_array(out.jeff).copy(),
                'force': np.ctypeslib.as_array(out.force).reshape(2, 4, 3).copy(),
                'stuck': int(out.stuck), 'clipped': list(out.clipped)}

    def wrench(self, base, q, u, ask):
        """One tick of the step without an active set (wbc_wrench.c) for `ask`
        (`machine.stack.wrench.step`'s dict): {tau, udot, wrench, bears, over, load, scale}."""
        self.in_base[:], self.in_q[:], self.in_u[:] = base, q, u
        return self.wrench_laid(ask)

    def wrench_laid(self, ask) -> dict[str, Any]:
        """The tick on `in_base`, `in_q` and `in_u` as the caller filled them."""
        out = self._out
        self.lib.wbh_wrench(self._pb, self._pq, self._pu, ctypes.byref(ask_of(ask, self._ask)), ctypes.byref(out))
        return {'tau': np.ctypeslib.as_array(out.tau).copy(),
                'udot': np.ctypeslib.as_array(out.udot).copy(),
                'wrench': np.ctypeslib.as_array(out.wrench).copy(),
                'bears': [float(out.bears[0]), float(out.bears[1])],
                'over': np.ctypeslib.as_array(out.over).astype(bool),
                'load': np.ctypeslib.as_array(out.load).copy(),
                'scale': float(out.alpha[0]),
                's0': float(out.alpha[1])}

    def wrench_seconds(self, base, q, u, ask, reps=2000):
        """Seconds a tick of it on this host."""
        base, q, u = _arr(base), _arr(q), _arr(u)
        return float(self.lib.wbh_wrench_seconds(_ptr(base), _ptr(q), _ptr(u),
                                                 ctypes.byref(ask_of(ask, self._ask)), reps))

    def stack_seconds(self, base, q, u, ask, reps=200):
        """Seconds a tick of the loop on this host."""
        base, q, u = _arr(base), _arr(q), _arr(u)
        return float(self.lib.wbh_stack_seconds(_ptr(base), _ptr(q), _ptr(u),
                                                ctypes.byref(ask_of(ask, self._ask)), reps))


def state_of(b):
    """(base, q, u, T) of the robot's `wbc.Body` as its MjData stands: the pelvis's frame, the hinges'
    rad, u with the pelvis's twist in its own frame; T taking u to MuJoCo's qvel."""
    qpos, qvel, n = b.d.qpos, b.d.qvel, b.n
    R = rotation(qpos[3:7])
    T = np.eye(n)
    T[:3, :3], T[:3, 3:6], T[3:6, :3], T[3:6, 3:6] = 0.0, R, np.eye(3), 0.0
    u, base = np.empty(n), np.empty(12)
    u[:3], u[3:6], u[6:] = qvel[3:6], blas.mm(R.T, qvel[:3]), qvel[6:n]
    base[:9], base[9:] = R.ravel(), qpos[:3]
    return base, qpos[7:7 + n - 6].copy(), u, T


@functools.lru_cache(maxsize=None)
def shared():
    """The one `Core` a process shares: a `Core()` clears the loop's memory - the loads WEP is
    granted on, the warm set - so a core a tick had neither."""
    return Core()


def stack_step(b, s, ask, core=None):
    """`machine.stack.wbc.step`'s answer from the loop in C, on the robot's `wbc.Body` as `sense` left it:
    {tau, qacc (MuJoCo's qvel order), bears, cop, over, slack, held, passes, wrench, load,
    jeff}; `held` the rows held at a bound this tick, `passes` the solves after the first."""
    core = core or shared()
    base, q, u, T = state_of(b)
    out = core.stack(base, q, u, ask)
    dT_u = np.zeros(b.n)
    dT_u[:3] = blas.mm(T[:3, 3:6], np.cross(u[:3], u[3:6]))
    cop = []
    for k in (0, 1):
        if ask['stance'][k]:
            m, f = out['wrench'][k][:3], out['wrench'][k][3:]
            cop.append(np.array([m[2] / f[1], -m[0] / f[1]]) if f[1] > 1e-6 else None)
    return {'tau': out['tau'], 'qacc': blas.mm(T, out['udot']) + dT_u, 'bears': out['bears'], 'cop': cop,
            'over': out['over'], 'slack': [], 'held': out['held'], 'passes': out['passes'],
            'guarded': out['guarded'], 'ids': out['ids'], 'residual': out['residual'],
            'alpha': out['alpha'], 'force': out['force'], 'stuck': out['stuck'],
            'clipped': out['clipped'],
            'wrench': out['wrench'], 'load': out['load']}


def wrench_step(b, s, ask, core=None):
    """`machine.stack.wrench.step`'s answer from wbc_wrench.c, on the robot's `wbc.Body` as `sense` left it:
    {tau, qacc (MuJoCo's qvel order), bears, cop, over, slack, held, scale, borne}."""
    core = core or shared()
    qpos, qvel, n = b.d.qpos, b.d.qvel, b.n
    R = rotation(qpos[3:7])
    base, u = core.in_base, core.in_u
    base[:9], base[9:] = R.ravel(), qpos[:3]
    u[:3], u[3:6], u[6:] = qvel[3:6], blas.mm(R.T, qvel[:3]), qvel[6:n]
    core.in_q[:] = qpos[7:7 + n - 6]
    out = core.wrench_laid(ask)
    udot = out['udot']
    qacc = udot.copy()
    w0, w1, w2, v0, v1, v2 = u[:6].tolist()
    s0 = out['s0']
    qacc[:3] = blas.mm(R, udot[3:6] + s0 * np.array([w1 * v2 - w2 * v1, w2 * v0 - w0 * v2, w0 * v1 - w1 * v0]))
    qacc[3:6] = udot[:3]
    cop = []
    for k in (0, 1):
        if ask['stance'][k]:
            ml, fy = blas.mm(s['feet'][k]['R'].T, out['wrench'][k][:3]), float(out['wrench'][k][4])
            cop.append(np.array([ml[2], -ml[0]]) / fy if fy > 1e-6 else None)
    b.load = out['load']
    return {'tau': out['tau'], 'qacc': qacc, 'bears': out['bears'], 'cop': cop,
            'over': out['over'], 'slack': [], 'held': (), 'scale': out['scale'],
            'borne': np.zeros((0, 3))}

