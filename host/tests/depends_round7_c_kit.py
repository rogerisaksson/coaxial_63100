"""Round-7 checks of the C cores and their glue: references held, working sets, bounds and halves."""
import ctypes
import itertools
import math
import os
import sys
import tempfile
import types

import numpy as np

#: A scratch buffer's first value in these checks: a kernel that refuses its sizes leaves every one in place.
KEPT = -7
#: A height whose four dots a cell, taken in a 32-bit `int`, come to 4: 4 * (2**30 + 1) = 2**32 + 4.
WRAP_H = 2 ** 30 + 1
#: The hum's shear and a chroma at the degauss grid's first row exactly halfway: a brownout 1.15 times
#: sin(pi / 2) is 2.5, as is a wave of 2.5 / 255 times 255.
HALF_BROWNOUT, HALF_ENV = 2.5 / 1.15, 2.5 / 255.0
#: The degauss grid's sweep, its twin against its C: heights, waves, envelopes, brownouts past and under each of its
#: thresholds, hum phases from -1 to some 145 turns, H-sync lock-ins - 3375 grids, a row each its own case.
SWEEP = ((8, 25, 61), (0.0, 0.13, 0.5, 0.77, 1.0), (0.0, 0.35, 1.0), (0.0, 0.2, 0.5, 0.7, 0.95),
         (-3.3, 0.0, 1.7, 40.0, 913.2), (0.0, 0.4, 1.0))


def _check_glue_balanced(report, q):
    """C1: the glue's values, each made once the one before it is, are its reference's, every count kept."""
    from depends_round6_glue_kit import _same
    from machine.law import modal, schema
    from machine.moves import emancipation
    from tools.cores import quick, quick_law
    fr, y, bend = np.zeros(modal.FRAME), np.zeros(modal.SENSED), np.array([0.0, 0.5, 0.25, 0.0])
    fr[modal.ROT] = np.eye(3).ravel()

    def pitched(_y, _rot):
        return np.array([0.0, -1.0])

    given = quick_law.given_laid({'pitched': pitched}, (1, 2), bend, fr, pitched)
    posed = (np.arange(6.0).reshape(2, 3), np.arange(4.0), np.ones((2, 4)), np.ones((2, 4)))
    a = np.zeros(modal.ASK)
    a[modal.TURNED], a[modal.BORNE], a[modal.FL0] = 1.0, 0.5, 1.0
    f0, f1, obs = np.arange(12.0).reshape(4, 3), np.arange(12.0, 24.0).reshape(4, 3), np.zeros((1, 3))
    plan, iota, d = np.zeros((0, 4), dtype=np.int32), np.array([0.5, 0.0]), np.zeros(len(schema.THRESH))
    thresh = np.ascontiguousarray(schema.THRESH, dtype=np.float64)

    def shield(dd, *_rest):
        return np.ones(len(dd)), -np.ones(len(dd))

    calls = (lambda: q.given(given.ctx, a, y, *posed, 1, 2, bend, fr, pitched),
             lambda: q.held(9.0, 9.0, 1.0, iota, np.zeros(5), plan, np.zeros(1), obs, f0, f1, np.empty((8, 3)),
                            float(a[modal.STRIDES]), 0.5, quick.MISS),
             lambda: q.shielded(d, np.zeros((len(d), 4)), np.eye(4), np.zeros(4), np.zeros(4), np.arange(6.0), 48.0,
                                np.arange(4), thresh, shield, quick.MISS))
    refs = (modal.given(a, y, posed, (1, 2), bend, fr, pitched),
            emancipation.held({'emancipation': {'iota': iota}, 'observer': {'latched': np.zeros(5), 'points': obs},
                               'a': a}, {'feet': [{'pts': f0}, {'pts': f1}]}, (True, True), 0.5),
            schema.shielded(types.SimpleNamespace(act=np.arange(4)), {'d': d, 'J': np.zeros((len(d), 4))},
                            {'M': np.eye(4), 'v': np.zeros(4), 'q': np.zeros(4)}, {'posture': np.arange(6.0)}, 48.0,
                            shield))
    same = [_same(call(), ref) for call, ref in zip(calls, refs)]
    held = posed + (a, y, bend, fr, iota, f0, f1, d, thresh)
    before = [sys.getrefcount(x) for x in held]
    for call in calls * 16:
        call()
    after = [sys.getrefcount(x) for x in held]
    report.check("the glue's given, held and shielded, made a value at a time, are their reference's and keep every "
                 "input's count", all(same) and before == after, (same, [b - k for b, k in zip(before, after)]))


def _check_release_asked(report, q):
    """The gated part called in C as its reference calls it: asked to let a leg go, the pass handed it nine values by
    place where it takes seven, and no walk asks one - the chair's on an arm runner did."""
    from depends_round6_glue_kit import _scene, _stepped
    from machine.moves import emancipation

    def stood(s, _obs, _told, _floor, _legs, _loads, _on):
        pts = np.concatenate([f['sole'][None, ::2] for f in s['feet']])
        return pts, np.zeros(2), np.eye(2)
    got = []
    for scene in (_scene(q), _scene(None)):
        scene[0].update(em_supports=stood, observer=None)
        stub = scene[0]['em_asked']

        def asked(*a, stub=stub):
            kept, _iota, om, xi = stub(*a)
            return kept, np.array([1.0, 0.0]), om, xi
        scene[0]['em_asked'] = asked
        from tools.cores import quick_glue
        quick_glue.glue_laid(scene[0], scene[0]['seen'])
        got.append(_stepped(scene)[3])
    fast, slow = got
    report.check("emancipation.step in C hands the gated part a leg's release as its reference does",
                 fast is not None and slow is not None and np.array_equal(fast['eta'], slow['eta'])
                 and fast['support'] is not None and len(fast['parts']) == len(slow['parts']) == 5
                 and callable(emancipation.gated), (fast, slow))


def _check_working(report, q):
    """C2: the gated part asked every pass in C as its reference asks it: a release ended, its working set's 0."""
    from depends_round6_glue_kit import _scene
    from tools.cores import quick
    fast, slow = _scene(q), _scene(None)
    for g, s, out, told in (fast, slow):
        g['working'] = {'emancipation.gated': 1}
        g['em_step'](g, s, out, told, 0.001)
    took = fast[0]['seen'].got
    report.check("emancipation.step in C lays the gated part's working set as its reference: 0 once nothing is asked",
                 fast[0]['working'] == slow[0]['working'] == {'emancipation.gated': 0}
                 and len(took) == 1 and took[0] is not quick.MISS, (fast[0]['working'], slow[0]['working']))


def _check_rest_laid(report):
    """The glue's em_settled and melt_step ask their composed parts every pass, as C2's step asks its gate: at rest
    each lays its working set's 0 (`emancipation.counterweighted`, `melt.step`), its value its rest's."""
    from depends_round6_glue_kit import _scene
    from machine.law import latent
    from tools.cores import quick_glue
    g, s, _out, told = _scene(None)
    g.update(emancipation={'iota': np.zeros(2)}, told=told, settling=lambda acc, *_rest: acc,
             observer={'soled': None, 'row': None, 'latch_of': None, 'points': None})
    quick_glue.loop_laid(g, None)
    g['working'] = {'emancipation.counterweighted': 1, 'melt.step': 1}
    acc = g['em_settled'](g, np.array([0.0, 1.0, 0.0]), s)
    g['melt_step'](g, np.zeros(latent.OUT), np.zeros(len(told)), np.zeros(len(told)), 0.001)
    report.check("the glue's em_settled and melt_step lay their parts' working set's 0 at rest, valued as their rest",
                 g['working'] == {'emancipation.counterweighted': 0, 'melt.step': 0}
                 and acc.tolist() == [0.0, 1.0, 0.0], (g['working'], acc))


def _check_degauss_twin(report):
    """G: the degauss grid's Python twin computes what its C does, bit for bit, over SWEEP: its sine `rr_fast_sin`'s
    own - math.sin's, 0.0011 apart, rounded rows and crossed thresholds otherwise."""
    from terminal.ui import crt_coil
    from tools.cores import raster_retro
    name = "the degauss grid's Python twin is its C, bit for bit, over a sweep of its inputs"
    if raster_retro.crt_degauss_grid(8, 20, 0.0, 0.5, 0.5, 0.0, 0.5) is None:
        report.check(name, True, 'no C compiler')
        return
    apart, cases = [], list(itertools.product(*SWEEP))
    for height, u, env, brownout, hum, hsync in cases:
        c_grid = raster_retro.crt_degauss_grid(height, 30, u, env, brownout, hum, hsync)
        if list(c_grid or ()) != list(crt_coil.grid_py(height, 30, u, env, brownout, hum, hsync)):
            apart.append((height, u, env, brownout, hum, hsync))
    report.check(name, not apart, '%d of %d grids apart: %s' % (len(apart), len(cases), apart[:3]))


def _check_clusters_held(report):
    """C3: the phosphor scan holds each cluster while Python runs, and reads a list shortened meanwhile to its end."""
    from tools.cores import raster_tty
    scan = raster_tty.scan()
    if scan is None:
        report.check('the scan holds each cluster while Python runs', True, 'no quick extension')
        return
    lit = chr(0x2801)
    clusters, seen, gone = [(lit, 1), (lit, 1), (lit, 1), (lit, 1)], [], []

    class Trap:
        """A trail's key of the first lit cell's hash: compared, in Python, while that cell is laid."""

        def __hash__(self):
            return hash((0, 0))

        def __eq__(self, _other):
            if not seen:
                seen.append(sys.getrefcount(clusters[0]))
                gone.append(clusters.pop())        # kept alive: a stale read of it is a cell, never a crash
            return False

    before = sys.getrefcount(clusters[0])
    row = types.SimpleNamespace(segs=[(lit * 4 + '\u00e9', object(), None)], single=False, put={},
                                blank=lambda _c: True)     # a wide character: the scan reads its clusters
    trail = {Trap(): None}
    helps = (lambda _s: ((1, 2, 3), False), lambda *_a: None, lambda _t: False, len, lambda _t: clusters, 64, 'L', 'R')
    scan([row], bytearray(64), 8, None, trail, 64, False, 8, {}, helps)
    cells = sorted(k for k in trail if isinstance(k, tuple))
    report.check('the scan holds the cluster it reads while Python runs', seen == [before + 1], (before, seen))
    report.check('the scan reads a cluster list Python shortened meanwhile to its new end, as its twin does',
                 cells == [(0, 0), (0, 1), (0, 2)], cells)


def _check_wrappers(report):
    """C4: the raster wrappers hold matrices, vectors, sides and buffers to what their kernels read."""
    from tools.cores import raster, raster_board
    solid = (np.array([[0.0, 0.0, 0.0], [4.0, 0.0, 0.0], [0.0, 4.0, 0.0]]), np.array([[0, 1, 2]], dtype=np.int32),
             np.array([[0.0, 0.0, 1.0]]))
    cam = {'width': 16, 'height': 12, 'distance': 2.0, 'scale': 2.0, 'cx': 0.0, 'cy': 8.0, 'aspect': 1.0}
    eye, ux, uy, uz = np.eye(3), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)
    # short ones cut from longer buffers: the reads an unfixed kernel makes stay within memory
    flat, two = np.eye(3).ravel()[:4], np.array(ux)[:2]
    folded = raster_board.raster_folded(solid, eye, cam, 8, 3, None, 0.0)
    whole = (raster.triangles(solid, eye, cam), folded, raster_board.shadow_cast(solid, eye, ux, uy, uz, 8, 1.0))
    short = (raster.triangles(solid, flat, cam), raster_board.raster_folded(solid, flat, cam, 8, 3, None, 0.0),
             raster_board.raster_folded(solid, eye, cam, -1, -1, None, 0.0),
             raster_board.shadow_cast(solid, flat, ux, uy, uz, 8, 1.0),
             raster_board.shadow_cast(solid, eye, two, uy, uz, 8, 1.0),
             raster_board.shadow_cast(solid, eye, ux, uy, uz, -3, 1.0))
    report.check('a matrix of fewer than nine, a vector of fewer than three or a side under 0 is refused',
                 all(x is not None for x in whole) and all(x is None for x in short),
                 [x is None for x in whole + short])
    if folded is None:
        return
    depth, top, sun = folded[0], folded[1], folded[2]
    view = {'width': 8, 'height': 3, 'distance': 2.0, 'scale': 2.0, 'cx': 0.0, 'cy': 8.0}

    def shaded(m=eye, d=depth, art=None, shadow=None):
        return raster_board.shade_arrays(d, top, sun, view, m, 0.0, 1.0, floor_v=0.0, art=art, shadow=shadow, shadow_step=1.0, bias=0.0, planes=None)
    refused = (shaded(d=depth[:5]), shaded(m=flat), shaded(art=(None, 4, 4, np.zeros(16, dtype=np.int32)[:3])),
               shaded(shadow=(np.zeros(16)[:3], 4, 1.0, ux, uy, uz)))
    report.check('the shading refuses planes, a matrix, an art or a shadow map shorter than it reads',
                 shaded() is not None and refused == (None,) * 4, [x is None for x in refused])


def _check_cross_section(report):
    """C4: the cross-section's positions held to its dots; its seat refuses dots an `int` cannot count."""
    from tools.cores import raster_draw
    frame = types.SimpleNamespace(width=2, height=1, dots=None, owner=None, alpha=None, tally=[[None, None]])
    radii = types.SimpleNamespace(tooth_in=1.0, tooth_out=2.0, magnet_in=3.0, magnet_out=4.0, line=0.5)
    at = np.zeros(8, dtype=np.int32)
    seat = {'kind': np.full((2, 16), -1, dtype=np.int8), 'a': np.zeros((2, 16)), 'b': np.zeros((2, 16)),
            '_xc': at[:1], '_yc': at[:1]}
    short = raster_draw.csec_body(frame, seat, radii, 0.0, 12, 14, None, blur=0.0)
    seat['_xc'], seat['_yc'] = at[:2], at[:2]
    whole = raster_draw.csec_body(frame, seat, radii, 0.0, 12, 14, None, blur=0.0)
    report.check('the cross-section refuses positions fewer than its dots: none read past them',
                 short is False and whole is True, (short, whole))

    lib = raster_draw.library()
    if lib is None:
        return
    g11 = np.array([0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1e9])     # every sample on the bore's line
    kind, xy = np.full(8 * 16, KEPT, dtype=np.int8), np.full(16, KEPT, dtype=np.int32)
    ab = np.full(2 * 8 * 16, float(KEPT))
    laid = lib.rs_csec_seat(1, WRAP_H, g11.ctypes.data, kind.ctypes.data, ab.ctypes.data, ab[8 * 16:].ctypes.data,
                            xy.ctypes.data, xy[8:].ctypes.data)
    kept = all(bool((x == KEPT).all()) for x in (kind, ab, xy))
    report.check("the seat refuses a frame whose dots wrap an `int`: none laid", laid == 0 and kept, (laid, kept))


def _check_degauss_halves(report):
    """C5: the degauss grid's Python twin rounds an exact half as its C, its reference, does: away from 0."""
    from terminal.ui import crt_coil
    from tools.cores import raster_retro
    cases = (((0.0, HALF_BROWNOUT, -math.pi / 2), 3, 255), ((0.0, HALF_BROWNOUT, math.pi / 2), -3, 0),
             ((HALF_ENV, 0.0, 0.0), 0, 3))     # (wave, brownout, hum's phase), the first row's shear and chroma
    rows = []
    for (env, brownout, hum), shift, chroma in cases:
        c_grid = raster_retro.crt_degauss_grid(8, 20, 0.0, env, brownout, hum, 0.0)
        py_grid = crt_coil.grid_py(8, 20, 0.0, env, brownout, hum, 0.0)
        if c_grid is None:
            report.check("the degauss grid's twin rounds a half as its C", True, 'no C compiler')
            return
        rows.append(((c_grid[0][0], c_grid[2][0]), (py_grid[0][0], py_grid[2][0]), (shift, chroma)))
    report.check("the degauss grid's Python twin rounds an exact half of a shear and a chroma as its C: away from 0",
                 all(c == p == want for c, p, want in rows), rows)


def _check_spans(report):
    """C6: a declaration's head opens no span: an `extern`'s, a prototype's `;` before any `{`."""
    from tools.cores import raster, vectorized
    text = ('extern void kernel(int n,\n                   double *out);\nstatic int shape(int n,\n'
            '                 int m);\n\nvoid filled(int n, double *out)\n{\n  for (int i = 0; i < n; i++)\n'
            '  {\n    out[i] = 0.0;\n  }\n}\n')
    with tempfile.TemporaryDirectory() as folder:
        path = os.path.join(folder, 'spanned.c')
        with open(path, 'w', encoding='utf-8', newline='') as f:
            f.write(text)
        got = vectorized.spans(path)
    board = [fn for fn, _first, _last in vectorized.spans(raster.BOARD_SOURCE)]
    report.check("a declaration opens no span: the loops after it are booked under the function they stand in",
                 got == [('filled', 6, 12)] and board[0] == 'rs_shadow_cast' and 'rs_triangles' not in board,
                 (got, board[:2]))


def _check_mppi_scalar(report):
    """C7: the scalar batch refuses more skimmed points than contacts, as the pool does; the card's grid too."""
    from depends_round6_pools_kit import MPPI_H, MPPI_REF, MPPI_WIDE, MPPI_X, UNTOUCHED
    from tools.cores import mppi
    lib, dbl, n = mppi.library(), ctypes.c_double, 8
    scalar = lib['mppi_plane_costs']
    scalar.argtypes, scalar.restype = lib.mppi_plane_costs_parallel.argtypes, None

    def costs(nc, ns):
        x0 = (dbl * MPPI_X)(*([0.0] * 6 + [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0] + [0.0] * 3))
        wide = (dbl * MPPI_WIDE)(*([1.0] * MPPI_WIDE))
        cost = (dbl * n)(*([UNTOUCHED] * n))
        scalar(x0, (dbl * (n * MPPI_H * 4))(), (dbl * (MPPI_H * MPPI_REF))(), wide, (dbl * 10)(), nc, ns, (dbl * 3)(),
               0, wide, (dbl * 4)(), n, MPPI_H, 0.01, 1.0, (dbl * 3)(), cost)
        return list(cost)
    left = [UNTOUCHED] * n
    refused, told = costs(1, 2), costs(2, 1)
    report.check('mppi_plane_costs refuses more skimmed points than contacts, as the pool and the card do',
                 refused == left and told != left and 'ns <= nc' in mppi.GRID, (refused[:2], told[:2]))


def _check_pairs(report):
    """C8: a parallel pair laid past the joints a pass tells shares nothing: no torque read uninitialised."""
    from tools.cores import wbc
    lib, n, room = wbc.library(), 2, 8
    ints = {'qadr': np.arange(n, dtype=np.int32), 'vadr': np.arange(n, dtype=np.int32),
            'pairs': np.array([0, room - 3], dtype=np.int32)}
    reals = {k: np.ones(room) for k in ('qpos', 'qvel', 'target', 'rate', 'feed', 'limit', 'kt', 'delta', 'zero')}
    reals.update(gains=np.ones(2 * room), ctrl=np.full(room, float(KEPT)))
    flags = {k: np.zeros(room, dtype=np.uint8) for k in ('shorted', 'cut')}
    w = wbc.World(n=n, npairs=1, pelvis=0, wound=0.0)
    for k, v in {**ints, **reals, **flags}.items():
        setattr(w, k, v.ctypes.data)
    lib.wbh_pass_ctrl(ctypes.byref(w), 0.0, None, None)
    ctrl = reals['ctrl']
    report.check("a pair whose second joint is past the pass's joints is left alone: its torque never read",
                 ctrl[room - 3] == KEPT and ctrl[0] != KEPT, ctrl.tolist())


def _gmo_laid(lib, gmo, field, at, value, counts):
    """wbc_gmo_laid's code for a made observer, its `counts` set and its `field` - at `at`, None itself - `value`."""
    o = gmo.made(**counts)
    if at is None:
        setattr(o, field, value)
    else:
        row = getattr(o, field)
        for i in at[:-1]:
            row = row[i]
        row[at[-1]] = value
    return lib.wbh_gmo_laid(ctypes.byref(o))


def _check_laid(report):
    """J: the observer's and a pass's layouts held once as laid (wbc_gmo_laid.c, wbc_pass_laid.c): each sound as
    laid, a field past what it indexes named by its own code - its C's order the host's names (`gmo.LAID`,
    `wbc.PASS_LAID`); a pass never looks."""
    from machine.law import latent, modal, supervisor
    from tools.cores import gmo, motion as c_motion, surety, tick, wbc
    lib, links, sound = wbc.library(), gmo.LINKS, gmo.made()
    cases = [('driven_at', (0,), wbc.N, {}), ('driven_joint', (3,), -1, {}), ('link', (2,), links, {}),
             ('edges', (1,), gmo.GMO_E + 1, {}), ('col', (5,), 1, {}), ('pushes', None, gmo.GMO_PUSH + 1, {}),
             ('share_point', (0,), gmo.GMO_P, {}), ('share_manifold', (4,), gmo.GMO_M, {}),
             ('share_link', (2,), -1, {}),
             ('capsules', None, gmo.GMO_C + 1, {}), ('capsule_link', (1,), links, {'capsules': 2}),
             ('pairs', None, gmo.GMO_PAIRS + 1, {}), ('pair', (0, 1), 2, {'capsules': 2, 'pairs': 1})]
    got = [(f, _gmo_laid(lib, gmo, f, at, v, n), gmo.LAID.index(f) + 1) for f, at, v, n in cases]
    told = [('gmo', lib.wbh_gmo_laid(ctypes.byref(sound)), 0)] + got

    def contacts(name='', at=0, value=0):
        maps = {k: np.array(v, np.int32) for k, v in (('sole_side', [-1, 0, 1]), ('insole', [-1, 0, -1]),
                                                       ('foot', [-1, 0, -1]), ('skin', [0, 1, -1]))}
        if name:
            maps[name][at] = value
        c = wbc.Contacts(nbody=3, nskin=2, ninsoles=1, nfeet=1, **{k: a.ctypes.data for k, a in maps.items()})
        return lib.wbh_pass_contacts_laid(ctypes.byref(c))
    past = (('sole_side', 2, 2), ('insole', 1, 1), ('foot', 1, 1), ('skin', 0, 2))
    told += [('contacts', contacts(), 0)] + [(f, contacts(f, b, v), k + 1) for k, (f, b, v) in enumerate(past)]
    bus = supervisor.State(n=3)

    def drives(knee=(0, 1), cervical=(-1, 2), joints=(0, 1, 2), act=(0, 1, 3), q_at=10):
        j, a = np.array(joints, np.int32), np.array(act, np.int32)
        p = wbc.Drives(n=len(joints), q_at=q_at, qd_at=13, qm_at=16, joints=j.ctypes.data, act=a.ctypes.data,
                       bus=ctypes.addressof(bus))
        p.knee[:], p.cervical[:] = knee, cervical
        return lib.wbh_pass_drives_laid(ctypes.byref(p), 3, 4, 19)
    told += [('drives', drives(), 0), ('knee', drives(knee=(0, 3)), 1), ('cervical', drives(cervical=(-2, 2)), 2),
             ('joints', drives(joints=(0, 1, 3)), 3), ('act', drives(act=(0, 1, 4)), 4), ('y', drives(q_at=17), 5),
             ('bus', drives(joints=(0, 1, 2, 0), act=(0, 1, 2, 0)), 6)]
    k = c_motion.laid()

    def ticked(k_to=0, held_out=0, na=modal.ASK):
        s = surety.Surety(k_to=k_to, held_out=held_out)
        return lib.wbh_pass_tick_laid(ctypes.addressof(tick.Tick(imp=ctypes.addressof(k), field=ctypes.addressof(s))),
                                      latent.STATE, latent.OUT, na)
    at = np.array([0, 1, 4, 13, 16, 17], np.int32)
    told += [('tick', ticked(), 0), ('st', ticked(k_to=latent.STATE), 1), ('out', ticked(held_out=latent.OUT), 2),
             ('a', ticked(na=k.a_stance + 1), 3), ('tapped', lib.wbh_pass_tapped_laid(at.ctypes.data, 19), 0),
             ('frame', lib.wbh_pass_tapped_laid(np.array([0, 1, 11, 13, 16, 17], np.int32).ctypes.data, 19), 3)]
    apart = [(name, code, want) for name, code, want in told if code != want]
    report.check("the observer's and a pass's layouts are told sound once as laid, each field past what it indexes by "
                 "its own code", not apart and len(gmo.LAID) == gmo.gmo_define('WBC_GMO_LAID'),
                 apart or '%d layouts' % len(told))


def test_round7_c(report):
    """Round-7 fixes of the C cores and their glue: values made one at a time, the working sets, held clusters,
    wrapper bounds, the seat's `int`, the degauss twin's bits, declarations unspanned, mppi's batch, pairs."""
    from tools.cores import build, quick
    _check_spans(report)
    _check_rest_laid(report)
    if build.find_cc() is None:
        report.check('round-7 checks hold the C cores and their glue', True, 'no C compiler')
        return
    q = quick.module()
    if q is not None:
        _check_glue_balanced(report, q)
        _check_working(report, q)
        _check_release_asked(report, q)
        _check_clusters_held(report)
    _check_wrappers(report)
    _check_cross_section(report)
    _check_degauss_halves(report)
    _check_degauss_twin(report)
    _check_mppi_scalar(report)
    _check_pairs(report)
    _check_laid(report)
