"""Round-6 checks of the C-API glue: its fast path against its Python reference, bit for bit."""
import itertools
import math
import sys
import types

import numpy as np


class _Seen:

    """The extension with each glue call's result kept: which passes its C took and which it missed."""

    def __init__(self, q):
        self.q, self.got = q, []

    def __getattr__(self, name):
        run = getattr(self.q, name)

        def seen(*args):
            got = run(*args)
            self.got.append(got)
            return got
        return seen


def _same(a, b):
    """Whether `a` and `b` are the same down to their floats' bits (every NaN one NaN), their keys' order too."""
    if isinstance(a, dict) or isinstance(b, dict):
        return (isinstance(a, dict) and isinstance(b, dict) and list(a) == list(b)
                and all(_same(a[k], b[k]) for k in a))
    if isinstance(a, (tuple, list, str)) or isinstance(b, (tuple, list, str)):
        if isinstance(a, str) or isinstance(b, str):
            return a == b
        return (isinstance(a, (tuple, list)) and isinstance(b, (tuple, list)) and len(a) == len(b)
                and all(_same(x, y) for x, y in zip(a, b)))
    if a is None or b is None:
        return a is b
    x, y = np.asarray(a, dtype=np.float64), np.asarray(b, dtype=np.float64)
    nx, ny = np.isnan(x), np.isnan(y)
    return (x.shape == y.shape and bool(np.array_equal(nx, ny))
            and np.where(nx, 0.0, x).tobytes() == np.where(ny, 0.0, y).tobytes())


def _scene(q, kept=None):
    """(g, s, out, told): a seated pass's session, sensed state, latent and text, small and whole. `g` is laid by the
    tree's own binding (`quick_glue.glue_laid`): on the extension `q`, each glue call's result kept (`g['seen']`),
    or on the Python reference where `q` is None; its parts the reference's numpy ones, the cascade's and `kept`
    stand-ins handed in through the hooks `g` has for them."""
    from machine.law import latent, modal, somatic
    from machine.moves import emancipation, seated
    from machine.texts import ortho
    from tools.cores import borne, quick_glue

    def asked(_was, _sat, _told, _out, _c, _v, _floor):
        return np.zeros(2), np.zeros(2), 3.0, np.zeros(2)

    def released(gate_in, _body_in, ref_in, _dt):
        _was, _iota, eta, _kept, sat = gate_in
        _fr, _held, out = ref_in
        held = out[emancipation.REF_LEG] + 1.0     # read off `out`: a pass run twice shows
        return eta, np.full(2, sat), np.zeros(2), np.ones(2), np.zeros(2), np.zeros(2), held, held + 1.0, held + 2.0

    fr = np.zeros(modal.FRAME)
    fr[modal.ROT], fr[modal.WEIGHT] = np.eye(3).ravel(), 300.0
    reach = 0.5 * (somatic.RHO[0] + somatic.RHO[1]) * somatic.LEG_M
    g = {'fr': fr, 'a': np.zeros(modal.ASK), 'y': np.zeros(modal.SENSED), 'loads': [20.0, 30.0], 'sat': 0.0,
         'seat_on': 0.0, 'seat_near': 1.0, 'held_ref': np.zeros(len(emancipation.REF_LEG)), 't': 0.25,
         'twist': (0.0, 0.0, 0.0), 'em_asked': asked, 'em_released': released, 'em_opening': None,
         'capped': somatic.capped, 'leaned': somatic.leaned, 'kept': kept or seated.kept,
         'borne': types.SimpleNamespace(kept=[borne.Borne()]), 'seen': None if q is None else _Seen(q)}
    s = {'hips': np.array([[0.0, reach, 0.1], [0.0, reach, -0.1]]),
         'feet': [{'sole': np.array([0.0, 0.0, 0.1])}, {'sole': np.array([0.0, 0.0, -0.1])}],
         'com': np.array([0.0, 0.5, 0.0]), 'vcom': np.zeros(3), 'q': np.arange(4.0),
         'prop': (0.0, 0.0, (0.0, 0.0, 0.0))}
    told = np.zeros(len(ortho.MANIFOLDS))
    told[0], told[1] = 0.6, 0.4
    quick_glue.glue_laid(g, g['seen'])
    return g, s, np.zeros(latent.OUT), told


def _asked(scene):
    """One pass of `somatic.asked` through the scene's binding: the ask it leaves with its row, the error raised."""
    g, s, out, told = scene
    ask = {'edge': (0.1, -0.2), 'posture': np.arange(4.0)}
    try:
        g['somatic_asked'](g, s, out, told, ask)
    except (KeyError, TypeError) as e:
        ask['raised'] = type(e).__name__
    return ask, g.get('_row'), g.get('fists')


def _stepped(scene):
    """One pass of `emancipation.step` through the scene's binding: what it gives and leaves, the error raised."""
    g, s, out, told = scene
    try:
        got = g['em_step'](g, s, out, told, 0.001)
    except (KeyError, IndexError) as e:
        got = type(e).__name__
    return (got, g.get('sat'), g.get('emancipated'), g.get('emancipation'), out.copy(), g['a'].copy(),
            g['held_ref'].copy())


def _check_row(report, q):
    """G1, G2: the row's phase reset where no twist is told, and stepped operation for operation."""
    fast, slow = _scene(q), _scene(None)
    trail = []
    for t, twist in ((0.10, (0.2, 0.0, 0.0)), (0.35, (0.2, 0.0, 0.0)), (0.60, (0.0, 0.0, 0.0)),
                     (0.85, (0.2, 0.0, 0.0))):
        for g in (fast[0], slow[0]):
            g['t'], g['twist'] = t, twist
        trail.append(_same(_asked(fast), _asked(slow)))
    took = fast[0]['seen'].got
    report.check('somatic.asked in C resets the row phase as its reference does once a told twist is released',
                 all(trail) and took == [True] * 4, (trail, took))
    odd = []
    rows = [(0.037 * k, 0.037 * k + 0.001 * (1 + k % 17), (0.618 * k) % 1.0) for k in range(240)]
    for last, now, phase in rows + [(0.5, 0.5, -1.0), (0.5, 0.5, -0.0), (0.5, 0.25, 0.125), (0.5, math.inf, 0.5)]:
        for g in (fast[0], slow[0]):
            g['t'], g['twist'], g['_row'] = now, (0.2, 0.0, 0.0), (phase, last)
        if not _same(_asked(fast), _asked(slow)):
            odd.append((last, now, phase))
    report.check('somatic.asked in C steps the row phase to its reference\'s bits (its order, its modulo\'s +0.0)',
                 not odd and fast[0]['seen'].got[-1] is True, (len(odd), odd[:3]))


def _check_misses(report, q):
    """G3, G9: a pass the C gives up on leaves no trace, so the reference run after it is the reference's own."""
    from machine.texts import ortho
    from tools.cores import quick

    def kept(_y, _fr, _palmar, posture, _q, fists):
        return posture + 1.0, fists + 1.0

    shown = []
    for name, twist, palmar, gone in (('list', [0.2, 0.0, 0.0], 0.0, ''), ('none', (None, 0.0, 0.0), 0.0, ''),
                                      ('long', (0.2, 0.0, 0.0, 0.0), 0.0, ''), ('no y', (0.0, 0.0, 0.0), 0.3, 'y'),
                                      ('no q', (0.0, 0.0, 0.0), 0.3, 'q')):
        fast, slow = _scene(q, kept), _scene(None, kept)
        for g, s, _out, told in (fast, slow):
            g['twist'], told[ortho.PALMAR] = twist, palmar
            g.pop(gone, None)
            s.pop(gone, None)
        a, b = _asked(fast), _asked(slow)
        shown.append((name, _same(a, b), fast[0]['seen'].got, b[0].get('raised'), a[0]['edge'], b[0]['edge']))
    report.check('somatic.asked in C misses before its first write: a twist not as traced, a kept input gone',
                 all(ok and took == [False] for _n, ok, took, _r, _a, _b in shown), shown)

    fast, slow = _scene(q), _scene(None)
    a, b = _stepped((*fast[:2], np.zeros(30), fast[3])), _stepped((*slow[:2], np.zeros(30), slow[3]))
    report.check('emancipation.step in C scatters nothing into the latent before every index is checked',
                 _same(a, b) and b[0] == 'IndexError' and fast[0]['seen'].got == [quick.MISS],
                 (a[0], b[0], a[4][:3].tolist(), b[4][:3].tolist()))

    shown = []
    for key in ('seat_on', 'sat', 'seat_near'):
        fast, slow = _scene(q), _scene(None)
        del fast[0][key], slow[0][key]
        a, b = _stepped(fast), _stepped(slow)
        shown.append((key, a[0] if isinstance(a[0], str) else 'given', b[0], _same(a[1:], b[1:])))
    report.check('emancipation.step in C misses on a seat key that is not there: the KeyError is its reference\'s',
                 all(a == 'KeyError' and b == 'KeyError' and ok for _k, a, b, ok in shown), shown)


def _check_sat(report, q):
    """G5: the seat latch's max is Python's - its first operand on a tie or a NaN."""
    from tools.cores import quick
    odd = []
    cases = [(0.0, -0.0, 1.0), (-0.0, 0.0, 1.0), (math.nan, 0.5, 1.0), (0.5, math.nan, 1.0), (0.5, math.inf, 0.0),
             (1.0, 0.5, 1.0), (0.0, 1.0, 1.0), (-math.inf, math.nan, 1.0)]
    for on, sat, near in cases:
        fast, slow = _scene(q), _scene(None)
        for g in (fast[0], slow[0]):
            g['seat_on'], g['sat'], g['seat_near'] = on, sat, near
        if not _same(_stepped(fast), _stepped(slow)) or fast[0]['seen'].got[-1] is quick.MISS:
            odd.append((on, sat, near, fast[0]['sat'], slow[0]['sat']))
    report.check('emancipation.step in C latches the seat as Python\'s max does on a tie, a NaN and a signed zero',
                 not odd, odd)


def _check_refs(report, q):
    """G4: the C holds its own reference to each array it hands the fists' part, whatever rebinds them meanwhile."""
    from machine.texts import ortho
    seen = []

    def kept(y, _fr, _palmar, posture, q_, fists):
        g.pop('y'), ask.pop('posture'), s.pop('q')      # as another thread may, the interpreter let go
        probe = np.zeros(1)
        base = sys.getrefcount(probe)
        seen.append((sys.getrefcount(y) - base, sys.getrefcount(posture) - base, sys.getrefcount(q_) - base))
        return posture + 1.0, fists + 1.0

    g, s, out, told = _scene(q, kept)
    told[ortho.PALMAR] = 0.3
    ask = {'edge': (0.1, -0.2), 'posture': np.arange(4.0)}
    g['somatic_asked'](g, s, out, told, ask)
    report.check('somatic.asked in C owns y, posture and q across the fists\' part: each held once over its caller\'s',
                 seen == [(1, 1, 1)] and g['seen'].got == [True], (seen, g['seen'].got))


def _check_given(report, q):
    """G5, G6: `reclined` the reference's product for every `borne`, `fold` laid in the reference's order."""
    from machine.law import modal
    from tools.cores import quick, quick_law
    fr, lean = np.zeros(modal.FRAME), [0.0]
    fr[modal.ROT] = np.eye(3).ravel()
    knees, bend, y = (1, 2), np.array([0.0, 0.5, 0.25, 0.0]), np.zeros(modal.SENSED)

    def pitched(_y, _rot):
        return np.array([0.0, lean[0]])

    given = quick_law.given_laid({'pitched': pitched}, knees, bend, fr, pitched)
    posed = (np.arange(6.0).reshape(2, 3), np.arange(4.0), np.ones((2, 4)), np.ones((2, 4)))

    def pair(a):
        fast = q.given(given.ctx, a, y, *posed, knees[0], knees[1], bend, fr, pitched)
        return fast, modal.given(a, y, posed, knees, bend, fr, pitched)

    odd = []
    for borne, lean[0] in itertools.product((-0.5, 0.5, -0.0, math.nan, math.inf, -math.inf), (0.0, -1.0)):
        a = np.zeros(modal.ASK)
        a[modal.BORNE] = borne
        with np.errstate(invalid='ignore'):             # inf times False is the reference's NaN, said by numpy
            fast, slow = pair(a)
        if fast is quick.MISS or not _same(fast, slow) or math.copysign(1.0, fast['reclined']) != math.copysign(
                1.0, slow['reclined']):
            odd.append((borne, lean[0], None if fast is quick.MISS else fast['reclined'], slow['reclined']))
    report.check('modal.given in C gives `reclined` as borne times the lean\'s bool: NaN, inf and signed zero kept',
                 not odd, odd)

    orders = []
    for stood in (0, 1):                                # the leg that stands, pre-swing; the other folded in its swing
        a = np.zeros(modal.ASK)
        a[modal.ST0 + stood], a[modal.SW0 + stood], a[modal.FL0 + 1 - stood] = 1.0, 1.0, 1.0
        fast, slow = pair(a)
        orders.append((fast is not quick.MISS and _same(fast, slow), list(fast['fold']), list(slow['fold'])))
    report.check('modal.given in C lays `fold` in its reference\'s order: the folded legs, then the pre-swing ones',
                 all(ok for ok, _f, _s in orders), orders)


def _check_held(report, q):
    """G5: the barrier's share is Python's max of Python's products for every iota and unfelt share."""
    from machine.law import modal
    from machine.moves import emancipation, leap
    from tools.cores import quick
    touch_n = float(leap.TOUCH_N)
    f0, f1 = np.arange(12.0).reshape(4, 3), np.arange(12.0, 24.0).reshape(4, 3)
    obs = {'latched': np.zeros(5), 'points': np.zeros((1, 3))}
    plan, none, a = np.zeros((0, 4), dtype=np.int32), np.zeros(1), np.zeros(modal.ASK)
    a[modal.STRIDES] = 0.25
    vals = (0.0, -0.0, 0.5, math.nan, math.inf, -math.inf)
    odd = []
    for i0, i1, unfelt, load in itertools.product(vals[:5], vals[:5], vals, (0.0, 2.0 * touch_n)):
        iota = np.array([i0, i1])
        fast = q.held(load, load, touch_n, iota, obs['latched'], plan, none, obs['points'], f0, f1,
                      np.empty((8, 3)), 0.25, unfelt, quick.MISS)
        slow = emancipation.held({'emancipation': {'iota': iota}, 'observer': obs, 'a': a},
                                 {'feet': [{'pts': f0}, {'pts': f1}]}, (load >= touch_n, load >= touch_n), unfelt)
        if fast is quick.MISS or not _same(fast, slow):
            odd.append((i0, i1, unfelt, load, None if fast is quick.MISS else fast[1], slow[1]))
    report.check('emancipation.held in C gives its share as Python\'s max and products do: ties, NaN, inf, -0.0',
                 not odd, (len(odd), odd[:3]))


def _check_shielded(report, q):
    """G7, G8: nothing contracted in the build; the posture read again after the shield's part ran."""
    from machine.law import schema
    from tools.cores import quick
    flags = getattr(quick, 'flags', tuple)()
    report.check('the quick extension is built with nothing contracted (-ffp-contract=off), as the robot\'s cores are',
                 '-ffp-contract=off' in flags, flags)

    def shield(d, _J, _M, _v, _q, posture, _volts, _act):
        posture.resize(3, refcheck=False)               # laid anew while the part ran
        posture[:] = 9.0
        return np.ones(len(d)), -np.ones(len(d))

    n, act = len(schema.THRESH), np.arange(4)
    near = {'d': np.zeros(n), 'J': np.zeros((n, 4))}
    s = {'M': np.eye(4), 'v': np.zeros(4), 'q': np.zeros(4)}
    fast = q.shielded(near['d'], near['J'], s['M'], s['v'], s['q'], np.arange(6.0), 48.0, act,
                      np.ascontiguousarray(schema.THRESH, dtype=np.float64), shield, quick.MISS)
    slow = schema.shielded(types.SimpleNamespace(act=act), near, s, {'posture': np.arange(6.0)}, 48.0, shield)
    report.check('schema.shielded in C copies the posture as it lies after the shield\'s part, not as it lay before',
                 fast is not quick.MISS and _same(fast, slow),
                 (None if fast is quick.MISS else np.shape(fast[0]), np.shape(slow[0])))


def test_round6_glue(report):
    """Round-6 glue fixes: the row's phase, misses without a trace, references held, Python's max and products,
    `fold`'s order, the build's contraction and the posture read after the shield."""
    from tools.cores import quick
    q = quick.module()
    if q is None:
        report.check('round-6 glue checks compare the quick extension against its reference', True, 'no C compiler')
        return
    _check_row(report, q)
    _check_misses(report, q)
    _check_sat(report, q)
    _check_refs(report, q)
    _check_given(report, q)
    _check_held(report, q)
    _check_shielded(report, q)
