"""A transition on the robot's loop: a patch's lisp read as forms, a morph as rows, when it may begin.

    forms = patch.forms(text)                     # lists, vectors as tuples, keywords, numbers
    for tok, start, end in patch.spans(text): ..  # each token where it stands
    wire, span = patch.morph(dry, wet, bands, clock)  # contiguous curve rows on the bar grid
    at = patch.crossing(st, now)                  # the robot's lateral voice's next zero crossing, s
    span = patch.window(st)                       # its double support, s, to wait in for the lock
    ok = patch.locked(y, fr, a)                   # both soles stand, the ZMP asked in their boxes

A patch's lisp is evaluated and voiced on the robot's row by `machine.texts.dsp`. A morph is two bars of rows
a sixteenth apart (GRID), each saying every moved slot at its time - the dry plus the wet's change on its
band's curve over the band's window - and the clock on its own, contiguous curve samples (`ortho.CURVE`) the
robot's loop draws as one Catmull-Rom; its times run on the clock as it slews. A bar is a stride, the robot's
clock's turn. Measured on the robot (findings/sequencer.md): the dry and the wet at once, by a linear
crossfade at any phase of the stride or by the morph locked to the crossing, stand alike; the rock voice
stiffened for the heel's transient felled it alone.
"""
import math
import re

from machine import blas, libm
from machine.law import modal, stride
from machine.texts import ortho
from machine.texts.curves import CURVES

#: The morph's grid, sixteenths of a bar.
GRID = 16
#: A morph's rows' sequence id, after the takes' (300) and a modified row (301).
ROW_ID = 302
#: The characters of an unreadable text its refusal quotes.
QUOTED = 30

_TOKEN = re.compile(r'\s*(?:(;[^\n]*)|([()\[\]])|(->)|("(?:[^"\\]|\\.)*")|([^\s()\[\];"]+))')


def spans(text):
    """(token, start, end) of each of the text's tokens, its comments skipped: the matches one
    after the other, each its one group (`lastindex`); a gap between two is unreadable."""
    pos = 0
    for m in _TOKEN.finditer(text):
        if m.start() != pos:
            break
        pos, k = m.end(), m.lastindex or 0
        if k > 1:
            yield m.group(k), m.start(k), m.end(k)
    if text[pos:].strip():
        raise SyntaxError('unreadable at %r' % text[pos:pos + QUOTED])


def _atom(tok):
    if tok.startswith('"'):
        return tok[1:-1]
    if tok in ('true', 'false', 'nil'):
        return {'true': True, 'false': False, 'nil': None}[tok]
    if tok[:2] == '#x':
        return float(int(tok[2:], 16))
    try:
        return float(tok)
    except ValueError:
        return tok


#: A quote's mark before a form, and the form it makes.
QUOTES = {"'": 'quote', '`': 'quasiquote', ',': 'unquote'}


def _put(into, item):
    """`item` onto the open form `into`, as (quote item) where a quote's mark stands before it."""
    mark = into[-1] if into and isinstance(into[-1], str) else None
    into[-1:] = [[QUOTES[mark], item]] if mark in QUOTES else into[-1:] + [item]


def forms(text):
    """The text's forms: lists, vectors as tuples, keywords and symbols as strings, numbers, a
    quoted form (quote form)."""
    return list(heads(text))


def heads(text):
    """The text's forms (`forms`) one at a time, each as it closes - a quote's mark once a form
    takes it, or the text ends: a text's head read without the rest."""
    stack = [[]]
    top = stack[0]
    for tok, _start, _end in spans(text):
        if tok in ('(', '['):
            stack.append([] if tok == '(' else ['[]'])
            continue
        if tok in (')', ']') and len(stack) == 1:
            raise SyntaxError('a %s closes nothing' % tok)
        if tok in (')', ']'):
            done = stack.pop()
            _put(stack[-1], tuple(done[1:]) if done[:1] == ['[]'] else done)
        elif tok[0] in QUOTES and len(tok) > 1:
            _put(stack[-1], [QUOTES[tok[0]], _atom(tok[1:])])
        else:
            _put(stack[-1], _atom(tok))
        if len(stack) == 1 and not (isinstance(top[-1], str) and top[-1] in QUOTES):
            yield top.pop()
    if len(stack) != 1:
        raise SyntaxError('%d forms left open' % (len(stack) - 1))
    yield from top


def morph(dry, wet, bands, clock, bars=2.0):
    """The transition's rows (`ortho.ROW`, contiguous curve samples a sixteenth of a bar apart) and
    their span, s: each sample every slot at the dry plus the wet's change on its band's curve, the
    clock's Hz on its own, the times as the clock slews (a sixteenth over its mean Hz)."""
    import numpy as np
    at = np.arange(int(bars * GRID) + 1) / GRID
    share = lambda c, b0, b1, b: CURVES[c](min(max((b - b0) / (b1 - b0), 0.0), 1.0))
    curve, c0, c1, hz0, hz1 = clock
    hz = np.array([hz0 + (hz1 - hz0) * share(curve, c0, c1, b) for b in at])
    ms = np.round(1e3 * np.concatenate([[0.0], np.cumsum(np.diff(at) / (0.5 * (hz[1:] + hz[:-1])))])).astype(int)
    gaps = np.diff(ms)
    rows = []
    for k, b in enumerate(at):
        p = [math.nan] * ortho.P
        p[ortho.GAIN], p[ortho.HZ] = 1.0, float(hz[k])
        for slot, (c, b0, b1) in bands.items():
            p[slot] = dry[slot] + (wet[slot] - dry[slot]) * share(c, b0, b1, b)
        rows.append(ortho.ROW.pack(ROW_ID, int(ms[k]), int(gaps[min(k, len(gaps) - 1)]),
                                   ortho.CURVE * (k + 1 < len(at)), *p))
    return b''.join(rows), float(ms[-1]) * 1e-3


def crossing(st, now):
    """The time of the robot's lateral voice's next zero crossing, s: its clock's angle and the voice's
    phase carried at its rhythm's rate (`latent` THETA, PHASE, HZ)."""
    from machine.law import latent
    hz = float(st[latent.NOW][latent.HZ])
    psi = float(st[latent.THETA] + st[latent.NOW][latent.PHASE][modal.LATERAL])
    return now + ((-psi) % math.pi) / (math.tau * hz)


def window(st):
    """The double support past each crossing, s: pi - 2 stride.PHI_W of the robot's clock's turn (the robot's
    lateral voice 108 deg past its drive's, pi - PHI_W; measured its soles both stand 0 to 0.6
    rad past it)."""
    from machine.law import latent
    return (math.pi - 2.0 * stride.PHI_W) / (math.tau * float(st[latent.NOW][latent.HZ]))


def locked(y, fr, a):
    """Whether a transition may begin now: both soles stand and the ZMP the robot's law asks (the robot's
    centre of mass less its asked acceleration over omega squared) lies in their boxes (`poise.boxes`: a sole
    less poise.MARGIN_M round it), poise.GATE_M past an edge at most, as `poise.stands` lets a sole go. A walk's ZMP is
    held on the edge ahead, and read a pass on lies 1 to 3 mm past it: with no gate a table waited a walk out. The
    robot's capture point runs ahead of them walking, never in them."""
    from machine.law import poise
    rot = fr[modal.ROT].reshape(3, 3)
    c = blas.mm(rot, y[modal.COM])
    zmp = c[:2] - blas.mm(rot, a[modal.COM_ACC])[:2] / libm.sq(float(fr[modal.OMEGA]))
    lo, hi = poise.boxes(blas.mm(y[modal.SOLE].reshape(2, 3), rot.T)[:, :2], a[modal.EDGE], y[modal.TILT])
    low, high = lo.min(axis=0) - poise.GATE_M, hi.max(axis=0) + poise.GATE_M
    return bool(a[modal.STANCE].min() > 0.5 and (zmp >= low).all() and (zmp <= high).all())
