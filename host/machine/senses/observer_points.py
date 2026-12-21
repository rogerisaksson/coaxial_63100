"""Static anatomical manifold points, friction pyramids, and comparator thresholds for `observer.py`."""
import math

from machine.body.figure import BODY, CONTACTS, FIST_AT, FIST_R, PADS, pad
from machine.stack.wbc import CORNERS, MU
from machine.texts import kernel

#: The robot's manifolds, the registry's; its forefeet's, of its soles' points.
MANIFOLDS = tuple(kernel.read()['anatomical-manifold-registry'])
EQUINUS = MANIFOLDS.index('metatarsal-equinus-bilateral')
#: The robot's drives' friction its loss times tanh(v / SLIP_RAD_S).
SLIP_RAD_S = 0.03
_UP, _BACK = (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)


def _capsule(part, k):
    """`part`'s k-th capsule of `figure.BODY`: (radius, its axis's middle)."""
    _p, r, a, b = [c for c in BODY if c[0] == part][k]
    return r, tuple(0.5 * (u + v) for u, v in zip(a, b))


def _under(part, k):
    r, mid = _capsule(part, k)
    return (mid[0], mid[1] - r, mid[2])


def _behind(part, k):
    r, mid = _capsule(part, k)
    return (mid[0], mid[1], mid[2] - r)


def _thigh(x=1.0):
    """A thigh's underside where the seat's patch ends ahead of the buttocks (`cop-bounds-mm`)."""
    r, mid = _capsule('thigh', 0)
    ahead = kernel.read()['anatomical-manifold-registry']['ischial-bilateral']['cop-bounds-mm']['x'][1] / 1e3
    return (x * mid[0], -ahead, mid[2] - r)


def _hip(x):
    """A hip's outermost point on the robot's pelvis, its trochanter's pad (`figure.PADS`), `x` 1 the left."""
    _p, axis, radius, toward, size, _w = [p for p in PADS if p[0] == 'pelvis'][-1]
    c = pad(axis, radius, toward, size, x)
    return (c[0] + x * size, c[1], c[2])


_TOES = next(c for c in CONTACTS if c[0] == 'toes')
_TOE = (_TOES[3][0], _TOES[3][1] - _TOES[2][1], _TOES[3][2])
_PALM = (FIST_AT[0], FIST_AT[1] - FIST_R, FIST_AT[2])


def _forearm():
    """A forearm's front by its wrist (`figure.BODY`'s forearm), pressed back: a chair shoved."""
    _p, r, _a, b = next(c for c in BODY if c[0] == 'forearm')
    return (b[0], b[1] + r, b[2] + r)


_SEAT, _LAIN = ('ischial-bilateral', 'pelvis', _UP), ('dorsal-supine-continuum', 'pelvis', _BACK)
POINTS = tuple((((m, seg if frame is None else frame, n if axis is None else axis),) if isinstance(m, str) else m,
                seg, p, n) for m, frame, axis, seg, p, n in (
    *(('plantar-bilateral', None, None, side + '_foot', tuple(float(v) for v in c), _UP)
      for side in ('left', 'right') for c in CORNERS),
    ('plantar-bilateral', None, None, 'left_toes', _TOE, _UP), ('plantar-bilateral', None, None, 'right_toes', _TOE, _UP),
    ('ischial-bilateral', None, None, 'pelvis', _under('pelvis', 0), _UP),
    ('ischial-bilateral', None, None, 'pelvis', _under('pelvis', 1), _UP),
    ((('posterior-femoral-bilateral', 'left_thigh', _BACK), _SEAT, _LAIN), None, None, 'left_thigh', _thigh(), _BACK),
    ((('posterior-femoral-bilateral', 'right_thigh', _BACK), _SEAT, _LAIN), None, None, 'right_thigh', _thigh(-1.0), _BACK),
    ('trochanter-gluteal-lateral', None, None, 'pelvis', _hip(1.0), (-1.0, 0.0, 0.0)),
    ('trochanter-gluteal-lateral', None, None, 'pelvis', _hip(-1.0), (1.0, 0.0, 0.0)),
    ('dorsal-supine-continuum', None, None, 'pelvis', _behind('pelvis', 2), _BACK),
    ('dorsal-supine-continuum', None, None, 'torso', _behind('torso', 0), _BACK),
    ('dorsal-supine-continuum', None, None, 'torso', _behind('torso', 2), _BACK),
    ('dorsal-supine-continuum', None, None, 'head', _behind('head', 0), _BACK),
    ((('palmar-carpal-bilateral', 'left_hand', _UP), ('ulnar-carpal-shove-bilateral', 'left_hand', _UP)), None, None,
     'left_hand', _PALM, _UP),
    ((('palmar-carpal-bilateral', 'right_hand', _UP), ('ulnar-carpal-shove-bilateral', 'right_hand', _UP)), None, None,
     'right_hand', _PALM, _UP),
    ('ulnar-carpal-shove-bilateral', None, None, 'left_forearm', _forearm(), (0.0, 0.0, -1.0)),
    ('ulnar-carpal-shove-bilateral', None, None, 'right_forearm', _forearm(), (0.0, 0.0, -1.0))))
SOLED = ('left_foot', 'right_foot')


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _pyramid(n):
    """The robot's law's pyramid's four edges about the normal `n`: n and MU along its two tangents either way."""
    ref = (1.0, 0.0, 0.0) if abs(n[0]) < 0.5 else (0.0, 1.0, 0.0)
    t1 = _cross(n, ref)
    norm = math.sqrt(t1[0] * t1[0] + t1[1] * t1[1] + t1[2] * t1[2])
    t1 = (t1[0] / norm, t1[1] / norm, t1[2] / norm)
    t2 = _cross(n, t1)
    return tuple((float(n[0] + MU * (a * t1[0] + b * t2[0])),
                  float(n[1] + MU * (a * t1[1] + b * t2[1])),
                  float(n[2] + MU * (a * t1[2] + b * t2[2])))
                 for a in (-1.0, 1.0) for b in (-1.0, 1.0))


PYRAMID = _pyramid(_UP)
_PRIOR = 'regularize-manifold-simplex-with-priors'
FLOOR, UPRIGHT_COS, REACH_M = (kernel.said(_PRIOR, k) for k in ('min-prior-floor-mg-ratio', 'gravity-alignment-beta',
                                                                'height-reach-m'))
STILL_M_S = kernel.said('gate-supports-by-stillness', 'support-slip-mps')
UPRIGHT = ('ischial-bilateral', 'posterior-femoral-bilateral', 'palmar-carpal-bilateral')
HANDED = ('palmar-carpal-bilateral',)
EDGES = tuple(PYRAMID if seg in SOLED or sh[0][0] in HANDED else (_UP,) if sh[0][0] in UPRIGHT else (n,)
              for sh, seg, _p, n in POINTS)
_LATCH = kernel.node('latch-hysteretic-contact', 'contact-comparators')
ENGAGE, RELEASE = _LATCH['schmitt-high-engage-fz'], _LATCH['schmitt-low-release-fz']
DWELL_S, BLANK_S = 1e-3 * _LATCH['min-state-dwell-ms'], 1e-3 * _LATCH['impact-blanking-window-ms']
UP, DOWN = (kernel.said('bind-wrench-driven-homotopy', k) for k in ('slew-rate-up-per-s', 'slew-rate-down-per-s'))
