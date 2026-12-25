"""A craft's inertial navigation: its gyro's datasheet errors, and the filter that learns them.

    nav = ins.laid(dice)                         # its gyro drawn, rested on the ground, its filter none the wiser
    spin = ins.rates(nav, w, dice, dt)           # the rates the law reads: the gyro's, as calibrated so far
    ins.carried(nav, turn, w, f, dice, dt)       # its speed's and attitude's errors a pass on, its covariance too
    ins.fixed(nav, dv, sigma)                    # an RTK speed fix: the errors, the gyro's own among them, drawn in
    ins.sighted(nav, dth, sigma)                 # the star camera's attitude where the signal is lost
    ins.headed(nav, dice)                        # the magnetometer's heading: the 9th axis
    ins.learnt(nav)                              # how far its calibration is off: offset rad/s, scale and axes

The gyro (the BNO085's, BMF055 datasheet) reads (I + S) w + b + noise: S its scale on the diagonal and its
axes' cross sensitivity off it, b its zero-rate offset, each drawn on its typical spread and held to its
maximum. At rest on the ground the BNO085 takes its offset out to what its noise leaves over `rest_s`
(BNO08X datasheet 3.2). In the air an error-state Kalman filter of 19 - the speed's error, the attitude's
(world frame), the offset's, the nine of S and the magnetometer's heading offset - is carried on the rates and
the specific force and drawn in at each RTK speed fix and each heading the magnetometer reads: a tilt off puts
the speed off by gravity, an offset or a scale off puts the attitude off as the craft turns, so the program's
pirouettes, flips and rolls teach it S passively as they turn it about every axis.
The errors are the estimate's against the truth: each fix's correction taken off them.

A pass's arithmetic (`told`, `stepped`) is numpy's compiled to C on the navigation's own arrays, written in place, bit
for bit (`_compiled`); the dice stay here, drawn in the order they always were.
"""
import functools
import math

from machine.aircraft import compile as aircraft_compile

_SPEC = aircraft_compile.part('instruments')
GYRO, ACC = _SPEC['gyro'], _SPEC['acc']
#: The gyro's errors, (typical, maximum): zero-rate offset rad/s, scale and cross-axis shares; its rest, s.
ZRO, SCALE, CROSS, REST_S = _SPEC['gyro_zro'], _SPEC['gyro_scale'], _SPEC['gyro_cross'], _SPEC['rest_s']
#: The magnetometer's heading, rad: (static, dynamic) - an offset a flight, a spread a reading.
MAG = _SPEC['mag']
N = 19
V, TH, B, S, M = slice(0, 3), slice(3, 6), slice(6, 9), slice(9, 18), slice(18, 19)
_DIAG = (0, 4, 8)


def _held(dice, spread):
    """A draw on `spread`'s typical, held to its maximum."""
    return max(-spread[1], min(spread[1], dice.gauss(0.0, spread[0])))


def _skew(a):
    import numpy as np
    return np.array([[0.0, -a[2], a[1]], [a[2], 0.0, -a[0]], [-a[1], a[0], 0.0]])


def _rows(w):
    """M(w): S w as a function of S's nine, row by row (3, 9)."""
    import numpy as np
    m = np.zeros((3, 9))
    for i in range(3):
        m[i, 3 * i:3 * i + 3] = w
    return m


def laid(dice):
    """The gyro drawn on the datasheet's spreads, its offset rested out on the ground, the filter's covariance
    what it knows of the rest: the offset's residual, S's spreads."""
    import numpy as np
    b = np.array([_held(dice, ZRO) for _ in range(3)])
    s = np.array([_held(dice, SCALE if k in _DIAG else CROSS) for k in range(9)])
    rest = GYRO / math.sqrt(REST_S)
    x = np.zeros(N)
    x[B] = np.array([dice.gauss(0.0, rest) for _ in range(3)])
    x[S] = s
    x[M] = dice.gauss(0.0, MAG[0])
    p = np.diag([0.0] * 6 + [rest * rest] * 3 + [(SCALE if k in _DIAG else CROSS)[0] ** 2 for k in range(9)]
                + [MAG[0] * MAG[0]])
    return {'x': x, 'p': p, 'b': b, 's': s, 'b0': b.copy()}


def told(x, w, noise):
    """The gyro's reading of the body's rates `w` less what the errors `x` have learnt of it."""
    from machine import blas
    return w + x[B] + blas.mm(_rows(w), x[S]) + noise


def stepped(x, p, r, w, f, drift, turned, dt):
    """The errors `x` and their covariance `p` `dt` s on, in place: the craft at `r` turning at `w` under the specific
    force `f`, the pass's noise on its speed `drift` and on its attitude `turned`."""
    import numpy as np
    from machine import blas
    gyro = blas.mm(r, x[B] + blas.mm(_rows(w), x[S]))
    x[V] += blas.mm(-_skew(f), x[TH]) * dt + drift
    x[TH] += gyro * dt + turned
    phi = np.zeros((N, N)) + np.eye(N)
    phi[V, TH] = -_skew(f) * dt
    phi[TH, B] = r * dt
    phi[TH, S] = blas.mm(r, _rows(w)) * dt
    q = np.zeros(N)
    q[V], q[TH] = ACC * ACC * dt, GYRO * GYRO * dt
    p[:] = blas.mm(blas.mm(phi, p), phi.T) + np.diag(q)


@functools.cache
def _compiled():
    """(`told`, `stepped`) compiled on the arrays they are given, numpy's own till each C is held."""
    from tools.cores import bodied
    return bodied.on_args(told, 'ins_told', (0, 1, 2)), bodied.on_args(stepped, 'ins_stepped', tuple(range(8)))


def rates(nav, w, dice, dt):
    """Body rates `w` as the law reads them: the gyro's, less what the filter has learnt of it."""
    import numpy as np
    noise = GYRO / math.sqrt(2.0 * dt)
    return _compiled()[0](nav['x'], np.asarray(w, float), np.asarray([noise * dice.gauss(0.0, 1.0) for _ in range(3)]))


def carried(nav, turn, w, f, dice, dt):
    """The errors and their covariance `dt` s on: the craft at `turn` (body to world) turning at `w` (body),
    its specific force `f` (world)."""
    import numpy as np
    drift, turned = (np.asarray([s * math.sqrt(dt) * dice.gauss(0.0, 1.0) for _ in range(3)]) for s in (ACC, GYRO))
    _compiled()[1](nav['x'], nav['p'], np.asarray(turn, float), np.asarray(w, float), np.asarray(f, float), drift,
                   turned, dt)


def _drawn_in(nav, h, y, sigma):
    """A fix through `h` (3, N) reading `y` (the estimate less the fix) at `sigma`: its correction off the errors."""
    import numpy as np
    from machine import blas
    p = nav['p']
    k = blas.mm(blas.mm(p, h.T), blas.inv(blas.mm(blas.mm(h, p), h.T) + sigma * sigma * np.eye(3)))
    nav['x'] -= blas.mm(k, y)
    p[:] = blas.mm(np.eye(N) - blas.mm(k, h), p)


def fixed(nav, dv, sigma):
    """An RTK speed fix whose speed reads `dv` (m/s) less than the estimate's, `sigma` its noise."""
    import numpy as np
    h = np.zeros((3, N))
    h[:, V] = np.eye(3)
    _drawn_in(nav, h, np.asarray(dv, float), sigma)


def sighted(nav, dth, sigma):
    """The star camera's attitude reading `dth` (rad, world) less than the estimate's, `sigma` its noise."""
    import numpy as np
    h = np.zeros((3, N))
    h[:, TH] = np.eye(3)
    _drawn_in(nav, h, np.asarray(dth, float), sigma)


def headed(nav, dice):
    """The magnetometer's heading (the BNO085's rotation vector): the attitude's error about up drawn in, the
    reading's spread on it and its flight's offset (a state of the filter's own: learnt as the craft moves)."""
    import numpy as np
    from machine import blas
    h = np.zeros((1, N))
    h[0, TH.start + 1], h[0, M.start] = 1.0, -1.0
    p = nav['p']
    y = nav['x'][TH.start + 1] - nav['x'][M.start] - dice.gauss(0.0, MAG[1])
    k = blas.mm(p, h.T) / float(blas.mm(blas.mm(h, p), h.T)[0, 0] + MAG[1] * MAG[1])
    nav['x'] -= (k * y).ravel()
    p[:] = blas.mm(np.eye(N) - blas.mm(k, h), p)


def learnt(nav):
    """(offset off rad/s, S off - its largest share -, offset's spread, S's spread) as the filter holds them."""
    import numpy as np
    from machine import blas
    x, p = nav['x'], np.diag(nav['p'])
    return (float(blas.norm(x[B])), float(np.max(np.abs(x[S]))), float(np.sqrt(np.max(p[B]))),
            float(np.sqrt(np.max(p[S]))))
