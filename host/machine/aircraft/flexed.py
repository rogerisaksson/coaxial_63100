"""A frame that gives in real time: a few modes stepped exactly, what the rest give at once.

    rows = shells.reduced(frame, hubs, many=24)       # off its finite elements (`tools.render.shells`), kept a craft
    flex = flexed.Flexed(rows, tick, stepped=8)       # its first modes stepped each `tick`, s
    flex.step(loads)                                  # (n, 6): each hub's force, N, and moment, N m, the frame's axes
    flex.turn, flex.move, flex.turning, flex.moving   # rad, m, rad/s and m/s, a row a hub
    flex.modes                                        # each stepped mode's own speed, sqrt(kg) m/s

As the board's thermal observer is a few nodes of the heat's own field, this is a few modes of the frame's: thousands of elements
bend as a handful of swings, each a spring and a mass of its own that the others do not touch. A mode's step is its own
motion solved over the tick, its load held, so no tick is too long for it. The modes past those stepped answer faster than
the tick: they are taken as already there, a `give` a hub, and the hubs stand under a lasting load where the whole of the
elements have them. The frame's move as one stiff body is the plant's own and is not in it: a load that only hurries the
frame on bends it by what its own mass holds back.
"""
import functools
import math

from machine import blas, libm


def paced(hz, damping, tick):
    """(own, own by speed, speed by own, speed) of a swing at `hz` a `tick` on, from how far it is off where its load holds it."""
    import numpy as np
    w = 2.0 * math.pi * np.asarray(hz, float)
    a, z = np.asarray(damping, float) * w, np.asarray(damping, float)
    b = w * np.sqrt(1.0 - z * z)
    e, c, s = libm.exp(-a * tick), libm.cos(b * tick), libm.sin(b * tick)
    return np.stack([e * (c + a / b * s), e * s / b, -e * w * w / b * s, e * (c - a / b * s)])


def step_arrays(mem, loads, out, shapes, pace, soft, give):
    """A tick of the modes: `mem` (own (m,), speeds (m,)) on under `loads` (6 n,), `out` (moved (6 n,), going (6 n,)) of the hubs."""
    m = pace.shape[1]
    own, speed = mem[:m], mem[m:]
    held = blas.mm(shapes.T, loads) * soft
    off = own - held
    now, going = held + pace[0] * off + pace[1] * speed, pace[2] * off + pace[3] * speed
    n = loads.shape[0]
    out[:n] = blas.mm(shapes, now) + blas.mm(give, loads)
    out[n:] = blas.mm(shapes, going)
    mem[:m], mem[m:] = now, going


@functools.lru_cache(maxsize=None)
def _stepper(called):
    """`step_arrays` compiled as the core `called`, one for every frame of its size."""
    from tools.cores import bodied
    return bodied.on_args(step_arrays, called, (0, 1, 2, 3, 4, 5, 6))


class Flexed:

    """The frame of `rows` (`tools.render.shells.reduced`) at its hubs, its first `stepped` modes stepped each `tick` s: still till it is loaded."""

    def __init__(self, rows, tick, stepped=8, name='frame'):
        import numpy as np
        hz, shapes = np.asarray(rows['hz'], float), np.asarray(rows['shapes'], float)
        self.stepped, self.hubs = min(stepped, len(hz)), len(shapes) // 6
        m, soft = self.stepped, 1.0 / libm.sq(2.0 * math.pi * hz)
        self._shapes = np.ascontiguousarray(shapes[:, :m])
        self._pace = np.ascontiguousarray(paced(hz[:m], np.asarray(rows['damping'], float)[:m], tick))
        self._soft = np.ascontiguousarray(soft[:m])
        self._give = np.ascontiguousarray(np.asarray(rows['give'], float) - blas.mm(self._shapes * self._soft, self._shapes.T))
        self._mem, self._loads, self._out = np.zeros(2 * m), np.zeros(len(shapes)), np.zeros(2 * len(shapes))
        self._step = _stepper('flexed_%s_%d_%d' % (name, len(shapes), m))

    def step(self, loads):
        """A tick on under `loads` (n, 6), a hub's force and moment a row."""
        self._loads[:] = loads.reshape(-1)
        self._step(self._mem, self._loads, self._out, self._shapes, self._pace, self._soft, self._give)

    def reset(self):
        """The frame let go, still and straight."""
        self._mem[:], self._out[:] = 0.0, 0.0

    def _row(self, late, turned):
        """The hubs' rows of `_out`: their rates where `late`, their turns where `turned`."""
        n = 6 * self.hubs
        return self._out[late * n:late * n + n].reshape(self.hubs, 6)[:, 3 * turned:3 * turned + 3]

    @property
    def move(self):
        """How far each hub has given, m."""
        return self._row(0, 0)

    @property
    def turn(self):
        """How far each hub has turned, rad."""
        return self._row(0, 1)

    @property
    def moving(self):
        """How fast each hub gives, m/s."""
        return self._row(1, 0)

    @property
    def turning(self):
        """How fast each hub turns, rad/s."""
        return self._row(1, 1)

    @property
    def modes(self):
        """Each stepped mode's own speed, sqrt(kg) m/s."""
        return self._mem[self.stepped:]

    def told(self):
        """What a sky says of it (`Sky.state()['flex']`): the hubs' rows and the modes' speeds, its own from here on."""
        return {'turn': self.turn.copy(), 'move': self.move.copy(), 'turning': self.turning.copy(), 'moving': self.moving.copy(),
                'modes': self.modes.copy()}


@functools.lru_cache(maxsize=None)
def rigid(hubs, modes=0):
    """`Flexed.told` of a frame that does not give: every row nought, laid once and read alone."""
    import numpy as np
    out = {**{key: np.zeros((hubs, 3)) for key in ('turn', 'move', 'turning', 'moving')}, 'modes': np.zeros(modes)}
    for row in out.values():
        row.setflags(write=False)
    return out
