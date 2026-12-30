"""The heliquad's arms as they give in flight: they bend and twist under their rotors, in real time.

    gives = arms.Arms()                                      # still and straight
    shafts, spots, goes = gives.stands()                     # each rotor's shaft and its hub, m, as the arms have them now, and how fast each goes along its shaft, m/s
    gives.step(rows, speeds, spin, many)                     # so many STEP_S on under each rotor's (thrust, drag) `rows`, the motors' speeds and the craft's own turn, rad/s
    told = gives.told()                                      # how far each hub has turned and gone: what a picture bends the arms by

As the board's thermal observer is a few nodes of the heat's own field, this is a few modes of the frame's finite elements (`tools.render.heliquad_flexed`, laid in `flex_rows`), stepped by
`aircraft.flexed`. What loads a hub is its rotor's thrust and drag, and what its disc's own spin does as the craft turns: a roll twists the four arms, each against the one beside it, and no
moment of that reaches the craft as a whole. What a hub gives comes back to its rotor: a shaft that leans takes its thrust along, a hub that goes along its shaft meets the air it goes into.
"""
import functools

from machine.aircraft import flexed
from machine.aircraft.heliquad import flex_rows
from machine.aircraft.heliquad.airframe import ROTOR_AT, SHAFTS, SPINS, WHIRL
from machine.aircraft.quad import STEP_S

#: How many of the frame's modes are stepped, to 90 Hz; the rest answer at once (`flexed.Flexed`).
STEPPED = 18


@functools.cache
def rows():
    """The frame's modes at its four hubs as `flexed.Flexed` is begun on them."""
    import numpy as np
    return {key: np.array(getattr(flex_rows, key.upper()), float) for key in ('hz', 'damping', 'shapes', 'give')}


class Arms:

    """The arms of one heliquad, still and straight till they are loaded."""

    def __init__(self):
        import numpy as np
        self.loads, self._flex = np.zeros((len(ROTOR_AT), 6)), flexed.Flexed(rows(), STEP_S, STEPPED, 'heliquad')

    def reset(self):
        """The arms let go."""
        self._flex.reset()

    def stands(self):
        """([each rotor's shaft], [its hub, m], [how fast that goes along its shaft, m/s])."""
        shafts, spots, goes = [], [], []
        for (_sx, sy, sz), (x, y, z), (tx, ty, tz), (ux, uy, uz), (_vx, vy, vz) in zip(
                SHAFTS, ROTOR_AT, self._flex.turn.tolist(), self._flex.move.tolist(), self._flex.moving.tolist()):
            shafts.append((ty * sz - tz * sy, sy - tx * sz, sz + tx * sy))                          # turned by what little the hub has: s + t x s
            spots.append((x + ux, y + uy, z + uz))
            goes.append(vy * sy + vz * sz)
        return shafts, spots, goes

    def step(self, rows_, speeds, spin, many=1):
        """`many` STEP_S on, the loads held."""
        p, q, r = spin
        for load, (thrust, drag), w, (_x, sy, sz), way in zip(self.loads, rows_, speeds, SHAFTS, SPINS):
            whirl = way * WHIRL * w                                                                 # a disc turns against its drag: what holds back a turn of its shaft
            load[:] = 0.0, thrust * sy, thrust * sz, whirl * (q * sz - r * sy), way * drag * sy - whirl * p * sz, way * drag * sz + whirl * p * sy
        for _ in range(many):
            self._flex.step(self.loads)

    def told(self):
        """How far each hub has turned, rad, and gone, m (`flexed.Flexed.told`)."""
        return self._flex.told()
