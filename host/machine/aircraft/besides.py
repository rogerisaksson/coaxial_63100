"""What turns and pushes a craft besides its own doing, read off its rates and its speed.

    other = Besides(spin, vel)                    # from how it turns and goes now
    other.step(spin, vel, turns, pulls, dt)       # `dt` s on, where it turns itself by `turns`, rad/s^2, and pulls itself by `pulls`, m/s^2
    other.swings, other.pushes                    # what else does, rad/s^2 about its own axes and m/s^2 in the world
"""

#: How quickly what turns it and what pushes it is read, rad/s.
SWUNG, PUSHED = 60.0, 10.0
NOTHING = 0.0, 0.0, 0.0


def _read(was, more, now, by, *, quick, dt):
    """(a rate `was` read as, `dt` s on beside what it is `now`, where its craft changes it `by` itself; what `more` changes it), as `quick` as that, rad/s."""
    off = [a - b for a, b in zip(now, was)]
    return (tuple(w + dt * (b + m + 2.0 * quick * o) for w, b, m, o in zip(was, by, more, off)),
            tuple(m + dt * quick * quick * o for m, o in zip(more, off)))


class Besides:

    """What a craft's rates and its speed tell of what it does not do itself."""

    def __init__(self, spin, vel):
        self.spun, self.swings, self.went, self.pushes = tuple(spin), NOTHING, tuple(vel), NOTHING

    def step(self, spin, vel, turns, pulls, dt):
        """`dt` s on."""
        self.spun, self.swings = _read(self.spun, self.swings, spin, turns, quick=SWUNG, dt=dt)
        self.went, self.pushes = _read(self.went, self.pushes, vel, pulls, quick=PUSHED, dt=dt)
