"""The robot's brake, one value: what it brakes from, when it may stand, what follows.

    b = braking.of(g)                                           # the robot's (`Brake`), NONE with none
    g[braking.KEY] = braking.NONE                               # none any more: what was pending goes with it
    g[braking.KEY] = braking.of(g)._replace(halt=(t0, t1))      # its stand to be said once the robot has halted

Told apart in four flags, a stop's leftovers outlived it: a stand's gait to follow with no stand to come, a brake's gait
still named as the robot stood, and a walk awaited as a scenario laid the robot anew, which then set out by itself.
"""
import typing

#: The robot's brake's place in its session.
KEY = '_brake'


class Brake(typing.NamedTuple):

    """A brake: the gait the robot brakes from (`was`); the times, s, from which its stand is said once it has halted and at
    which it is said anyway (`halt`, None where the brake's own rows say what follows); the gait said after that stand and how
    long after, s (`then`); the gait the robot is slowing to, whether its rows begin anew and the speed it goes in at, m/s
    (`slows`: told before the brake has begun, its legs still to come together)."""

    was: typing.Any = None
    halt: tuple[float, float] | None = None
    then: tuple[typing.Any, float] | None = None
    slows: tuple[typing.Any, bool, float] | None = None


NONE = Brake()


def of(g):
    """The brake of the robot of session `g`."""
    return g.get(KEY) or NONE
