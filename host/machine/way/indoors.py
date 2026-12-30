"""How softly the robot treads: told to, on its toes first at home, on its heels past the door.

    indoors.told(g, amount)            # how softly it is to tread in the lodge, a share: none till it is told
    indoors.trodden(g, dt)             # a pass: what of that its law is told where it goes (`modal.TREAD`)
"""
from machine.law import modal
from machine.world import room

#: The way over which it treads softer from the lodge's door on in, m; the least time from none of it to all, s: what else ends it, a flight before it, comes at
#: once. The speed asked it treads softly to and the one from which it does none of that, m/s: a runner lands as a runner does. How softly its page tells it to: as
#: a guest does in another's house.
EASE_M, SOFTENS_S, WALKS_M_S, RUNS_M_S, SOFTLY = 0.6, 0.8, 0.9, 1.3, 1.0


def told(g, amount):
    """The robot is told to tread by the share `amount` softly in its lodge."""
    g['tread'] = min(1.0, max(0.0, float(amount)))


def share(x, z):
    """How far in the lodge the place is, a share: none past its walls, all of it EASE_M and more from the gable with the door."""
    within = float(abs(x) < room.WIDE) * float(z > room.FROM)
    return within * min(1.0, max(0.0, (room.TO - z) / EASE_M))


def trodden(g, dt):
    """A pass of `dt` s: its law told how softly it treads now, off where it has itself, how fast it is asked to go, and whether a flight of steps is before it."""
    asked = g.get('asked', (0.0, 0.0, 0.0))
    fast = max(abs(float(asked[0])), abs(float(asked[1])))
    slow = min(1.0, max(0.0, (RUNS_M_S - fast) / (RUNS_M_S - WALKS_M_S)))
    x, _y, z = g['est']['pos']
    want = g['tread'] * share(float(x), float(z)) * slow * float(g.get('flight') is None)
    was, most = float(g['fr'][modal.TREAD]), dt / SOFTENS_S
    g['fr'][modal.TREAD] = was + min(most, max(-most, want - was))
