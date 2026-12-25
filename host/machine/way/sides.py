"""Which side the robot rolls over toward to get up off the floor: the one with more room.

    m = sides.freer(g)          # m, how much farther the floor is free on its left than on its right; 0 with room on both

Rolled over toward a wall 0.9 m from its head, the robot's upper arm came down against that and held it on its side: it tried
again and again, still lying after 22 s.
"""
import math

#: Where along the robot's length its room is asked, m from its pelvis toward its head: its knees, its pelvis, its shoulders
#: and its hands over its head; and how much of it, off its cocoon, rolling over takes on a side, m: its pelvis moves 0.3 m
#: and its arm comes down 0.6 m in front of its chest.
ALONG_M, TAKES_M = (-0.4, 0.0, 0.45, 1.0), 0.7


def _head(q):
    """The way the robot's head lies from its pelvis along the floor (x, z, a unit) by its pelvis's IMU `q` (`edge.QUAT`)."""
    w, x, j, k = (float(v) for v in q[:4])
    hx, hz = 2.0 * (x * j - w * k), 2.0 * (j * k + w * x)
    long = math.hypot(hx, hz) or 1.0
    return hx / long, hz / long


def freer(g):
    """m, how much farther the floor is free of the robot's things that stand up off it (`cocoon.standing`) on its left than
    on its right as it lies, no more of either than rolling over takes; 0 where both have that, or it knows of none."""
    from machine.senses import edge
    from machine.way import cocoon, furniture
    things = cocoon.standing(g)
    if not things:
        return 0.0
    rooms, at, (hx, hz) = g.get('rooms'), furniture.where(g), _head(g['sense'][edge.QUAT])
    x, z = float(at[0]), float(at[2])
    left, right = (min([TAKES_M] + [cocoon.room(things, (x + m * hx, z + m * hz), (-side * hz, side * hx), rooms) for m in ALONG_M])
                   for side in (1.0, -1.0))
    return left - right
