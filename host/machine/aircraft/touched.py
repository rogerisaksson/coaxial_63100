"""What of a craft bears on the floor, rubs it and falls on it, told for its sound.

    bore = touched.Bore(touched.rubbing(model, {shape: how much of its hold it rubs the floor with, a share}, floor))
    u, v, w = touched.goes(turn, at, speeds, place)      # how fast a frame goes at a place of it, m/s in the world
    bore.took(now, newton, ((shape, (u, v, w)), ...))    # a simulator's step (`quad.Sky._struck`): how hard the floor bears it, how fast each shape on that goes there
    watt, slides, newton, fell = bore.told(now)          # over the last TOLD_S: what the rubbing takes, how fast that slides, how hard all of it bears, how fast a part
                                                         # that came down on the floor fell

What touches bears a like share each of what the floor bears. A blade on the floor is not told: its own sound goes by how deep its tip is. A wheel rolls, and rubs with
a hundredth of its hold (ROLLS).
"""
import collections
import math

#: A state is told each of these, s, and what bears on the floor over the last of them; the simulator's step.
TOLD_S, STEP_S = 0.02, 0.002
STEPS = round(TOLD_S / STEP_S)
#: How much of its hold a wheel rubs with, a share: assumed.
ROLLS = 0.01
#: What goes slower than this stands, m/s: the simulator's own hold creeps by a millimetre a second under a craft at rest, and was heard to tick.
STANDS_M_S = 0.01
#: Nothing on the floor.
NOTHING = (0.0, 0.0, 0.0, 0.0)

#: A part that rubs the floor is told a place of it every RUB_S, s, and each place so long after, SPARKS_S: its sparks' life.
RUB_S, SPARKS_S = 0.01, 0.4


def sparked(scrapes, now):
    """((s ago, x, z, u, w), ...) of the floor rubbed in the last SPARKS_S to `now`, of the `scrapes` kept."""
    return tuple((now - t, *rest) for t, *rest in scrapes if now - t < SPARKS_S) if scrapes else ()


def rubbing(model, shares, floor):
    """{shape: what it rubs the `floor` with of what that bears} by its share in `shares`: its friction there, the world `model`'s, of the two shapes' the one laid before the
    other, or the larger."""
    laid = list(zip(model.geom_priority.tolist(), model.geom_friction[:, 0].tolist()))
    under = laid[floor]
    return {g: share * hold for g, own in enumerate(laid) for share in (shares.get(g),) if share is not None for _before, hold in (max(own, under),)}


def goes(turn, at, speeds, place):
    """(u, v, w), m/s in the world: how fast a frame goes at `place`, m, its middle `at`, turned by `turn`'s nine, at `speeds`, m/s and rad/s about its own axes."""
    rx, ry, rz = place[0] - at[0], place[1] - at[1], place[2] - at[2]
    wx = turn[0] * speeds[3] + turn[1] * speeds[4] + turn[2] * speeds[5]
    wy = turn[3] * speeds[3] + turn[4] * speeds[4] + turn[5] * speeds[5]
    wz = turn[6] * speeds[3] + turn[7] * speeds[4] + turn[8] * speeds[5]
    return speeds[0] + wy * rz - wz * ry, speeds[1] + wz * rx - wx * rz, speeds[2] + wx * ry - wy * rx


class Bore:

    """What bears on the floor, a simulator's step each, the last TOLD_S of them: (when, what is on it, W, W by m/s, N, m/s fell) a row."""

    def __init__(self, rubs):
        self.rubs = rubs
        self.kept = collections.deque(maxlen=STEPS)

    def clear(self):
        """Nothing on the floor yet."""
        self.kept.clear()

    def took(self, now, newton, on, gains=0.0):
        """The step made to `now` kept: the floor bears `newton`, `on` it ((shape, how fast it goes there), ...), as what it met there changed its fall by `gains`,
        m/s in the step."""
        on = [(part, rub, v, slides * (slides > STANDS_M_S)) for part, (u, v, w) in on for rub, slides in ((self.rubs.get(part), math.hypot(u, w)),) if rub is not None]
        if not on:
            return
        was = self.kept[-1][1] if self.kept and now - self.kept[-1][0] < 1.5 * STEP_S else ()
        watt = newton * sum(rub * slides for _part, rub, _v, slides in on) / len(on)
        by = watt * sum(slides for _part, _rub, _v, slides in on) / len(on)
        fell = max([gains - v for part, _rub, v, _slides in on if part not in was], default=0.0)
        self.kept.append((now, [part for part, *_rest in on], watt, by, newton, max(0.0, fell)))

    def told(self, now):
        """(W, m/s, N, m/s) over the last TOLD_S to `now`: the rubbing's and the bearing's means, how fast what rubs slides, the hardest fall."""
        rows = [row for row in self.kept if row[0] > now - TOLD_S + 0.5 * STEP_S]
        if not rows:
            return NOTHING
        _when, _on, watt, by, newton, fell = zip(*rows)
        return sum(watt) / STEPS, sum(by) / max(sum(watt), 1e-12), sum(newton) / STEPS, max(fell)
