"""What of a craft bears on the floor, rubs it and falls on it, told for its sound.

    bore = touched.bore(model, names, deep, floor, touched.DRAGS, touched.DRAGS)    # of the shapes that may touch: its skids as they go over the floor, its other parts
    u, v, w = touched.goes(turn, at, speeds, place)      # how fast a frame goes at a place of it, m/s in the world
    bore.took(now, newton, ((shape, (u, v, w)), ...))    # a simulator's step (`quad.Sky._struck`): how hard the floor bears it, how fast each shape on that goes there
    watt, slides, newton, fell, skin = bore.told(now)    # over the last TOLD_S: what the rubbing takes, how fast that slides, how hard all of it bears, how fast a part
                                                         # that came down on the floor fell, how high what rubs it sounds

What touches bears a like share each of what the floor bears. A blade on the floor is not told: its own sound goes by how deep its tip is. A wheel rolls, and rubs with
a hundredth of its hold (ROLLS).
"""
import collections
import math

#: A state is told each of these, s, and what bears on the floor over the last of them; the simulator's step.
TOLD_S, STEP_S = 0.02, 0.002
STEPS = round(TOLD_S / STEP_S)
#: How what touches goes over the floor: how much of its hold it is heard to rub that with, a share, and how high that sounds over a skid. A skid drags; a soft wheel rolls,
#: rubs with a hundredth of its hold and rumbles; the thin edge of a tail scrapes, less and higher. All but the skid's assumed.
DRAGS, ROLLS, SCRAPES = (1.0, 1.0), (0.01, 0.25), (0.4, 1.35)
#: What goes slower than this stands, m/s: the simulator's own hold creeps by a millimetre a second under a craft at rest, and was heard to tick.
STANDS_M_S = 0.01
#: So little rubbing is none, W; nothing on the floor.
NONE = 1e-12
NOTHING = (0.0, 0.0, 0.0, 0.0, DRAGS[1])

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


def bore(model, names, deep, floor, skids, parts):
    """A `Bore` of the shapes of the world `model` that may touch its `floor`, those of `names` in `deep` but a disc: the `skids` and the other `parts`, each as it goes over that (DRAGS)."""
    how = {g: skids if name.startswith('skid') else parts for g, name in enumerate(names) if name in deep and not name.startswith('disc')}
    return Bore(rubbing(model, {g: share for g, (share, _high) in how.items()}, floor), {g: high for g, (_share, high) in how.items()})


class Bore:

    """What bears on the floor, a simulator's step each, the last TOLD_S of them: (when, what is on it, W, W by m/s, N, m/s fell, W by skin) a row."""

    def __init__(self, rubs, skins):
        self.rubs, self.skins = rubs, skins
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
        high = watt * sum(self.skins[part] for part, *_rest in on) / len(on)
        self.kept.append((now, [part for part, *_rest in on], watt, by, newton, max(0.0, fell), high))

    def told(self, now):
        """(W, m/s, N, m/s, a share) over the last TOLD_S to `now`: the rubbing's and the bearing's means, how fast what rubs slides, the hardest fall, how high it sounds."""
        rows = [row for row in self.kept if row[0] > now - TOLD_S + 0.5 * STEP_S]
        if not rows:
            return NOTHING
        _when, _on, watt, by, newton, fell, high = zip(*rows)
        rubs = sum(watt)
        return rubs / STEPS, sum(by) / max(rubs, NONE), sum(newton) / STEPS, max(fell), (sum(high) / rubs) if rubs > NONE else DRAGS[1]
