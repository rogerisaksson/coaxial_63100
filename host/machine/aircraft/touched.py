"""What of a craft bears on the floor, rubs it and falls on it, told for its sound.

    bore = touched.bore(model, names, deep, floor, touched.DRAGS, touched.DRAGS)    # of the shapes that may touch: its skids as they go over the floor, its other parts
    bore = touched.bore(.., touched.Wheeled({'skid1': 1, 'skid3': 2, 'skid0': 4}, 0.0117, 0.25), touched.SCRAPES)    # ... on wheels
    u, v, w = touched.goes(turn, at, speeds, place)      # how fast a frame goes at a place of it, m/s in the world
    bore.took(now, newton, ((shape, (u, v, w)), ...))    # a simulator's step (`quad.Sky._struck`): how hard the floor bears it, how fast each shape on that goes there
    watt, slides, newton, fell, skin = bore.told(now)    # over the last TOLD_S: what the rubbing takes, how fast that slides, how hard all of it bears, how fast a part
                                                         # that came down on the floor fell, how high what rubs it sounds - under none, which of its wheels roll, a bit each
"""
import collections
import functools
import math
import operator
from typing import NamedTuple

from machine import libm

#: A state is told each of these, s, and what bears on the floor over the last of them; the simulator's step.
TOLD_S, STEP_S = 0.02, 0.002
STEPS = round(TOLD_S / STEP_S)
#: How what touches goes over the floor: how much of its hold is heard, a share, and how high: a skid drags, a tail's edge scrapes.
DRAGS, SCRAPES = (1.0, 1.0), (0.4, 1.35)
#: A wheel rolls: how much of its hold is heard at ROLLS_M_S under its craft's whole weight, a share; by the squares of its speed and of its load.
ROLLS, ROLLS_M_S = 0.0008, 8.0
#: A fall so fast goes through a wheel's leg whole, m/s, a slower one by its square, a faster one by its root.
LEGS_M_S = 1.0
#: What a runway's bumps swing a craft on its legs by at ROLLS_M_S, a share of its weight, and how long they are, m.
BUMPS, BUMPS_M = 0.2, (0.37, 0.61, 1.03, 1.9)
#: What goes slower than this stands, and what comes down slower than the other stood there, m/s: two steps' gain of its weight.
STANDS_M_S, SETTLES_M_S = 0.01, 0.04
#: So little rubbing is none, W; nothing on the floor.
NONE = 1e-12
NOTHING = (0.0, 0.0, 0.0, 0.0, DRAGS[1])

#: A part that rubs the floor is told a place of it every RUB_S, s, and each place so long after, SPARKS_S: its sparks' life; slower than the last it throws none, m/s.
RUB_S, SPARKS_S, SPARKS_M_S = 0.01, 0.4, 3.0


class Wheeled(NamedTuple):

    """A craft on wheels: which of them each of its shapes is, {its name: a bit}; how far it sinks on its legs as it stands, m, and how its swing on them is damped, a share."""

    bits: dict
    sag_m: float
    damp: float

    def goes(self):
        """How each goes over the floor: (the share of its hold heard, its bit under none)."""
        return {name: (ROLLS, -float(bit)) for name, bit in self.bits.items()}


def sparked(scrapes, now):
    """((s ago, x, z, u, w), ...) of the floor rubbed so fast that it sparks, in the last SPARKS_S to `now`, of the `scrapes` kept."""
    return tuple((now - t, x, z, u, w) for t, x, z, u, w in scrapes if now - t < SPARKS_S and math.hypot(u, w) > SPARKS_M_S) if scrapes else ()


def rubbing(model, shares, floor):
    """{shape: what it rubs the `floor` with of what that bears} by its share in `shares`."""
    laid = list(zip(model.geom_priority.tolist(), model.geom_friction[:, 0].tolist()))
    under = laid[floor]
    return {g: share * hold for g, own in enumerate(laid) for share in (shares.get(g),) if share is not None for _before, hold in (max(own, under),)}


def goes(turn, at, speeds, place):
    """(u, v, w), m/s in the world."""
    rx, ry, rz = place[0] - at[0], place[1] - at[1], place[2] - at[2]
    wx = turn[0] * speeds[3] + turn[1] * speeds[4] + turn[2] * speeds[5]
    wy = turn[3] * speeds[3] + turn[4] * speeds[4] + turn[5] * speeds[5]
    wz = turn[6] * speeds[3] + turn[7] * speeds[4] + turn[8] * speeds[5]
    return speeds[0] + wy * rz - wz * ry, speeds[1] + wz * rx - wx * rz, speeds[2] + wx * ry - wy * rx


def bore(model, names, deep, floor, skids, parts):
    """A `Bore` of the shapes of `model` that may touch its `floor`, each as it goes over that (DRAGS)."""
    gravity = abs(float(model.opt.gravity[1]))
    feet, legs = (skids.goes(), Legs(gravity / skids.sag_m, skids.damp)) if isinstance(skids, Wheeled) else (dict.fromkeys((name for name in names if name.startswith('skid')), skids), None)
    how = [(g, *(feet.get(name) or parts)) for g, name in enumerate(names) if name in deep and not name.startswith('disc')]
    return Bore(rubbing(model, {g: share for g, share, _high in how}, floor), {g: high for g, _share, high in how}, float(model.body_mass.sum()) * gravity, legs)


def _fell(rows, was, gains):
    """How fast the fastest of the `rows` on the floor that `was` not there came down, m/s, what its weight `gains` a step with it: one that settles not at all."""
    return max((gains - v for part, _rub, v, _slides in rows if part not in was and gains - v > SETTLES_M_S), default=0.0)


def _through(fell):
    """What of a fall at `fell` m/s goes through a leg into what stands on that, m/s."""
    share = fell / LEGS_M_S
    return LEGS_M_S * min(share * share, math.sqrt(share))


class Legs:

    """What a runway's bumps sway a craft by on its legs, a spring by their `stiff`, 1/s^2, and damped by a share."""

    def __init__(self, stiff, damp):
        self.stiff, self.damps, self.gone = stiff, 2.0 * damp * math.sqrt(stiff), 0.0
        self.rests()

    def rests(self):
        """Still, nothing of them swinging."""
        self.sways, self.goes = 0.0, 0.0

    def bears(self, load, speed):
        """The share of its weight on its wheels a step on at `speed`, m/s, `load` of it there by the simulator, whose floor is even."""
        self.gone += speed * STEP_S
        rough = BUMPS * speed / ROLLS_M_S * sum(libm.sin(math.tau * (self.gone / long_ + k / math.e)) for k, long_ in enumerate(BUMPS_M)) / math.sqrt(0.5 * len(BUMPS_M))
        self.goes += STEP_S * (self.stiff * (rough - self.sways) - self.damps * self.goes)
        self.sways += STEP_S * self.goes
        return max(0.0, load + self.sways)


class Bore:

    """What bears on the floor, a simulator's step each, the last TOLD_S of them."""

    def __init__(self, rubs, skins, weighs=1.0, legs=None):
        self.rubs, self.skins, self.weighs = rubs, skins, weighs
        self.wheels, self.legs = {part for part, high in skins.items() if high < 0.0}, legs or Legs(1.0, 1.0)
        self.kept = collections.deque(maxlen=STEPS)

    def clear(self):
        """Nothing on the floor yet."""
        self.kept.clear()
        self.legs.rests()

    def took(self, now, newton, on, gains=0.0):
        """The step made to `now` kept."""
        on = [(part, self.rubs[part], v, slides * (slides > STANDS_M_S)) for part, (u, v, w) in on if part in self.rubs for slides in (math.hypot(u, w),)]
        if not on:
            return
        was = self.kept[-1][1] if self.kept and now - self.kept[-1][0] < 1.5 * STEP_S else ()
        feet, parts = [row for row in on if row[0] in self.wheels], [row for row in on if row[0] not in self.wheels]
        each, goes_ = newton / len(on), sum(slides for *_part, slides in on) / len(on)
        rolled, bits, down = self._rolled(feet, _fell(feet, was, gains), newton, goes_, anew=not was)
        self.kept.append((now, [part for part, *_rest in on], goes_, newton, max(_fell(parts, was, gains), down), rolled, bits, *self._rubbed(parts, each)))

    def _rubbed(self, parts, each):
        """(W the `parts` rub off under `each` N; their skins by what each has of that)."""
        watts = [(each * rub * slides, self.skins[part]) for part, rub, _v, slides in parts]
        return sum(watt for watt, _skin in watts), sum(watt * skin for watt, skin in watts)

    def _rolled(self, feet, fell, newton, speed, *, anew):
        """(What its wheels' roll takes that is heard, W; which of them roll, their bits; how fast a fall goes through its legs, m/s) a step on, the `feet` on the floor, `anew` or still, that `fell` so fast."""
        if not feet:
            return 0.0, 0, 0.0
        if anew:
            self.legs.rests()
        borne = self.legs.bears(newton / self.weighs, speed)
        bits = functools.reduce(operator.or_, (int(-self.skins[part]) for part, *_rest in feet))
        heard = min(borne, math.sqrt(borne))                                   # under more than its weight hardly louder
        return max(rub for _part, rub, *_rest in feet) * self.weighs * libm.sq(heard * speed) / ROLLS_M_S, bits, _through(fell)

    def told(self, now):
        """(W, m/s, N, m/s, a share) over the last TOLD_S to `now`."""
        rows = [row for row in self.kept if row[0] > now - TOLD_S + 0.5 * STEP_S]
        if not rows:
            return NOTHING
        _when, _on, goes_, newton, fell, rolled, bits, rubbed, high = zip(*rows)
        rolling, rubs = sum(rolled), sum(rolled) + sum(rubbed)
        by = sum(speed * (a + b) for speed, a, b in zip(goes_, rolled, rubbed)) / max(rubs, NONE)
        skin = -float(functools.reduce(operator.or_, bits)) if 2.0 * rolling > rubs else sum(high) / max(rubs - rolling, NONE)
        return rubs / STEPS, by, sum(newton) / STEPS, max(fell), skin if rubs > NONE else DRAGS[1]
