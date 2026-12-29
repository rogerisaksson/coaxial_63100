"""What of a flight is played when: the craft after its picture, what turns on it by the card's clock.

    score = Score(engine, voice)             # silent till the page shows something of a flight it has the states of
    score.took(states, frames)               # what the page has told since: `told`'s rows, `heard`'s frames
    loud = score.block(wall, on, ahead)      # the next block into the engine's `out`, heard from `wall` on, `ahead` s from now:
                                             # dB(A), or None

A sound goes by its card's clock, block after block, and waits for nothing: what turns on a craft turns in real time, so its pitch
is its own however the page labours. Where in the flight the craft is follows what the page shows then, a little after it: a
time of its own gone faster or slower, never leapt, the states told of the flight read at that; the craft and the ear led after
their places. An ear takes a sound for one with its picture from EARLY_S before it to LATE_S after it.
"""
import bisect
import collections
import ctypes
import math
from typing import NamedTuple

from coaxial.audio import told as flown
from tools.cores import sound

#: What goes unnoticed: a sound this long before its picture, or after it, s (ITU-R BT.1359, its thresholds of detection).
EARLY_S, LATE_S = 0.045, 0.125
#: How much later than its picture the craft is heard, s, and more by a share of how long a frame stands: midway between the two at
#: thirty frames a second, what a terminal takes to draw one in it; at six a frame is seen half its time after its own on the mean.
BEHIND_S, STANDING = 0.03, 0.2
#: How the score stands, one value: nothing heard, or the craft.
SILENT, HEARD = 'nothing heard', 'the craft heard'
#: The states kept of a flight, 2.5 s, of how many scenes, the fewest one is heard of; the frames kept, and those a pace is read over.
STATES, SCENES, FEWEST, FRAMES, RUN = 128, 2, 3, 12, 64
#: A page that has shown nothing for this long stands still, s; so does one whose flight's time went slower than the least pace over
#: this long, s; the pace is read over a run of frames so long, s; its bounds.
STILL_S, STOOD_S, RUN_S, PACES = 0.6, 0.4, 0.45, (0.2, 1.5)
#: The flight's time played: what it is off by made up in this long, s, its rate eased by this share a block, within these bounds.
CAUGHT_S, RATE_EASED, RATES = 0.12, 0.2, (0.0, 2.0)
#: The craft and the ear led: what each is off its place by made up in this long, s, no faster than this over its own speed, m/s; its
#: speed, and a hand's way, eased by this share a block; an ear that leaps so far is another view, m, one so fast between two
#: pictures has been cut, m/s.
LED_S, HASTE_M_S, EASED, LEAP_M, CUT_M_S = 0.15, 15.0, 0.2, 5.0, 40.0
#: A block heard this far off when it was due, s: the card ran dry between; how much of a block's is taken for the clocks' drift.
BROKE_S, DRIFT = 0.03, 0.01
#: A block's time, s; how far past its end the engine is told the craft, s; how many more blocks back it is told of as it begins than
#: its sound takes.
BLOCK_S, TOLD_ON_S, BACK = sound.BLOCK / sound.RATE, sound.STRETCH_S, 4
#: The places in a state's row (`tools.cores.sound.state`): the craft's place, its speed, what comes after.
AT, VEL, REST = 1, 4, 7


class Seen(NamedTuple):

    """What the page shows at a moment: its scene, the flight's time and how fast that goes, the eye's place, its right hand's way,
    its speed."""

    scene: float
    t: float
    rate: float
    place: list
    right: list
    speed: list


class Shown:

    """What the page shows when, off its frames, each (when it is seen, the flight's time, the scene, the eye's place, its right hand's
    way): between two of them the way from one to the next, past the last on at the page's `pace`; `stands` while frames go on and
    the flight's time does not; `behind`, how long after its picture a craft is to be heard. A page that showed nothing for a while,
    or another scene, begins its pace anew."""

    def __init__(self):
        self.frames: collections.deque = collections.deque(maxlen=FRAMES)
        self.run: collections.deque = collections.deque(maxlen=RUN)          # (seen, the flight's time) of those a pace is read over
        self.scene = -1.0
        self.pace, self.stands, self.behind, self.apart = 1.0, False, BEHIND_S, 0.0

    def took(self, frame):
        """A frame told."""
        seen, t, scene, *_eye = frame
        self.frames.append(frame)
        if self.run and (scene != self.scene or not 0.0 < seen - self.run[-1][0] < STILL_S):
            self.run.clear()
        past = [(when, then) for when, then in self.run if seen - when > RUN_S][-1:]          # the run no shorter than it is read over
        kept = past + [(when, then) for when, then in self.run if seen - when <= RUN_S]
        self.run, self.scene = collections.deque([*kept, (seen, t)], RUN), scene
        if not kept:
            return
        since, then = kept[0]
        over, pace = seen - since, (t - then) / (seen - since)
        if pace >= PACES[0]:
            self.pace, self.stands, self.apart = min(PACES[1], pace), False, over / len(kept)
            self.behind = BEHIND_S + STANDING * self.apart
        elif self.stands or over > STOOD_S:
            self.run, self.stands = collections.deque([(seen, t)], RUN), True

    def seen_at(self, wall, now):
        """What is to be `Seen` at `wall` as `now` tells; None where the page stands still or has shown nothing."""
        due = [f for f in self.frames if f[0] <= wall] or list(self.frames)[:1]
        if not due or wall - due[-1][0] > STILL_S or self.stands:
            return None
        own = [f for f in self.frames if f[2] == due[-1][2]]
        k = min(len(own) - 1, max(1, sum(f[0] <= wall for f in own)))
        overdue = max(0.0, now - own[-1][0] - self.apart)             # no later picture yet, a frame's time past the last one's
        return self._between(own[max(0, k - 1)], own[k], max(min(wall, own[k][0]), wall - overdue))

    def _between(self, a, b, wall):
        """What is `Seen` at `wall` on the way from the frame `a` to the one after it, `b`, or on past that."""
        over, on = b[0] - a[0], wall - b[0]
        if over <= 0.0:
            return Seen(b[2], b[1] + self.pace * on, self.pace, b[3:6], b[6:9], [0.0] * 3)
        rate = min(PACES[1], max(0.0, (b[1] - a[1]) / over)) if on <= 0.0 else self.pace
        speed = [(q - p) / over for p, q in zip(a[3:6], b[3:6])]
        speed = speed if math.hypot(*speed) < CUT_M_S else [0.0] * 3
        return Seen(b[2], b[1] + rate * on, rate, [x + v * on for x, v in zip(b[3:6], speed)], b[6:9], speed)


class Led:

    """A place on its way after where it is told to be, at a speed of its own that never leaps."""

    def __init__(self, place, speed):
        self.place, self.speed = list(place), list(speed)

    def on(self, place, speed):
        """A block on toward `place`, which goes at `speed`."""
        off = [(p - x) / LED_S for p, x in zip(place, self.place)]
        most = max(1.0, math.hypot(*off) / HASTE_M_S)
        goes = [v + (s + o / most - v) * EASED for v, s, o in zip(self.speed, speed, off)]
        self.place = [x + 0.5 * (v + g) * BLOCK_S for x, v, g in zip(self.place, self.speed, goes)]
        self.speed = goes


def flight_at(rows, t):
    """The state's row at the flight's time `t` off its `rows`: between two of them, before the first as that, past the last straight
    on."""
    last = rows[-1]
    on = t - last[0]
    if on >= 0.0:
        return [t, *(x + v * on for x, v in zip(last[AT:VEL], last[VEL:REST])), *last[VEL:]]
    k = max(1, bisect.bisect_right(rows, t, key=lambda row: row[0]))
    a, b = rows[k - 1], rows[k]
    s = max(0.0, (t - a[0]) / (b[0] - a[0]))
    return [p + (q - p) * s for p, q in zip(a, b)]


class Score:

    """A craft's sound, block after block; `stage` SILENT or HEARD, one faded before what it plays is changed; `t` where in its flight
    the craft is."""

    def __init__(self, engine, voice):
        self.engine, self.voice, self.stage, self.shown = engine, voice, SILENT, Shown()
        self.flights: dict = {}                                               # a scene's states' rows, by its number
        self.scene, self.t, self.rate, self.base, self.now = -1.0, 0.0, 1.0, 0.0, 0.0
        self.craft, self.ear, self.right = Led((0.0,) * 3, (0.0,) * 3), Led((0.0,) * 3, (0.0,) * 3), [1.0, 0.0, 0.0]

    def took(self, states, frames):
        """What the page has told since: its flight's states, its frames."""
        for raw in states:
            self._kept(raw)
        for frame in frames:
            self.shown.took(frame)

    def _kept(self, raw):
        """A state kept with its scene's: another's, or one come back to, is flown anew."""
        scene, rows = raw[flown.SCENE], self.flights.get(raw[flown.SCENE])
        if rows is None or not 0.0 < raw[flown.T] - rows[-1][0] < STILL_S:
            self.flights.pop(scene, None)
            rows = self.flights[scene] = collections.deque(maxlen=STATES)
        rows.append(self.voice.row(raw))
        if len(self.flights) > SCENES:
            del self.flights[next(iter(self.flights))]

    def _seen(self, wall, now):
        """What of the page is heard at `wall` as `now` tells, None where that is nothing or the flight has not said enough of it."""
        seen = self.shown.seen_at(wall - self.shown.behind, now)
        return seen if seen is not None and len(self.flights.get(seen.scene, ())) >= FEWEST else None

    def _told(self, row, at):
        """The engine told the craft at `at`: the state `row`, where the craft is led to."""
        self.engine.said([at, *self.craft.place, *self.craft.speed, *row[REST:]])

    def _begin(self, seen, wall):
        """What is `seen` taken up from nothing at `wall`: the craft told as far back as its sound comes from."""
        self.scene, self.t, self.rate, self.base, self.now = seen.scene, seen.t, seen.rate, wall, 0.0
        self.ear, self.right, rows = Led(seen.place, seen.speed), seen.right, self.flights[seen.scene]
        self.engine.cut()
        far = math.dist(flight_at(rows, seen.t)[AT:VEL], seen.place) / self.engine.air.c
        for back in range(math.ceil(far / BLOCK_S) + BACK, 0, -1):
            row = flight_at(rows, seen.t - self.rate * back * BLOCK_S)
            self.craft = Led(row[AT:VEL], [v * self.rate for v in row[VEL:REST]])
            self._told(row, TOLD_ON_S - (back - 1) * BLOCK_S)

    def _goes(self, seen):
        """The flight's time, the craft and the ear a block on, after what is `seen`; on as they were where that is nothing."""
        want = self.rate if seen is None else seen.rate + (seen.t - self.t - seen.rate * BLOCK_S) / CAUGHT_S
        self.rate += (min(RATES[1], max(RATES[0], want)) - self.rate) * RATE_EASED
        self.t += self.rate * BLOCK_S
        row = flight_at(self.flights[self.scene], self.t)
        self.craft.on(row[AT:VEL], [v * self.rate for v in row[VEL:REST]])
        self._told(row, self.now + BLOCK_S + TOLD_ON_S)
        self.ear.on(*((self.ear.place, self.ear.speed) if seen is None else (seen.place, seen.speed)))
        hand = [a + (b - a) * EASED for a, b in zip(self.right, self.right if seen is None else seen.right)]
        whole = math.hypot(*hand) or 1.0
        self.right = [a / whole for a in hand]

    def block(self, wall, on=True, ahead=0.0):
        """The next block into the engine's `out`, heard from `wall` on, `ahead` s from now: how loud, dB(A), None where nothing is."""
        astray = wall - self.base - self.now
        if self.stage == HEARD and abs(astray) > BROKE_S:
            self.stage = SILENT                     # the card ran dry: what was played is broken off already
        seen = self._seen(wall + BLOCK_S, wall - ahead) if on else None
        if self.stage == SILENT:
            if seen is None:
                ctypes.memset(self.engine.out, 0, ctypes.sizeof(self.engine.out))
                return None
            self._begin(seen, wall)
            astray = 0.0
        self.base += astray * DRIFT
        goes_on = seen is not None and seen.scene == self.scene and math.dist(seen.place, self.ear.place) < LEAP_M
        was = [*self.ear.place, *self.right, *self.ear.speed]
        self._goes(seen if goes_on else None)
        loud = self.engine.block(self.now, self.now + BLOCK_S, was, [*self.ear.place, *self.right, *self.ear.speed], 1.0 if goes_on else 0.0)
        self.now, self.stage = self.now + BLOCK_S, HEARD if goes_on else SILENT
        return loud
