"""The heliquad's electronic shafts: a side's two rotors held in step, their blades in one air.

    shaft = Shaft()
    asks = shaft.asked(rotors, speeds, dt)     # each loop's speed for a tick, rad/s: a side's slower rotor sets its pace
    rad = shaft.parted(rotors)                 # how far a front rotor's phase and its rear one's part, rad of the rotor

A front rotor and the one behind it turn opposite ways and their discs cross along one line between them: a quarter of a turn apart their
blades are never nearer than 129 mm there, and meet once they have slipped by eighty degrees. No belt goes between them, so each
board's own position sensor tells its motor's angle, and the converter that tells the four their speed trims each by how far it is
from a shaft turned in a number: it runs on at the speed the law asks, and slower as far as its slower rotor lags - one out of
torque takes the other down with it. The two sides' rotors never reach each other, so each side has a shaft of its own: a roll
loads the whole of one side, and on one shaft for all four it parted the pairs by 77 degrees.

A motor's place is its blades' place: the belt is 2 to 1 and a rotor has two blades (`heliquad_form.solved`). A sensor that sticks is found out by the drive's observer, that has counted the same
motor's turns all along, and that count leads the rotor on (`Placed`). Switched off (`on`), nothing holds a side's two in step, and their blades meet.

A rotor turns with 1.5 N m s, and its blades' load goes from none to all its drive has in 40 ms: a loop that waits for the speed to fall gives that too late, 2 % of the speed gone, and
what is slow asks more pitch, that loads it more. So each loop is told its load ahead (`Shaft.fed`), as the law reckons it of the pitch it asks.
"""
import math

from machine.aircraft import heliquad, heliquad_form as form
from machine.aircraft.heliquad.airframe import GOV_RAD_S, ROTOR
from terminal.views.quad import drives

#: A shaft runs no more than AHEAD rad/s faster than its slower rotor turns - what asks that one's motor for all it has -, and
#: slower by PACE rad/s a rad that one lags; its speed changes by no more than SLEW, rad/s^2; a rotor is asked HOLD rad/s more a
#: rad it lags: its loop feeds the setpoint's own slope ahead, so that is torque at once. On 45 a shuttle's stops parted a
#: front rotor and the rear one by 72 degrees and the cube's by 101, on 120 by 20 and 34. No more than TRIM of the shaft's own speed is asked
#: besides: two that start a quarter turn apart are led into step at their idle, gently - all of it asked at once took a hundred amps, and a sensorless
#: motor lost its rotor.
AHEAD, PACE, HOLD, SLEW, TRIM = 60.0, 60.0, 120.0, 4000.0, 0.3
#: The rotors' speeds' own loops on their boards, Hz, and how many times the slew of a propeller's (`quad.flight.arm`) their asks have: all of a drive's torque, not half. At a helicopter's 3 Hz
#: a side's two parted by 90 deg in the course's second bend; with half the torque's slew, told its load or not, the same.
LOOP_HZ, SLEWS = 16.0, 2.0
#: A loop's answer to a radian a second it is off, N m; how fast what it has learnt of its load comes to that, 1/s (`machine.rig.parts.SpeedPI`: by the slope of the drag it was laid on).
GIVES, LEARNS = math.tau * LOOP_HZ * ROTOR.j, (ROTOR.b + 2.0 * ROTOR.drag * GOV_RAD_S) / ROTOR.j


#: How far a motor's place by its board's sensor may be from where its observer has counted it to, rad, before the sensor is taken for broken; how much of what the two are apart as a rule is
#: learned a tick: what the observer lags by goes with its current.
STRAYS, LEARNS_OFF = 0.35, 0.02


def off(a, b):
    """How far the angle `a` is on from `b`, rad, the nearest way round: a board's sensor knows its motor's one turn, and that is a blade's place on to
    the next. By the turns counted besides, rotors put on their pad at rest were asked back over all those their shaft had made, and never started."""
    return math.remainder(a - b, math.tau)


def dead(rotor):
    """Whether a `rotor`'s drive gives nothing: its board let it go, or dropped it."""
    return rotor['run'] != drives.DRIVEN or rotor['fault'] is not None


class Placed:

    """Where one rotor's motor stands, rad within its turn, as its board tells it: by the position sensor there, that reads the magnet on the motor's end. The drive's observer counts that motor's
    turns besides, and where the sensor parts from that it is taken for broken, and the place is the count's from there on. A drive that is dead counts nothing: its sensor alone tells how its
    belt turns it."""

    def __init__(self):
        #: How far the sensor is past the observer's count, rad, and whether that count leads; None where there is none.
        self.count = None

    def stopped(self):
        """The motor let run down: its observer counts anew as it is started, and by what stands then."""
        self.count = None

    def told(self, rotor):
        """The place now of a `rotor` a pass has turned (`stand.PASS_ROW`'s last two), from its 'zero': where the magnet stood as its blades were put on."""
        sensor, counted = rotor['placed']
        sensor = rotor.get('stuck', sensor)
        if dead(rotor):
            self.stopped()
            return sensor - rotor['zero']
        ahead, leads = self.count or (off(sensor, counted), False)
        strays = off(sensor, counted + ahead)
        leads = leads or abs(strays) > STRAYS
        ahead += LEARNS_OFF * strays * (not leads)
        self.count = ahead, leads
        return (counted + ahead if leads else sensor) - rotor['zero']


class Side:

    """One shaft's angle and speed, of its motors', rad and rad/s, while it is `held`: driving a side's two. Let go as they are, it takes hold of them where they
    then are."""

    def __init__(self):
        self.angle, self.w, self.held = 0.0, 0.0, False

    def caught(self, rotors, places):
        """The shaft laid where its rotors are, where it was not held: amid their `places`, rad, at their mean speed."""
        if not self.held:
            first, n = places[0], len(rotors)
            self.angle = (first + sum(off(place, first) for place in places) / n) % math.tau
            self.w, self.held = sum(r['w'] for r in rotors) / n, True

    def asked(self, rotors, places, speed, dt):
        """The rotors' speeds for a tick of `dt` s on the way to `speed`, rad/s: the shaft's, each with what it lags by made good, by the `places` their boards tell, rad."""
        self.caught(rotors, places)
        lags = [off(self.angle, place) for place in places]
        pace = min(speed, min(r['w'] for r in rotors) + AHEAD) - PACE * max(0.0, *lags)
        self.w += max(-SLEW * dt, min(SLEW * dt, pace - self.w))
        self.angle = (self.angle + self.w * dt) % math.tau
        return [self.w + max(-TRIM * self.w, min(TRIM * self.w, HOLD * lag)) for lag in lags]


class Shaft:

    """The craft's two shafts, the left side's and the right's (`heliquad_form.ROTORS`)."""

    def __init__(self):
        self.sides = [(Side(), [k for k, (_name, on, _end, _ahead) in enumerate(form.ROTORS) if on == side]) for side in (-1.0, 1.0)]
        self.learnt, self.on, self.placed, self.places = None, True, [Placed() for _ in form.ROTORS], [0.0] * len(form.ROTORS)

    def _looked(self, rotors):
        """Where each rotor's motor stands now, rad, as its board tells it (`Placed`); as it turns where no pass has told of it yet."""
        self.places = [placed.told(rotor) if 'placed' in rotor else rotor['angle'] for placed, rotor in zip(self.placed, rotors)]
        return self.places

    def caught(self, rotors):
        """Each shaft laid where its rotors are (`Side.caught`)."""
        places = self._looked(rotors)
        for side, own in self.sides:
            side.caught([rotors[k] for k in own], [places[k] for k in own])

    def let_go(self):
        """Neither shaft on its rotors: they run down, or are being started, each on its own."""
        self.learnt = None
        for side, _own in self.sides:
            side.held = False
        for placed in self.placed:
            placed.stopped()

    def limits(self, _limits):
        """None: what a rotor lags by, its shaft waits for (`Side.asked`), so the law is told no limit of a drive."""

    def asked(self, rotors, answer, dt):
        """The four's speeds for a tick of `dt` s on the way to the law's `answer`'s, rad/s (`Side.asked`), each told its load ahead (`fed`)."""
        out, apart, places = list(answer.speeds), set(getattr(answer, 'apart', ())), self.places
        for side, own in self.sides:
            if not self.on or apart.intersection(own):     # switched off; or a rotor lost, and the law itself leads the one beside it
                side.held = False
                continue
            for k, ask in zip(own, side.asked([rotors[k] for k in own], [places[k] for k in own], answer.speeds[own[0]], dt)):
                out[k] = ask
        return [ask + more for ask, more in zip(out, self.fed(answer.loads, dt))]

    def tells(self, rotors, _told):
        """What the law is told of the drives as it flies: what each gives, N m ('borne'), which are 'dead', and how far each motor is past the one it shares its side with, by their boards'
        sensors, rad of a rotor ('parted')."""
        parted, places = [0.0] * len(rotors), self._looked(rotors)
        for _side, (a, b) in self.sides:
            parted[a] = off(places[a], places[b]) / heliquad.GEAR
            parted[b] = -parted[a]
        return {'borne': [ROTOR.kt * rotor['iq'] for rotor in rotors], 'dead': [dead(rotor) for rotor in rotors], 'parted': parted}

    def fed(self, loads, dt):
        """How much faster each loop is asked to go, rad/s, that it gives at once what its blades take, `loads` N m, of what it has not learnt yet: by its own answer to a speed it is off."""
        learnt = self.learnt or loads
        self.learnt = [had + (load - had) * min(1.0, LEARNS * dt) for had, load in zip(learnt, loads)]
        return [(load - had) / GIVES for had, load in zip(learnt, loads)]

    def parted(self, rotors):
        """How far a front rotor's phase and that of the one behind it part, rad of the rotor: the worse side's."""
        return max(abs(off(rotors[a]['angle'], rotors[b]['angle'])) for _side, (a, b) in self.sides) / heliquad.GEAR
