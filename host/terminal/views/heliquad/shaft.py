"""The heliquad's electronic shafts: a side's two rotors held in step, their blades in one air.

    shaft = Shaft()
    asks = shaft.asked(rotors, speeds, dt)     # each loop's speed for a tick, rad/s: a side's slower rotor sets its pace
    rad = shaft.parted(rotors)                 # how far a front rotor's phase and its rear one's part, rad of the rotor
"""
import math

from machine.aircraft import heliquad, heliquad_form as form
from machine.aircraft.heliquad.airframe import GOV_RAD_S, ROTOR
from terminal.views.quad import drives

#: A shaft runs no more than AHEAD rad/s past its slower rotor, slower by PACE rad/s a rad that one lags, at no more than SLEW, rad/s^2; a rotor is asked HOLD rad/s a rad it lags.
AHEAD, PACE, HOLD, SLEW, TRIM = 60.0, 60.0, 120.0, 4000.0, 0.3
#: The rotors' speeds' own loops on their boards, Hz, and how many times a propeller's slew (`quad.flight.arm`) their asks have.
LOOP_HZ, SLEWS = 16.0, 2.0
#: A loop's answer to a radian a second it is off, N m.
GIVES, LEARNS = math.tau * LOOP_HZ * ROTOR.j, (ROTOR.b + 2.0 * ROTOR.drag * GOV_RAD_S) / ROTOR.j


#: How far a motor's place by its sensor may be from its observer's count, rad, before the sensor is taken for broken; how much of their usual gap is learned a tick.
STRAYS, LEARNS_OFF = 0.35, 0.02


def off(a, b):
    """How far the angle `a` is on from `b`, rad, the nearest way round."""
    return math.remainder(a - b, math.tau)


def _unbound(_w):
    """No bound on how quick a rotor is sped up but its shaft's."""
    return math.inf


def dead(rotor):
    """Whether a `rotor`'s drive gives nothing: its board let it go, or dropped it."""
    return rotor['run'] != drives.DRIVEN or rotor['fault'] is not None


class Placed:

    """Where one rotor's motor stands, rad within its turn, as its board tells it."""

    def __init__(self):
        #: How far the sensor is past the observer's count, rad, and whether that count leads; None where there is none.
        self.count = None

    def stopped(self):
        """The motor let run down: its observer counts anew as it is started, and by what stands then."""
        self.count = None

    def told(self, rotor):
        """The place now of a `rotor` a pass has turned (`stand.PASS_ROW`'s last two), from its 'zero'."""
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

    """One shaft's angle and speed, of its motors', rad and rad/s, while it is `held`."""

    def __init__(self):
        self.angle, self.w, self.held = 0.0, 0.0, False

    def caught(self, rotors, places):
        """The shaft laid amid its rotors' `places`, rad, at their mean speed, where it was not held."""
        if not self.held:
            first, n = places[0], len(rotors)
            self.angle = (first + sum(off(place, first) for place in places) / n) % math.tau
            self.w, self.held = sum(r['w'] for r in rotors) / n, True

    def asked(self, rotors, places, speed, dt, softly=_unbound):
        """The rotors' speeds for a tick of `dt` s on the way to `speed`, rad/s, no quicker than `softly` has it."""
        self.caught(rotors, places)
        lags = [off(self.angle, place) for place in places]
        pace = min(speed, min(r['w'] for r in rotors) + AHEAD) - PACE * max(0.0, *lags)
        self.w += max(-SLEW * dt, min(SLEW * dt, softly(self.w) * dt, pace - self.w))
        self.angle = (self.angle + self.w * dt) % math.tau
        return [self.w + max(-TRIM * self.w, min(TRIM * self.w, HOLD * lag)) for lag in lags]


class Shaft:

    """The craft's two shafts, the left side's and the right's (`heliquad_form.ROTORS`)."""

    def __init__(self):
        self.sides = [(Side(), [k for k, (_name, on, _end, _ahead) in enumerate(form.ROTORS) if on == side]) for side in (-1.0, 1.0)]
        self.learnt, self.on, self.placed, self.places = None, True, [Placed() for _ in form.ROTORS], [0.0] * len(form.ROTORS)
        self.softly = _unbound

    def _looked(self, rotors):
        """Where each rotor's motor stands now, rad, as its board tells it (`Placed`)."""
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

    def eased(self, softly):
        """What its rotors are run up by at the most from now on, rad/s^2 at a speed (`helicopter.flight`)."""
        self.softly = softly

    def limits(self, _limits):
        """None: what a rotor lags by, its shaft waits for (`Side.asked`)."""

    def asked(self, rotors, answer, dt):
        """The four's speeds for a tick of `dt` s on the way to the law's `answer`, rad/s."""
        out, apart, places = list(answer.speeds), set(getattr(answer, 'apart', ())), self.places
        for side, own in self.sides:
            if not self.on or apart.intersection(own):     # switched off; or a rotor lost, and the law itself leads the one beside it
                side.held = False
                continue
            for k, ask in zip(own, side.asked([rotors[k] for k in own], [places[k] for k in own], answer.speeds[own[0]], dt, self.softly)):
                out[k] = ask
        return [ask + more for ask, more in zip(out, self.fed(answer.loads, dt))]

    def tells(self, rotors, _told):
        """What the law is told of the drives as it flies."""
        parted, places = [0.0] * len(rotors), self._looked(rotors)
        for _side, (a, b) in self.sides:
            parted[a] = off(places[a], places[b]) / heliquad.GEAR
            parted[b] = -parted[a]
        return {'borne': [ROTOR.kt * rotor['iq'] for rotor in rotors], 'dead': [dead(rotor) for rotor in rotors], 'parted': parted}

    def fed(self, loads, dt):
        """How much faster each loop is asked to go, rad/s."""
        learnt = self.learnt or loads
        self.learnt = [had + (load - had) * min(1.0, LEARNS * dt) for had, load in zip(learnt, loads)]
        return [(load - had) / GIVES for had, load in zip(learnt, loads)]

    def parted(self, rotors):
        """How far a front rotor's phase and that of the one behind it part, rad of the rotor."""
        return max(abs(off(rotors[a]['angle'], rotors[b]['angle'])) for _side, (a, b) in self.sides) / heliquad.GEAR
