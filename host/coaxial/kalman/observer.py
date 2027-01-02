"""The rotor observers, and finding out what motor they are watching."""
import math

from coaxial.comm.hostclock import clock_of
from coaxial.control.commission import Commissioning
from coaxial.devices.subsystem import Subsystem
from coaxial.errors import RigError
from machine.errors import each
from motor.pmsm import Parameters

#: How far the rotor is walked to count pole pairs, in electrical turns.
#: Both ends are read on a held command, so a read's timing skews neither;
#: a rotor resting d electrical radians off the hold at an end moves the
#: count by p d / (2 pi TURNS), and HOLD's capture keeps d under pi/2 an
#: end: p under TURNS rounds true, 21 pole pairs err 0.19 at the worst end.
TURNS = 28.0
#: How fast it is walked, electrical radians a second. Slow enough that
#: the rotor follows the commanded angle rather than lagging it - HOLD is
#: a stepper and a stepper that is asked for more than it has slips.
WALK_RAD_S = 40.0
#: The share of the walk's time the rotor gets to come to rest on the
#: held command, before the walk and again after it.
PULL_IN = 0.25
#: drive.h's `turns` is a uint32: its count runs modulo 2^32.
TURN_COUNT = 1 << 32


def _standing(drive):
    """The drive's state with the command standing in its own frame, or a raise."""
    got = drive.state()
    if got.get('turns') is None:
        raise RigError(
            'the board counts no turns (protocol MINOR 24 and on), so the '
            'command\'s travel would rest on the host\'s reads keeping up '
            'with its wraps - update the firmware')
    if got['omega_cmd'] != 0.0 or got['theta_hat'] != got['theta_cmd']:
        raise RigError(
            'the hold did not stand: omega_cmd %.3g rad/s, theta_hat %.4f '
            'against theta_cmd %.4f - the walk needs HOLD under the '
            'back-EMF\'s speed, where the angle is the command'
            % (got['omega_cmd'], got['theta_hat'], got['theta_cmd']))
    return got


def _travel(first, now):
    """The command frame's radians from `first` to `now`, two drive states:
    theta_hat run on through the wraps the board counted between them."""
    count = (now['turns'] - first['turns']) % TURN_COUNT
    if count >= TURN_COUNT // 2:
        count -= TURN_COUNT
    return now['theta_hat'] - first['theta_hat'] + 2.0 * math.pi * count


def _turned(step, gap, moved, walked):
    """`step`, a wrapped difference of two shaft reads, on its turn: the one
    nearest what the command's `gap` predicts at the ratio `moved` over
    `walked` so far once the walk is no shorter than the gap (the ratio's
    error over the gap is then under the rotor's lag behind the hold, a
    quarter turn of the field), else the one nearest no travel."""
    predicted = gap * moved / walked if walked and abs(walked) >= abs(gap) else 0.0
    return step + 2.0 * math.pi * round((predicted - step) / (2.0 * math.pi))


class Identified(Parameters):

    """A motor that was measured, with the steps that measured it."""

    __slots__ = ('steps', 'slots')


class Observer(Subsystem):

    """The observer chain, and what it is watching."""

    def chain(self):
        """The firmware's back-EMF chain, in the terms a drive cares about."""
        got = dict(self.board.drive.observers.read())
        span = got['blend_hi'] - got['blend_lo']
        got['error_deg'] = math.degrees(got['error'])
        #: What a wrong angle costs: torque follows the cosine of it, so
        #: five degrees is a third of a percent and thirty is thirteen.
        got['torque_fraction'] = math.cos(got['error'])
        got['carried_by'] = 'flux' if got['blend'] >= 0.5 else 'dual'
        got['in_hand_over'] = 0.0 < got['blend'] < 1.0 and span > 0.0
        return got

    def pole_pairs(self, turns=TURNS, omega=WALK_RAD_S, amps=None):
        """Pole pairs, counted against the shaft sensor."""
        angle, drive = self.board.angle, self.board.drive
        before = angle.state()
        if before.get('degrees') is None:
            raise RigError(
                'the shaft sensor is not reporting an angle, so there is '
                'nothing to count pole pairs against - the A1335 needs its '
                'magnet in front of it and AFE_ON up before it reads')
        if not (omega > 0.0 and turns > 0.0):
            raise ValueError('pole_pairs requires positive turns and omega')
        seconds = turns * 2.0 * math.pi / omega
        drive.write(id_ref=amps if amps is not None
                    else drive.params()['drv_i_max'] * 0.5,
                    iq_ref=0.0, theta=0.0, omega_target=0.0,
                    accel=omega * 4.0)
        try:
            drive.hold()
            walked, commanded = self._walk(angle, drive, omega, seconds,
                                           PULL_IN * seconds, clock=clock_of(self.board))
        finally:
            each((lambda: drive.write(omega_target=0.0), drive.off))
        if walked <= 0.0:
            raise RigError(
                'the shaft did not move while the command walked %.0f '
                'electrical turns - either the rotor is held, the stage is '
                'not switching, or the current is below what it takes to '
                'turn this motor' % turns)
        exact = commanded / walked
        pairs = int(round(exact))
        return {'pole_pairs': max(1, pairs), 'exact': exact,
                'rounded_by': abs(exact - pairs),
                'shaft_turns': walked / (2.0 * math.pi),
                'measured': abs(exact - pairs) < 0.25}

    @staticmethod
    def _walk(angle, drive, omega, seconds, settle, clock=None):
        """(shaft, command) radians travelled between two held ends.

        Each end is read with the command standing and the rotor at rest on
        it, so the two reads' timing skews neither. The command runs on the
        turns the board counts every step, which no read gap can drop; each
        shaft step is the turn nearest what the command's travel over the
        same gap predicts at the ratio walked so far."""
        def shaft():
            return math.radians(angle.state()['degrees'])

        clock = clock or clock_of(drive)
        clock.sleep(settle)                      # the rotor pulls in to the hold
        first = _standing(drive)
        was_s, was_c = shaft(), 0.0
        moved = 0.0
        drive.write(omega_target=omega)
        stop = clock.perf() + seconds
        while clock.perf() < stop:
            now_c = _travel(first, drive.state())
            now_s = shaft()
            moved += _turned(now_s - was_s, now_c - was_c, moved, was_c)
            was_s, was_c = now_s, now_c
        drive.write(omega_target=0.0)
        clock.sleep(settle)                      # the command stops, the rotor rests
        last = _travel(first, _standing(drive))
        moved += _turned(shaft() - was_s, last - was_c, moved, was_c)
        return abs(moved), abs(last)

    def autodetect(self, arm=None, slots=None, name='autodetected',
                   log=None, electrical=True):
        """Find out what motor is on the shaft, and write it down."""

        say = log or (lambda line: None)
        steps = Commissioning(self._rig(), arm=arm, log=say)
        got = {}
        if electrical:
            for step in ('deadtime', 'l_map', 'flux'):
                got[step] = getattr(steps, step)()
                say('%s %s' % (step, 'measured' if got[step].get('measured')
                               else 'NOT measured'))
        got['poles'] = self.pole_pairs()
        say('pole pairs %(pole_pairs)d, fit %(exact).2f' % got['poles'])
        pairs = got['poles']['pole_pairs']
        self.board.drive.configure(motor_pole_pairs=pairs)

        record = self.board.drive.params()
        measured = bool(got['poles']['measured']
                        and all(got.get(k, {}).get('measured')
                                for k in ('deadtime', 'l_map', 'flux'))
                        if electrical else False)
        found = Identified(
            name=('%dN%dP' % (slots, 2 * pairs)) if slots else name,
            r=record['motor_r'], ld=record['motor_ld'],
            lq=record['motor_lq'], lam=record['motor_lambda'],
            poles=pairs, measured=measured, source='observer.autodetect')
        found.steps = got
        found.slots = slots
        return found

    def _rig(self):
        """The rig `Commissioning` wants, which is one level up from here."""
        rig = self._board.rig
        if rig is None:
            raise RigError(
                'autodetect needs the whole rig, not just the board - it '
                'arms the stage and reads the shunt scaling, and this board '
                'handle was made without one. Reach it as device.observer '
                'off Coaxial63100')
        return rig
