"""The power stage stood down: the rails, and the gate drivers under the real arming policy."""
import math
import time
from typing import Any, Callable

from coaxial.comm.hostclock import clock_of
from coaxial.devices.gates import LEASE_MOST_S, GateControl
from coaxial.devices.power import named
from coaxial.errors import RigError
from coaxial.model import inverter
from coaxial.model.inverter import GATE_UVLO_V
from coaxial.devices.scaling import ADC_CODES, ADC_HALF_CODES, VREF_V
from coaxial.simulated import lease, sto
from coaxial.simulated.values import (DCBUS_V, NOMINAL, VGATE_PIN_RATIO, phase_codes,
                                      quiet_code)
from machine.rig.roles import Output


class SimulatedPower(Output):
    """Rail reference counts without a board."""

    def __init__(self):
        self._mask = 0

    def state(self):
        return {'afe': {'on': self._mask != 0, 'users': named(self._mask),
                        'mask': self._mask, 'count': bin(self._mask).count('1'),
                        'blocked': False, 'leased': []}}

    def off(self):
        self._mask = 0
        return True


#: Until when compares stand that no counted hold holds (`SimulatedGateDrivers._triple`): the next write.
FOR_GOOD = math.inf
#: Where the stage stands, by what TIM1 says of it - its outputs' enable, MOE; its break's latch, BIF; whether the break is
#: in circuit, BKE -, of which the chip leaves these five together: down, up, or latched down by the break; and down or up
#: with the break out of circuit.
DOWN, UP, LATCHED, DOWN_OUT, UP_OUT = ('stage down', 'stage up', 'stage latched', 'stage down, its break out',
                                       'stage up, its break out')
#: Those that drive, and those with no break; and where each goes as the stage is stood down, as its break is taken out of
#: circuit - its latch cleared with it - and as it is put back. One not named stays.
DRIVES, OUT = (UP, UP_OUT), (DOWN_OUT, UP_OUT)
STOOD, TAKEN, PUT_BACK = {UP: DOWN, UP_OUT: DOWN_OUT}, {DOWN: DOWN_OUT, LATCHED: DOWN_OUT}, {DOWN_OUT: DOWN, UP_OUT: UP}


class SimulatedGateDrivers(GateControl):
    """TIM1, the injected triple and the STO chain (coaxial.simulated.sto): BKIN its
    FAULTOUT, BIF latched while it is low and the break enabled, MOE cleared by it."""

    #: TIM1's ticks half a period: 50 kHz, centre-aligned, at 237.6 MHz.
    PERIOD = 2376
    PIN_MID_UV = int(round(0.5 * VREF_V * 1e6))
    #: DTG's step at 237.5 MHz, ps.
    DTS_PS = 4210
    #: The record's dead time as Board_PwmInit writes it: DTG 15, 63.2 ns (inverter.T_DEAD);
    #: CubeMX's 19 lasts until then.
    DEADTIME = round(inverter.T_DEAD * 1e12 / DTS_PS)
    TRIGGER = 2360
    #: The update rate the counted hold and the update counter run at: the stage's switching rate, counted whole.
    PWM_HZ = int(inverter.FSW)
    #: The keepalive's edges a second, measured idle.
    KEEPALIVE_HZ = 214000

    #: The keepalive's worst gap, cycles: with AFE_ON low and MOE clear main() sleeps in WFI
    #: and the toggle waits up to a SysTick, 1 ms at 475 MHz; awake, the measured 52 us.
    GAP_ASLEEP, GAP_AWAKE = 475000, 24700

    def __init__(self):
        self._deadtime = self.DEADTIME
        self._at = 0                    # where in the period the counter is
        self._deadtime_ns = self.DEADTIME * self.DTS_PS // 1000
        self._skew = 0
        #: The drive whose sample point this register moves; the board
        #: wires it.
        self.driven: Any = None
        self.armed = False
        #: Where the stage stands: latched off, as the chain is down from power-on and the break enabled.
        self._stage = LATCHED
        #: The host's compares, ticks, and when a counted hold of them runs out, s of the board's own (`clock_of`).
        self._triple: tuple = (0, 0, 0), FOR_GOOD
        #: CCR5, written at the first arming (Board_SyncTrigger reads 0 until then).
        self._at_trigger = 0
        #: Whether the AFE's reference is up, and the thermal stand-in the NTC follows; the
        #: board wires both.
        self.afe_on: Callable[[], bool] = lambda: True
        self.thermal: Any = None
        self._updates = 0
        self._keepalive = 0
        self._counted_at = time.perf_counter()
        #: The chain; the board wires its +5 and pump.
        self.sto = sto.SimulatedSto(DCBUS_V)
        self.sto.clock = lambda: clock_of(getattr(self, 'board', None))
        #: The stage's lease, and the board's loop's rows playing, which the board wires.
        self._term = lease.Lease(lambda: clock_of(self.board))
        self.playing: Callable[[], bool] = lambda: False
        #: The board whose own time a lease counts and a stall holds main() for (`clock_of`); the board wires it.
        self.board: Any = None

    @property
    def enabled(self):
        """MOE, as it stands."""
        return self._stage in DRIVES

    @property
    def compares(self):
        """The host's compares, ticks."""
        return self._triple[0]

    def chain(self, stalled=None):
        """The chain on to now, and the break as its FAULTOUT stands: BIF latched while it is
        low and the break enabled, MOE cleared. `stalled`: (the burst's s, the held s) of main() held since the
        last look (`stall`), the break judged at the hold's end as the board's acts inside it."""
        self._leased()
        if stalled is None:
            self.sto.advance()
        else:
            self.sto.stalled(*stalled)
        if not self.sto.faultout and self._stage not in OUT:
            self._stands(LATCHED)
        return self.sto

    def moe(self):
        """MOE, as the chain's break leaves it."""
        self.chain()
        return self.enabled

    def driving(self):
        """MOE set and the drivers supplied: the 2EDL8034's outputs follow TIM1."""
        chain = self.chain()
        return self.enabled and chain.vgate >= GATE_UVLO_V

    @staticmethod
    def _pin(volts):
        """A single-ended pin's code and microvolts, the converter's range clipping it."""
        code = int(round(max(0.0, min(ADC_CODES, volts / VREF_V * ADC_CODES))))
        return code, int(round(code / ADC_CODES * (VREF_V * 1e6)))

    def state(self):
        # The keepalive's edges at the measured idle rate and the triple's updates at the PWM's,
        # over the wall's time since the last look - time.perf_counter's: time.monotonic steps 15.6 ms on Windows
        # before Python 3.13, and two looks within a step counted no edge.
        now = time.perf_counter()
        span, self._counted_at = now - self._counted_at, now
        self._keepalive += int(self.KEEPALIVE_HZ * span)
        if self.armed:
            self._updates += int(self.PWM_HZ * span)
        chain = self.chain()
        left = self._periods_left()
        at = self._cnt()
        phase, dcbus, ntc = self._latched()
        afe = self.afe_on()
        pilot, level = ((self._pin(chain.cinj), self._pin(chain.clevel)) if afe
                        else ((int(ADC_HALF_CODES), self.PIN_MID_UV),) * 2)
        return {
            'pwm_ready': True, 'pwm_enabled': self.enabled,
            'fault': self._stage == LATCHED,
            'sync_ready': True, 'sync_armed': self.armed, 'afe_on': afe,
            'pilot_ok': True, 'level_ok': True,
            'period': self.PERIOD, 'deadtime': self._deadtime,
            'duty': self.duty_ticks(), 'trigger': self._at_trigger,
            'phase': phase, 'at': at if (self.armed or self.enabled) else 0,
            'updates': self._updates, 'overruns': 0,
            'keepalive': self._keepalive,
            'worst_gap_cycles': (self.GAP_AWAKE if (afe or self.enabled)
                                 else self.GAP_ASLEEP),
            'pilot_raw': pilot[0], 'pilot_microvolts': pilot[1],
            'level_raw': level[0], 'level_microvolts': level[1],
            'break_bypassed': self._stage in OUT,
            # TICKS, like the board: it sends Q16.16 of a CCR count and the
            # host divides that back.
            'requested_ticks': tuple(float(d) for d in self.compares),
            'pins': self._gates(at),
            'pins_at': at,
            'deadtime_ns': self._deadtime_ns,
            'deadtime_skew': self._skew,
            'periods_left': left,
            'deadtime_floor': self.DEADTIME_FLOOR,
            'gate_shorts': (),
            # The injected sequence's DC link and NTC (MINOR 2).
            'dcbus_raw': dcbus,
            'ntc_raw': ntc,
            # PE15 and +15V7 (MINOR 23): the supply through Vgate's pin, mid-scale's with the
            # reference down.
            'nfault': chain.faultout,
            'vgate_mv': None if self.armed else int(round(
                (min(chain.vgate * VGATE_PIN_RATIO, VREF_V) if afe else 0.5 * VREF_V)
                / VGATE_PIN_RATIO * 1000.0)),
            # The lease ran out (MINOR 38).
            'lapsed': self._term.since == lease.LAPSED,
        }

    def _latched(self):
        """The injected triple's last codes, as Board_SyncLatest holds them: the phases on the
        drive's current, the DC link and the NTC at rank 2 - none until the sync is armed."""
        if not self.armed:
            return (0, 0, 0), 0, 0
        amps, theta = (self.driven._carrying() if self.driven is not None
                       else (0.0, 0.0))
        phase = tuple(int(NOMINAL[leg] + phase_codes(signal, amps, theta))
                      for leg, signal in enumerate(('Phase U', 'Phase V', 'Phase W')))
        return phase, int(NOMINAL[5]), int(quiet_code(4, self.thermal))

    def duty_ticks(self):
        """What the compares hold, ticks: the drive's modulator while it owns them, as TIM1's
        CCRs on the board."""
        self._periods_left()
        drive = self.driven
        if drive is not None and drive._mode != 'off':
            return tuple(int(round(d * self.PERIOD)) for d in drive._duty())
        return self.compares

    #: DTG counts for 20 ns at 237.5 MHz, rounded up - the same floor the
    #: board computes, because the 2EDL8034 has no interlock either way.
    DEADTIME_FLOOR = 5
    DTG_MAX = 127

    def _dead_time(self, nanoseconds, skew):
        counts = max(self.DEADTIME_FLOOR,
                     int(nanoseconds) * 1000 // self.DTS_PS)
        if counts + abs(int(skew)) > self.DTG_MAX:
            raise RigError("that dead time plus its skew is past DTG's "
                           "linear range - ask for 535 ns or less")
        if counts - abs(int(skew)) < self.DEADTIME_FLOOR:
            raise RigError('that skew would take one of the two dead times '
                           'under the 20 ns floor - raise the dead time '
                           'first, or skew it less')
        self._deadtime, self._skew = counts, int(skew)
        self._deadtime_ns = counts * self.DTS_PS // 1000
        return self.dead_time()

    #: Counts per read, coprime with PERIOD so reads walk the whole period (a
    #: wall-clock counter moved 7 ticks in 60 reads; every sample one side).
    CNT_STEP = 617

    def _cnt(self):
        """Somewhere in the period, and somewhere else next time."""
        self._at = (self._at + self.CNT_STEP) % self.PERIOD
        return self._at

    def _gates(self, at):
        """The six signals a real one would show at this count."""
        # Enabled, L is not H by construction: a shoot-through check cannot fail here.
        out = {}
        for leg, duty in zip(('U', 'V', 'W'), self.compares):
            high = self.enabled and at < duty
            out[leg + 'L'] = bool(self.enabled and not high)
            out[leg + 'H'] = bool(high)
        return {k: out[k] for k in ('UL', 'UH', 'VL', 'VH', 'WL', 'WH')}

    def reset_worst_gap(self):
        return True

    def _bypass(self, on):
        self.chain()
        if on and self._stage == UP:
            raise RigError('the board refused, and said nothing about why: its break is taken from no armed stage (simulated)')
        to = TAKEN if on else PUT_BACK
        self._stage = to.get(self._stage, self._stage)
        return True

    def _periods_left(self):
        """A counted hold's periods still to run - and the compares zeroed when
        it has run out, which is the update interrupt's job on the board.
        """
        _ticks, until = self._triple
        if until == FOR_GOOD:
            return 0
        remaining = until - clock_of(self.board).at
        if remaining > 0.0:
            return max(1, int(remaining * self.PWM_HZ))
        self._lay((0, 0, 0))
        return 0

    def _lay(self, ticks, periods=0):
        """The compares at `ticks`, for `periods` (0: until the next write): the one way they change, so that a hold goes
        with the triple it held - left to run on, it zeroed whatever was written after it."""
        self._triple = ticks, clock_of(self.board).at + periods / self.PWM_HZ if periods else FOR_GOOD

    def _writable(self):
        """Why no host may write the compares now, raised in the board's words: the stage off, or the drive's."""
        if not self.moe():
            raise RigError('the gate drivers are not enabled (simulated)')
        if self.driven is not None and self.driven._mode != 'off':
            raise RigError('the drive holds the compares - set drive mode 0 (off) first, and it lets go (simulated)')

    def taken(self):
        """The compares the drive's: what the host had on them goes, and is not there again once the drive lets go."""
        self._lay((0, 0, 0))

    def on(self):
        # Refuses for the reason the real board refuses: the break is latched
        # because nFAULT went low, and clearing the latch does not help while it
        # stays low.
        self.chain()
        if self._stage == LATCHED:
            raise RigError('the board refused to enable the gate drivers - check '
                           'fault, and whether the STO chain has released '
                           '(simulated)')
        self._stage = UP_OUT if self._stage in OUT else UP
        # Armed, a lease begins: the last one's lapse forgotten.
        self._term.counts()
        return True

    def off(self):
        self.chain()                    # a lease that ran out before is told, off or not
        self._stands(STOOD.get(self._stage, self._stage))
        return True

    def _stands(self, stage):
        """The stage at `stage`, off: MOE, the compares and a hold of them go together, as the board's one way off."""
        self._stage = stage
        self._lay((0, 0, 0))

    def _duty(self, ticks, periods):
        ticks = tuple(int(t) for t in ticks)
        self._writable()
        if len(ticks) != 3 or any(t > self.PERIOD - 1 for t in ticks):
            raise RigError('the board refused %r - past ARR (simulated)'
                           % (ticks,))
        # The counted hold, on the board's own time: the virtual interrupt zeroes
        # the compares when the count runs out, and state() is where the expiry
        # is noticed - the board's own shape, seen from the link.
        self._lay(ticks, periods)
        self.renew()
        return True

    def _duty_fine(self, fractions):
        if len(fractions) != 3:
            raise ValueError('%d duties, not 3' % len(fractions))
        self._writable()
        period = self.PERIOD - 1
        self._lay(tuple(max(0.0, min(1.0, f)) * period for f in fractions))
        self.renew()
        return True

    def _alternate(self, ticks_a, ticks_b, periods=0):
        ticks_a, ticks_b = tuple(int(t) for t in ticks_a), tuple(int(t) for t in ticks_b)
        if len(ticks_a) != 3 or len(ticks_b) != 3:
            raise ValueError('two triples of 3 compare values')
        self._writable()
        if any(t > self.PERIOD - 1 for t in ticks_a + ticks_b):
            raise RigError('the board refused %r / %r - past ARR (simulated)'
                           % (ticks_a, ticks_b))
        # The stand-in holds A: the real board's state shows whichever triple
        # the last update wrote. Counted as the duty's hold is.
        self._lay(ticks_a, periods)
        self.renew()
        return True

    def _sync(self, on):
        if not on and self.driven is not None and self.driven._mode != 'off':
            raise RigError('the drive runs on these samples, its trip with it - set drive mode 0 (off) first (simulated)')
        self.armed = bool(on)
        if self.armed:
            self._at_trigger = self._at_trigger or self.TRIGGER
        if self.driven is not None:
            self.driven.sampled(self.armed)
        return True

    def _trigger(self, ticks):
        self._at_trigger = min(int(ticks), self.PERIOD - 1)
        if self.driven is not None:
            self.driven._move_trigger(self._at_trigger)
        return self._at_trigger

    def clear(self):
        """BIF cleared, if BKIN has let go."""
        if self.chain().faultout and self._stage == LATCHED:
            self._stage = DOWN
        return True

    def renew(self):
        """A motion write taken - a duty, the drive's mode, setpoint or theta, the loop's rows or run: the lease
        counts anew from now, on the board's own time - one that ran out before has dropped its stage."""
        self._leased()
        if self.enabled:
            self._term.counts()

    def _lease(self, ms):
        if not 0 < int(ms) <= LEASE_MOST_S * 1e3:
            raise RigError('a lease is 1 ms up to the host deadman\'s, %d - none, or a longer one, would leave a '
                           'stage armed past the host that moved the motor (simulated)' % (LEASE_MOST_S * 1e3))
        self._leased()
        self._term.seconds = int(ms) / 1e3
        self._term.counts()
        return True

    def _leased(self):
        """The lease on to now, as the board's main() polls it: past its seconds with neither committed rows nor a
        counted hold playing, the session drops - MOE, and the break's bypass - and the lease stays lapsed."""
        if not self.enabled:
            self._term.rests()          # a lease is an armed stage's: off, none runs on to lapse
        if self._term.out(lambda: self.playing() or self._periods_left()):
            self.dropped()

    def dropped(self):
        """The session dropped as the board drops one (`Board_PwmSessionDrop`): MOE off and the break put back."""
        back = PUT_BACK.get(self._stage, self._stage)
        self._stands(STOOD.get(back, back))

    def stall(self, ms):
        """main() held `ms` of the board's own time (gate op 12, a test build's; `clock_of`): the keepalive's burst
        pumps on BURST_EDGES / BURST_HZ at most, then the chain goes unpumped - the board's own drop, BIF latched past
        the burst. The chain is stepped by the hold's own spans (`SimulatedSto.stalled`), never by the wall between
        two looks: there a 1 ms hold read a starved processor's yield as main() unpumped, MOE dropped."""
        held = int(ms)
        if not 0 <= held <= 0xFF:
            raise RigError('a stall is 0 to 255 ms, a u8 (simulated)')
        span, burst = held / 1e3, sto.BURST_EDGES / sto.BURST_HZ
        self.chain()
        clock_of(self.board).sleep(span)
        self.chain(stalled=(min(span, burst), max(0.0, span - burst)))
        return True
