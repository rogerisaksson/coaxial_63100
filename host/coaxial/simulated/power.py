"""The power stage stood down: the rails, and the gate drivers under the real arming policy."""
import time
from typing import Any, Callable

from coaxial.comm.hostclock import clock_of
from coaxial.devices.gates import LEASE_MOST_S, LEASE_S, GateControl
from coaxial.devices.power import named
from coaxial.errors import RigError
from coaxial.model import inverter
from coaxial.model.inverter import GATE_UVLO_V
from coaxial.devices.scaling import ADC_CODES, ADC_HALF_CODES, VREF_V
from coaxial.simulated import sto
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
        self.enabled = False
        #: The host's compares, ticks, and when a counted hold of them runs out, s of the board's own (`clock_of`): laid
        #: together, by `_lay` alone.
        self.compares: tuple = (0, 0, 0)
        self._hold_until = None
        #: CCR5, written at the first arming (Board_SyncTrigger reads 0 until then).
        self._at_trigger = 0
        #: Whether the AFE's reference is up, and the thermal stand-in the NTC follows; the
        #: board wires both.
        self.afe_on: Callable[[], bool] = lambda: True
        self.thermal: Any = None
        self._updates = 0
        self._keepalive = 0
        self._counted_at = time.perf_counter()
        self._bypassed = False
        #: The chain; the board wires its +5 and pump.
        self.sto = sto.SimulatedSto(DCBUS_V)
        self.sto.clock = lambda: clock_of(getattr(self, 'board', None))
        #: BIF: the chain is down from power-on, the break enabled.
        self._fault = True
        #: The stage's lease (gate op 11): its seconds, the board's clock and its time as motion last renewed it
        #: (None: none runs), whether one ran out - sticky until stated or armed again -, and the board's loop's rows
        #: playing, which the board wires.
        self._lease_s, self._renewed, self._lapsed = LEASE_S, None, False
        self.playing: Callable[[], bool] = lambda: False
        #: The board whose own time a lease counts and a stall holds main() for (`clock_of`); the board wires it.
        self.board: Any = None

    def chain(self, stalled=None):
        """The chain on to now, and the break as its FAULTOUT stands: BIF latched while it is
        low and the break enabled, MOE cleared. `stalled`: (the burst's s, the held s) of main() held since the
        last look (`stall`), the break judged at the hold's end as the board's acts inside it."""
        self._leased()
        if stalled is None:
            self.sto.advance()
        else:
            self.sto.stalled(*stalled)
        if not self.sto.faultout and not self._bypassed:
            self._fault = True
            self._stood_down()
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
            'fault': self._fault,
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
            'break_bypassed': self._bypassed,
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
            'lapsed': self._lapsed,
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
        if on and self.enabled and not self._bypassed:
            raise RigError('the board refused, and said nothing about why: its break is taken from no armed stage (simulated)')
        self._bypassed = bool(on)
        if self._bypassed:
            self._fault = False          # BKE and BIF cleared together
        return True

    def _periods_left(self):
        """A counted hold's periods still to run - and the compares zeroed when
        it has run out, which is the update interrupt's job on the board.
        """
        if self._hold_until is None:
            return 0
        remaining = self._hold_until - clock_of(self.board).at
        if remaining > 0.0:
            return max(1, int(remaining * self.PWM_HZ))
        self._lay((0, 0, 0))
        return 0

    def _lay(self, ticks, periods=0):
        """The compares at `ticks`, for `periods` (0: until the next write): the one way they change, so that a hold goes
        with the triple it held - left to run on, it zeroed whatever was written after it."""
        self.compares = ticks
        self._hold_until = clock_of(self.board).at + periods / self.PWM_HZ if periods else None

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
        if self._fault and not self._bypassed:
            raise RigError('the board refused to enable the gate drivers - check '
                           'fault, and whether the STO chain has released '
                           '(simulated)')
        self.enabled = True
        # Armed, a lease begins: the last one's lapse forgotten.
        self._lapsed = False
        self.renew()
        return True

    def off(self):
        self.chain()                    # a lease that ran out before is told, off or not
        self._stood_down()
        return True

    def _stood_down(self):
        """The stage off, whatever dropped it: MOE, the compares and a hold of them together, as the board's one way off."""
        self.enabled = False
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
        if self.armed and not self._at_trigger:
            self._at_trigger = self.TRIGGER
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
        chain = self.chain()
        if chain.faultout or self._bypassed:
            self._fault = False
        return True

    def renew(self):
        """A motion write taken - a duty, the drive's mode, setpoint or theta, the loop's rows or run: the lease
        counts anew from now, on the board's own time - one that ran out before has dropped its stage."""
        self._leased()
        self._counts()

    def _counts(self):
        """The lease counted from now on the board's own time."""
        clock = clock_of(self.board)
        self._renewed = clock, clock.at

    def _lease(self, ms):
        if not 0 < int(ms) <= LEASE_MOST_S * 1e3:
            raise RigError('a lease is 1 ms up to the host deadman\'s, %d - none, or a longer one, would leave a '
                           'stage armed past the host that moved the motor (simulated)' % (LEASE_MOST_S * 1e3))
        self._leased()
        self._lease_s, self._lapsed = int(ms) / 1e3, False
        self._counts()
        return True

    def _leased(self):
        """The lease on to now, as the board's main() polls it: past its seconds with neither committed rows nor a
        counted hold playing, the session drops - MOE, and the break's bypass - and the lease stays lapsed. The
        seconds are the board's own (`clock_of`), counted anew where the board is told them another way since: on the
        wall's, a page told its seconds on a loaded host held a setpoint 4.2 s for 5.2 of the wall's, and its stage
        dropped under its load."""
        if not self.enabled:
            self._renewed = None        # a lease is an armed stage's: off, none runs on to lapse
        if self._renewed is None:
            return
        clock, since = self._renewed
        if clock is not clock_of(self.board):
            self._counts()
            return
        if clock.at - since < self._lease_s:
            return
        if self.playing() or self._periods_left():
            self._counts()
            return
        self._renewed, self._lapsed = None, True
        self.dropped()

    def dropped(self):
        """The session dropped as the board drops one (`Board_PwmSessionDrop`): MOE off and the break put back."""
        self._bypassed = False
        self._stood_down()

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
