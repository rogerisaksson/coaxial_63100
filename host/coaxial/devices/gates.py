"""The gate drive: the board's raw ops, and the policy for switching them on."""
from abc import ABC, abstractmethod
from typing import Any

from coaxial.comm.transport import Transport
from coaxial.errors import RigError
from machine.rig.roles import Output

#: A node's tolerance, s, of a host whose link lives on and whose motion stopped: the stage's lease until one is
#: stated (BOARD_PWM_LEASE_MS); every live node's FuSa watchdog is the same (`fusa_bridge.DEFAULT_NODE_WATCHDOG_S`,
#: machine/ importing no board family), test_mirrors holding both to the board's.
LEASE_S = 5.0
#: The longest lease a board takes, s: the host deadman's (BOARD_POWER_HOST_QUIET_MS).
LEASE_MOST_S = 10.0
#: Renewals of the lease lost in a row, each to a reply's whole budget, that a host holding a stage's motion outlives:
#: one is the link's sporadic loss; two in a row are its failing, and the stage dropping then is the lease's purpose.
RENEWALS_LOST = 1


def hold_s(looked_s, lease_s=LEASE_S, budget_s=Transport.DEFAULT_TIMEOUT):
    """How often a host holding a stage's motion asks it again, s, looking every `looked_s`: an ask goes at the first
    look past its time and lands within a reply's `budget_s`, so RENEWALS_LOST lost in a row and the next landed fall
    within `lease_s` - (RENEWALS_LOST + 1) (hold + look) + budget = lease. Asked once, a thermal run's duty and a page's
    zero duty lost the stage 5 s on."""
    return (lease_s - budget_s) / (RENEWALS_LOST + 1) - looked_s


class GateControl(Output, ABC):

    """The board's gate-drive ops, behind `0x6E` device 4.

    write(ticks, periods=0)      all three compares, for `periods` (0: until the next write)
    write(ticks, then=b)         two triples, swapped every PWM period, `periods` in all
    write(fractions=f)           fractions of full scale, dithered in Q16.16
    configure(dead_time_ns, skew, trigger, bypass_break, sync)
        DTG (floored at 20 ns) and its skew; CCR4, where the triple is sampled;
        TIM1's break input off (bench only, a reset restores); the injected
        triple latched every period
    lease(seconds)               the stage armed only on motion within it (MINOR 38)
    """

    def lease(self, seconds=LEASE_S):
        """State the stage's lease (gate op 11): armed, the stage stays armed only on a motion write within it -
        a duty, a drive's mode, setpoint or theta, the loop's rows or run, a joint's banks - or while committed
        rows or a counted hold play; past it the session drops and the state's `lapsed` holds. A read never
        renews it, nor the broker's keepalive. Stating it forgets a lapse and begins the count."""
        return self._lease(int(round(float(seconds) * 1e3)))

    def write(self, ticks=None, periods=0, then=None, fractions=None):
        if fractions is not None:
            return self._duty_fine(tuple(fractions))
        if then is not None:
            return self._alternate(ticks, then, periods)
        return self._duty(ticks, periods)

    def configure(self, dead_time_ns=None, skew=0, trigger=None, bypass_break=None, sync=None):
        """What each setting given took."""
        took = {}
        if dead_time_ns is not None:
            took['dead_time'] = self._dead_time(dead_time_ns, skew)
        if trigger is not None:
            took['trigger'] = self._trigger(trigger)
        if bypass_break is not None:
            took['bypass_break'] = self._bypass(bypass_break)
        if sync is not None:
            took['sync'] = self._sync(sync)
        return took

    def dead_time(self):
        """The dead time: nanoseconds, skew, and the floor under both."""
        state = self.state()
        return {'nanoseconds': state['deadtime_ns'], 'skew': state['deadtime_skew'],
                'floor': state['deadtime_floor']}

    def is_on(self):
        return bool(self.state()['pwm_enabled'])

    @abstractmethod
    def state(self) -> dict:
        """Everything the gate drivers know, from one conversion's worth."""

    @abstractmethod
    def on(self) -> Any:
        """Set MOE, at zero duty."""

    @abstractmethod
    def off(self) -> Any:
        """Clear MOE; every output drops to its idle level in hardware."""

    @abstractmethod
    def clear(self) -> Any:
        """Clear the break latch. Does not switch back on - see the STO interlock."""

    @abstractmethod
    def reset_worst_gap(self) -> Any:
        """Forget the longest keepalive gap, so a run measures on its own."""

    @abstractmethod
    def _duty(self, ticks, periods) -> Any:
        """All three compares in timer ticks, or none of them."""

    @abstractmethod
    def _duty_fine(self, fractions) -> Any:
        """The same as fractions of full scale, in Q16.16."""

    @abstractmethod
    def _alternate(self, ticks_a, ticks_b, periods) -> Any:
        """Two triples, A one period and B the next, `periods` in all (0: until the next
        write)."""

    @abstractmethod
    def _dead_time(self, nanoseconds, skew) -> Any:
        """Set DTG and its skew; what the board took."""

    @abstractmethod
    def _trigger(self, ticks) -> Any:
        """Set CCR4; the ticks the board took."""

    @abstractmethod
    def _bypass(self, on) -> Any:
        """Disconnect TIM1's break input, or connect it again."""

    @abstractmethod
    def _sync(self, on) -> Any:
        """Latch the injected triple every period, or give the converters back."""

    @abstractmethod
    def _lease(self, ms) -> Any:
        """The stage's lease, ms: 1 up to the host deadman's (LEASE_MOST_S), or refused."""


class GateStage(Output):

    """The power stage switched on under its checks: dead time, shorts, interlock, STO."""

    #: What the schematic wants true before the gate drive is armed, as volts
    #: at the pin. The charge pump has to have pumped and the level detector
    #: has to have tripped; arming under either of them is arming into a
    #: supply that is still coming up.
    #:
    #: Volts and not codes: a threshold in codes stops meaning anything the
    #: moment a divider changes, and the divider is the board's, not this
    #: file's. Cinj at U4's VIT-; Clevel between Q10A's release
    #: of FAULTOUT, 1.55 V, and its pumped level, 2.86 V with the keepalive
    #: every 5 us and 2.49 V every 50 us - D10 clamps the pump at 0.8 Cinj
    #: (world_sto.c).
    INTERLOCK = (('Cinj', 3.0), ('Clevel', 2.0))

    def __init__(self, board):
        self._board = board
        #: Whether THIS session was what set MOE. `is_on()` reads the board
        #: and answers for everybody; a shared board needs both.
        self._armed_here = False

    def __repr__(self):
        return '<GateStage - check(), on(), write(), off(); a write refuses until on()>'

    @property
    def control(self):
        """The raw ops, for anything this policy does not cover."""
        return self._board.gate_drivers

    def state(self):
        """What the gate drivers report now."""
        return self.control.state()

    def is_on(self):
        """Whether MOE is set, read off the board rather than remembered."""
        return self.control.is_on()

    def write(self, **values):
        return self.control.write(**values)

    def configure(self, **settings):
        return self.control.configure(**settings)

    def clear(self):
        return self.control.clear()

    def lease(self, seconds=LEASE_S):
        """The stage's lease, stated (`GateControl.lease`)."""
        return self.control.lease(seconds)

    def interlock(self):
        """What the arming conditions read now, and which of them hold."""
        if not self._board.afe.is_on():
            # AFE_ON powers the reference, so with it off every one of these
            # reads exact mid-scale and would pass or fail by accident.
            return [('AFE_ON', None, False, None)]

        rows = []
        readings = {r['signal']: r for r in
                    self._board.analog.read(samples=32)['channels']}
        for name, want in self.INTERLOCK:
            got = readings.get(name)
            volts = got['volts_at_pin'] if got else None
            rows.append((name, volts, volts is not None and volts >= want,
                         want))
        return [('AFE_ON', None, True, None)] + rows

    def check(self):
        """Refuse a stage with no dead time, or with a leg's gates shorted."""
        state = self.control.state()
        if not state['deadtime']:
            raise RigError(
                'TIM1 BDTR DTG reads 0, so there is no dead time and the '
                '2EDL8034 has no interlock of its own - both FETs of a leg '
                'would conduct together. Check TIM1.DeadTime in the .ioc '
                'and that the generated MX_TIM1_Init still applies it')
        if state.get('gate_shorts'):
            raise RigError(
                'the gate pins of leg %s are on one node, so that leg cannot '
                'be driven complementary: both FETs get the same command and '
                'the leg never switches. Measured by the board, which drives '
                'one pin and watches the other sink through its own pull-down.'
                % ', '.join(state['gate_shorts']))
        return state

    def dead_time(self):
        """The dead time: nanoseconds, skew, and the floor under both."""
        return self.control.dead_time()

    #: The most an arming waits, s of the board's own time, for its chain to read up and its MOE to take: the
    #: chain charges in 2 ms off the pilot (world_sto.c, a fresh chain at 24 to 58 V) and a frame's reception
    #: holds its pump 2.3 ms at most; a board not up in a second of its time is not coming up - its pilot, its
    #: rail or its chain missing.
    ARM_WITHIN_S = 1.0
    #: Between two reads of a chain coming up, s of the board's time: a pump's hold and its recovery.
    ARM_POLL_S = 5e-3

    def on(self, bypass_sto=False, ignore_interlock=False):
        """Set MOE. Nothing switches before this and everything can after. Armed as the board reads
        its chain (`_armed`), a break the STO chain latched while it was down cleared: its reason has
        gone, and a line still low latches it again at once; `ignore_interlock`, at once."""
        self.check()
        if bypass_sto:
            self.control.configure(bypass_break=True)
        if ignore_interlock:
            self.control.on()
        else:
            self._armed()
        self._armed_here = True
        return self.control.state()

    def _armed(self):
        """MOE set once the board reads its chain up - every arming condition (`interlock`) and its nFAULT
        high (PE15, MINOR 23; older firmware tells none) -, its latched break cleared first. The chain comes up
        on the board's own time, a pilot's charge and its pump's holds as its bus's traffic comes, and a break
        latched between the clear and the MOE is read again and armed again: waited a fixed 50 ms from the
        pilot, a quad's four boards armed side by side on one Renode had 3 of 80 refused, the chain up again at
        the next read (nFAULT high, Clevel 2.85 V). Not up in ARM_WITHIN_S of the board's time: raised, the
        interlock's rows or the board's refusal."""
        from coaxial.comm.hostclock import clock_of
        clock = clock_of(self._board)
        until, refused = clock.perf() + self.ARM_WITHIN_S, None
        while True:
            failed = [row for row in self.interlock() if not row[2]]
            if not failed and self.control.state().get('nfault') is not False:
                self.control.clear()
                try:
                    self.control.on()
                    return
                except RigError as exc:
                    refused = exc
            late = clock.perf() >= until
            if late and failed:
                raise self._unlocked(failed)
            if late:
                raise refused or RigError('nFAULT stayed low %.1f s of the board\'s time with every arming '
                                          'condition true: the STO chain\'s FAULTOUT never released'
                                          % self.ARM_WITHIN_S)
            clock.sleep(self.ARM_POLL_S)

    @staticmethod
    def _unlocked(failed):
        """The refusal of arming conditions `failed` (`interlock`'s rows)."""
        return RigError(
                'the arming interlock is not satisfied: %s. The '
                'schematic wants the charge pump up and the level '
                'detector tripped before the gate drive is armed. Pass '
                'ignore_interlock=True to arm anyway, which is what an '
                'unmodified bench board needs'
                % ', '.join(
                    '%s %s' % (name, 'is off' if volts is None
                               else '%.2f V, wants %.1f' % (volts, want))
                    for name, volts, _, want in failed))

    @property
    def armed_here(self):
        """Whether this session armed the stage - not whether it is armed."""
        return self._armed_here

    def off(self, keep_bypass=False):
        """Clear MOE, and put the break input back unless told otherwise."""
        # The flag drops only once the board confirmed.
        self.control.off()
        self._armed_here = False
        if not keep_bypass:
            self.control.configure(bypass_break=False)
        return self.control.state()
