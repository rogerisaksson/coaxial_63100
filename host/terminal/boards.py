"""The robot's boards on Renode: as many buses as the host has cores for, the rest the stand-in's.

Each bus a limb (`EmulatedLimb`), its boards mirrored by a thread of its own; as many limbs as the host has cores
free for (`EmulatedBody`). The page never waits on a UART: `EmulatedLimb.sync` hands it the robot's latest state;
the thread writes each held joint's angle to its board in turn, at the pace the bus answers, through the line's
noise (`edge.LINE_BER`). A write lost is the next round's; a whole round lost is no longer sporadic: the limb's
drives off."""
import math
import threading
import urllib.parse
from concurrent.futures import ThreadPoolExecutor
from contextlib import suppress

from coaxial import Coaxial63100
from coaxial.errors import LINK_FAULTS, RigError
from coaxial.node import arm_stage, stood
from coaxial.simulated.link import SIMULATED_BUSES
from machine.body import drives
from machine.senses import edge
from machine.rig.modes import EMULATED
from tools.emu import protocol_emulator
from tools.emu.protocol_emulator import BODIES


def mode_badge(rigs, shutdown):
    """The BUSES box's modbus line: buses, emulated boards on Renode (`rigs`), SHUTDOWN past a round lost."""
    return '%dx10M %d emu' % (len(edge.LIMBS), len(rigs)) + ' SHUTDOWN' * bool(shutdown)


def badge(crc_err, write_lost, arm_refused):
    """The BUSES box's refused counts: frames refused by CRC, writes timed out or refused, arm refused."""
    return 'crc %d write %d arm %d' % (crc_err, write_lost, arm_refused)


def limb_url(port, bus):
    """The Renode URL of the robot's bus `bus` (a label of `coaxial.simulated.link`'s fleet): its boards in the
    body's world for it at the line's error rate, what `port` asks laid over that."""
    asked = dict(urllib.parse.parse_qsl(urllib.parse.urlsplit(str(port)).query))
    return 'emulator://?' + urllib.parse.urlencode(
        {'nodes': len(SIMULATED_BUSES[bus][1]), 'world': BODIES['humanoid'][bus], 'ber': edge.LINE_BER, **asked})


class EmulatedLimb:

    """One of the robot's buses - a label of the stand-in's fleet (`coaxial.simulated.link`) - on boards
    of its own on Renode (`emulator://`), in the body's world for it; what `port` asks of the
    emulator laid over that."""

    def __init__(self, port='emulator://', bus='LA', told=None):
        """The limb's boards opened and armed, each step `told` (share, words): Renode's start, each
        board on its bus, each drive armed."""
        told = told or (lambda _share, _words: None)
        self.limb, nodes = SIMULATED_BUSES[bus]
        units = sorted(nodes)
        self.joints = [nodes[unit][2].replace(' ', '_') for unit in units]
        url = limb_url(port, bus)
        self.rigs, self.url, self.unlinked = [], url, None
        try:
            told(0.02, 'STARTING RENODE: %d STM32H753 (%s)' % (len(units), self.limb))
            for k, unit in enumerate(units, 1):
                self.rigs.append(Coaxial63100(port=url, unit=unit, execution_mode=EMULATED).open())
                told(0.6 * k / len(units), 'BOARD %d OF %d ON THE BUS' % (k, len(units)))
            self.origin = self.rigs[0].origin
            self.held = [(rig, joint) for rig, joint in zip(self.rigs, self.joints)
                         if drives.passive(joint) is None]
            self.arm_refused, self.write_lost, self.shutdown, self._now = 0, 0, None, {}
            stood([rig for rig, _joint in self.held])
            for k, (rig, _joint) in enumerate(self.held, 1):
                try:
                    arm_stage(rig, piloted=True)
                    rig.board.drive.configure(source='model')
                    rig.board.drive.hold()
                except RigError:
                    self.arm_refused += 1
                told(0.6 + 0.4 * k / len(self.held), '%d OF %d DRIVES ARMED' % (k, len(self.held)))
            self._shown, self._stop = threading.Event(), threading.Event()
            self._thread = threading.Thread(target=self._run, daemon=True)
            self._thread.start()
        except BaseException:
            for rig in self.rigs:
                with suppress(Exception):
                    rig.close()
            self.rigs = []
            # The limb's Renode stopped with it: left in the process's emulators, a bus that would not arm kept
            # its Renode and its cores till the terminal ended.
            protocol_emulator.release(url)
            raise

    #: The buses that would not start on Renode - (bus, why) -, run on the stand-in: a limb laid alone, none.
    failed = ()

    @property
    def faults(self):
        """Total link refusals across arming and cyclic writes."""
        return self.arm_refused + self.write_lost

    @property
    def asked(self):
        """The robot's boards asked of Renode: a limb laid alone, its own."""
        return len(self.rigs)

    @property
    def on_renode(self):
        """The limbs on Renode by the names `edge.LIMBS` gives them: this one."""
        return frozenset((self.limb.replace(' ', '_'),))

    def sync(self, now):
        """The frame the page shows: its angles the drives' next."""
        self._now = now
        self._shown.set()

    def mode_badge(self):
        return mode_badge(self.rigs, self.shutdown)

    def badge(self, crc_err):
        return badge(crc_err, self.write_lost, self.arm_refused)

    def closed_note(self):
        """The closing's line off its last step (`close`): its own words where it closed whole, where it
        stopped where it did not."""
        step = self.unlinked or (0.0, 'not closed')
        return step[1] if step[0] >= 1.0 else 'stopped at: %s' % step[1].lower()

    def _run(self):
        lost = 0
        while self._shown.wait() and not self._stop.is_set() and lost < len(self.held):
            self._shown.clear()
            angles = self._now['angles']
            for rig, joint in self.held:
                if self._stop.is_set():
                    break
                try:
                    rig.board.drive.write(theta=math.radians(angles[joint]))
                    lost = 0
                except LINK_FAULTS + (RigError,):
                    self.write_lost, lost = self.write_lost + 1, lost + 1
        if lost:
            self.shutdown = '%s: %d writes lost in a row, a round of the limb\'s boards: drives off' % (self.limb, lost)
            self._off()

    def _off(self):
        for rig, _joint in self.held:
            with suppress(*LINK_FAULTS, RigError):
                rig.board.drive.off()
                rig.gates.off()

    def close(self, told=None):
        """The limb's thread stopped, its drives off, gates off, its boards closed and Renode stopped,
        each step `told` (share, words) and the last kept (`unlinked`); at 1.0 what was done."""
        def said(share, words):
            self.unlinked = (share, words)
            if told is not None:
                told(share, words)
        self._stop.set()
        self._shown.set()
        n = len(self.rigs)
        try:
            if self._thread.is_alive():
                self._thread.join(timeout=5.0)
            said(0.1, 'BUS THREAD STOPPED')
            self._off()
            said(0.4, '%d DRIVES OFF, GATES OFF' % len(self.held))
        finally:
            rigs, self.rigs = list(self.rigs), []
            for k, rig in enumerate(rigs, 1):
                with suppress(Exception):
                    rig.close()
                said(0.4 + 0.5 * k / n, 'BOARD %d OF %d CLOSED' % (k, n))
            from tools.emu import protocol_emulator
            protocol_emulator.release(self.url)
            said(0.95, 'RENODE STOPPED')
            said(1.0, '%d Renode boards (%s) closed, Renode stopped' % (n, self.limb))


#: The robot's buses on Renode in the order its page lays them (`granted`): the left arm's first - the one limb an
#: EMU page laid on every host before -, then the legs', the right arm's and the axis'.
ORDER = ('LA', 'LL', 'RL', 'RA', 'AX')


def room(host=None):
    """The physical cores free for Renode's boards now: as many as `placed.claim` takes, let go at once - a core a
    board, as `tools.emu.probes.Cored` binds a limb's Renode."""
    from machine.process import placed
    held = []
    try:
        while True:
            mask, got = placed.claim(host)
            if not mask:
                return len(held)
            held.append(got)
    finally:
        for got in held:
            placed.free(got)


def granted(free, order=ORDER):
    """The buses of `order` whose boards fit `free` cores, a core a board, in order: the first laid where none
    does - a host short of cores ran it so before, its Renode on any processor -, the rest left to the stand-in."""
    out, left = [], free
    for bus in order:
        boards = len(SIMULATED_BUSES[bus][1])
        if out and boards > left:
            break
        out.append(bus)
        left -= boards
    return out


class EmulatedBody:

    """The robot's buses on Renode, as many as this host's free cores hold (`room`, `granted`), a limb each
    (`EmulatedLimb`) laid side by side, a Renode each; the rest of its boards the stand-in's (SIL). What the page
    asks of a limb asked of them all; `asked` its boards, `rigs` those on Renode."""

    def __init__(self, port='emulator://', told=None, buses=None):
        """The limbs of `buses` (`granted(room())` unless told) opened and armed side by side, each step `told`
        (share, words) by its bus; one that would not start left to the stand-in (`failed`), all: raised."""
        told = told or (lambda _share, _words: None)
        self.asked = sum(len(nodes) for _limb, nodes in SIMULATED_BUSES.values())
        buses = list(granted(room()) if buses is None else buses)
        shares, lock = dict.fromkeys(buses, 0.0), threading.Lock()

        def tell(bus):
            def said(share, words):
                with lock:
                    shares[bus] = share
                    told(sum(shares.values()) / len(shares), '%s %s' % (bus, words))
            return said
        told(0.0, 'STARTING %d RENODE: %s' % (len(buses), ' '.join(buses)))
        # Every bus's Renode laid in reset and all released at once, the SIL's command: their parts from one
        # instant, not each as its own came up (`protocol_emulator.started`).
        protocol_emulator.started([limb_url(port, bus) for bus in buses])
        told(0.02, 'RELEASED %d RENODE TOGETHER' % len(buses))
        with ThreadPoolExecutor(max_workers=max(1, len(buses))) as pool:
            laid = [(bus, pool.submit(EmulatedLimb, port, bus, tell(bus))) for bus in buses]
        self.limbs, failed = [], []
        for bus, future in laid:
            why = future.exception()
            if why is None:
                self.limbs.append(future.result())
            else:
                failed.append((bus, why))
        self.failed = tuple(failed)
        if not self.limbs:
            raise failed[0][1]
        self.rigs = [rig for limb in self.limbs for rig in limb.rigs]
        self.boards, self.origin = len(self.rigs), self.limbs[0].origin
        self.limb = ', '.join(limb.limb for limb in self.limbs)
        self.unlinked = None

    @property
    def on_renode(self):
        """The limbs on Renode by the names `edge.LIMBS` gives them."""
        return frozenset(name for limb in self.limbs for name in limb.on_renode)

    @property
    def arm_refused(self):
        return sum(limb.arm_refused for limb in self.limbs)

    @property
    def write_lost(self):
        return sum(limb.write_lost for limb in self.limbs)

    @property
    def shutdown(self):
        """The first limb's past a round lost, None while every limb holds."""
        return next((limb.shutdown for limb in self.limbs if limb.shutdown), None)

    @property
    def faults(self):
        """Total link refusals across arming and cyclic writes, every limb's."""
        return self.arm_refused + self.write_lost

    def sync(self, now):
        """The frame the page shows, every limb's drives' next."""
        for limb in self.limbs:
            limb.sync(now)

    def mode_badge(self):
        return mode_badge(self.rigs, self.shutdown)

    def badge(self, crc_err):
        return badge(crc_err, self.write_lost, self.arm_refused)

    def closed_note(self):
        """The closing's line: every limb closed whole in one, else where the first stopped."""
        torn = next((limb for limb in self.limbs if (limb.unlinked or (0.0,))[0] < 1.0), None)
        if torn is not None:
            return torn.closed_note()
        return '%d Renode boards (%s) closed, %d Renode stopped' % (self.boards, self.limb, len(self.limbs))

    def close(self, told=None):
        """Every limb closed side by side (`EmulatedLimb.close`), each step `told` (share, words) by its limb's;
        the last kept (`unlinked`)."""
        shares, lock = dict.fromkeys(range(len(self.limbs)), 0.0), threading.Lock()

        def tell(k):
            def said(share, words):
                with lock:
                    shares[k] = share
                    self.unlinked = (sum(shares.values()) / max(1, len(shares)), words)
                    if told is not None:
                        told(*self.unlinked)
            return said
        with ThreadPoolExecutor(max_workers=max(1, len(self.limbs))) as pool:
            for future in [pool.submit(limb.close, tell(k)) for k, limb in enumerate(self.limbs)]:
                future.result()
        self.rigs = []
