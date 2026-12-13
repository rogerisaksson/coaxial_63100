"""The robot's boards on Renode: one of its buses mirrored onto emulated boards by a thread of its own.

The page never waits on a UART: `EmulatedLimb.sync` hands it the robot's latest state; the thread writes
each held joint's angle to its board in turn, at the pace the bus answers, through the line's noise
(`edge.LINE_BER`). A write lost is the next round's; a whole round lost is no longer sporadic: the
limb's drives off."""
import math
import threading
import urllib.parse
from contextlib import suppress

from coaxial import Coaxial63100
from coaxial.errors import LINK_FAULTS, RigError
from coaxial.node import arm_stage
from coaxial.simulated.link import SIMULATED_BUSES
from machine.body import drives
from machine.senses import edge
from machine.rig.modes import EMULATED
from tools.emu.protocol_emulator import BODIES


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
        asked = dict(urllib.parse.parse_qsl(urllib.parse.urlsplit(str(port)).query))
        url = 'emulator://?' + urllib.parse.urlencode(
            {'nodes': len(units), 'world': BODIES['humanoid'][bus], 'ber': edge.LINE_BER, **asked})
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
            for k, (rig, _joint) in enumerate(self.held, 1):
                try:
                    arm_stage(rig)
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
            raise

    @property
    def faults(self):
        """Total link refusals across arming and cyclic writes."""
        return self.arm_refused + self.write_lost

    def sync(self, now):
        """The frame the page shows: its angles the drives' next."""
        self._now = now
        self._shown.set()

    def mode_badge(self):
        """The BUSES box's modbus line: buses, emulated boards on Renode, SHUTDOWN past a round lost."""
        return ('%dx10M %d emu' % (len(edge.LIMBS), len(self.rigs))
                + ' SHUTDOWN' * bool(self.shutdown))

    def badge(self, crc_err):
        """The BUSES box's refused counts: frames refused by CRC, writes timed out or refused, arm refused."""
        return 'crc %d write %d arm %d' % (crc_err, self.write_lost, self.arm_refused)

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
