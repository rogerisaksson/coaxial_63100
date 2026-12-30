"""The robot's boards on Renode: as many buses as the host has cores for, the rest the stand-in's.

Each bus a limb (`EmulatedLimb`), its boards mirrored by a thread of its own; as many limbs as the host has cores
free for (`EmulatedBody`). The page never waits on a UART: `EmulatedLimb.sync` hands it the robot's latest state;
the thread writes each held joint's angle to its board in turn, at the pace the bus answers, through the line's
noise (`edge.LINE_BER`). A write lost is the next round's; a whole round lost is no longer sporadic: the limb's
drives off."""
import math
import threading
from concurrent.futures import ThreadPoolExecutor
from contextlib import suppress

from coaxial import Coaxial63100
from machine.process.forward import Forward
from machine.rig.links import EMULATOR_URL
from coaxial.errors import LINK_FAULTS, RigError
from coaxial.node import arm_stage, stood
from coaxial.simulated.link import SIMULATED_BUSES
from machine.body import drives
from machine.errors import each
from machine.process import fusa_bridge
from machine.senses import edge
from machine.rig.modes import EMULATED
from tools.emu import protocol_emulator
from tools.emu.probes import renode_cores
from terminal.renode_urls import limb_urls

#: Joint names differing between `SIMULATED_BUSES` labels and `figure.JOINTS`.
_JOINT_NAMES = {'pelvis': 'spine'}
_CLOSE_BOARD_SHARE = 0.45
#: A limb's bar: what its machines' start shows, what all its boards on the bus do, and its drives on the bus's pilot
#: the rest - armed only on the limb's first frame (`EmulatedLimb._arm`).
STARTING_SHARE, ON_BUS_SHARE, STOOD_SHARE = 0.02, 0.55, 0.45
#: The body's bar: its machines' start, and its limbs the rest.
MACHINES_SHARE, LIMBS_SHARE = 0.65, 0.35


def mode_badge(rigs, shutdown):
    """The BUSES box's modbus line: buses, emulated boards on Renode (`rigs`), SHUTDOWN past a round lost."""
    return '%dx10M %d emu' % (len(edge.LIMBS), len(rigs)) + ' SHUTDOWN' * bool(shutdown)


def badge(crc_err, write_lost, arm_refused):
    """The BUSES box's refused counts: frames refused by CRC, writes timed out or refused, arm refused."""
    return 'crc %d write %d arm %d' % (crc_err, write_lost, arm_refused)


class _Arming:

    """A limb's boards `units`, each its joint of `joints`, opened and stood on the bus's pilot, a Renode's beside
    another's: `rigs` {unit: its rig}, each step `told`. None armed: the limb arms them on its first frame."""

    def __init__(self, units, joints, told):
        self.units, self.joints, self.told = units, dict(zip(units, joints)), told
        self.rigs, self._lock, self._stood = {}, threading.Lock(), 0
        self._drives = sum(1 for j in joints if drives.passive(j) is None)

    def run(self, urls):
        """Every board, `urls` each one's: a thread a Renode."""
        groups: dict[str, list[int]] = {}
        for unit, url in zip(self.units, urls):
            groups.setdefault(url, []).append(unit)
        with ThreadPoolExecutor(max_workers=max(1, len(groups))) as pool:
            for future in [pool.submit(self._group, url, units) for url, units in groups.items()]:
                future.result()

    def _group(self, url, units):
        """One Renode's boards: all on their bus, then powered together on the bus's pilot (`stood`)."""
        for unit in units:
            rig = Coaxial63100(port=url, unit=unit, execution_mode=EMULATED).open()
            with self._lock:
                self.rigs[unit] = rig
                self.told(ON_BUS_SHARE * len(self.rigs) / len(self.units),
                          'BOARD %d OF %d ON THE BUS' % (len(self.rigs), len(self.units)))
        driven = [self.rigs[unit] for unit in units if drives.passive(self.joints[unit]) is None]
        if driven:
            stood(driven)
        with self._lock:
            self._stood += len(driven)
            self.told(ON_BUS_SHARE + STOOD_SHARE * self._stood / max(1, self._drives),
                      '%d OF %d DRIVES ON THE PILOT' % (self._stood, self._drives))


def _stood_off(*rigs):
    """Each board's drive off and its gates off, each tried whatever another raised - a drive refusing its off
    left the gates on, and a fault not the link's left the boards after it on -, that fault raised once all ran."""
    each([off for rig in rigs for off in (rig.board.drive.off, rig.gates.off)], quiet=LINK_FAULTS)


#: How far a limb on Renode has come (`EmulatedLimb._stands`), each past the one before.
WAITING, FRAMED, ARMED, ASKED_OFF, OFF = range(5)


def limb_fusa(joints):
    """Build a `FuSaBridge` bounded to each humanoid joint's mechanical travel and speed."""
    return fusa_bridge.for_joints(joints, watchdog_s=fusa_bridge.DEFAULT_NODE_WATCHDOG_S)


class EmulatedLimb:

    """One of the robot's buses - a label of the stand-in's fleet (`coaxial.simulated.link`) - on boards
    of its own on Renode (`emulator://`), in the body's world for it; what `port` asks of the
    emulator laid over that."""

    _bus_lock = None
    #: How far the limb has come (`Forward`): waiting for its first frame, a boot's gap waited out with no watchdog; framed;
    #: its held boards armed, on that frame, by the thread that supervises them from then on - armed at the end of opening,
    #: a page or a world starting past the stage's lease lapsed it before its first write -; asked off; its drives off.
    #: Each limb its own: laid once on the class, the first one off was every one's.
    _stands: Forward
    _frames = 0
    arm_refused = 0

    def _bus(self):
        lock = self._bus_lock
        if lock is None:
            lock = self._bus_lock = threading.Lock()
        return lock

    def __init__(self, port=EMULATOR_URL, bus='LA', told=None, cores=None, count=None):
        """The limb's boards opened and on the bus's pilot, each step `told` (share, words): Renode's start, each
        board on its bus, each drive stood; armed on the first frame (`_arm`)."""
        told = told or (lambda _share, _words: None)
        self.limb, nodes = SIMULATED_BUSES[bus]
        all_units = sorted(nodes)
        units = all_units if count is None else all_units[:max(1, min(len(all_units), int(count)))]
        self.joints = [_JOINT_NAMES.get(raw, raw) for raw in (nodes[u][2].replace(' ', '_') for u in units)]
        urls = limb_urls(port, bus, cores=cores, count=len(units))
        self.urls = tuple(dict.fromkeys(urls))
        self.url = self.urls[0]
        self.rigs, self.unlinked = [], None
        arming = _Arming(units, self.joints, told)
        try:
            told(STARTING_SHARE, 'STARTING %d RENODE: %d STM32H753 (%s)' % (len(self.urls), len(units), self.limb))
            protocol_emulator.started(self.urls)
            self.write_lost, self.shutdown, self._now = 0, None, {}
            arming.run(urls)
            rigs_map = arming.rigs
            self.rigs = [rigs_map[u] for u in units]
            self.origin = self.rigs[0].origin
            self.held = [(rigs_map[u], j) for u, j in zip(units, self.joints) if drives.passive(j) is None]
            self.fusa = limb_fusa([j for _r, j in self.held])
            self._bus_lock = threading.Lock()
            self._stands = Forward(WAITING)
            self._shown, self._stop = threading.Event(), threading.Event()
            self._thread = threading.Thread(target=self._run, daemon=True)
            self._thread.start()
        except BaseException:
            for rig in arming.rigs.values():
                with suppress(Exception):
                    rig.close()
            self.rigs = []
            for url in self.urls:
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
        self.fusa.heartbeat()
        self._stands.come(FRAMED)
        self._frames += 1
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

    def _write_held(self, rig, theta):
        with self._bus():
            if self._stands.at >= ASKED_OFF:
                return False
            rig.board.drive.write(theta=theta)
            return True

    def _waited(self):
        """True once the next frame has come or, the first one seen, the watchdog's time has passed without one: the
        pass then steps the watchdog on the last frame, so a pump stalled or a page gone trips the limb's STO."""
        self._shown.wait(None if self._stands.at == WAITING else self.fusa.left_s())
        return True

    def _arm(self):
        """Every held board armed, on the first frame: its stage leased to the FuSa watchdog first - a page gone still
        past it lets the board drop the stage by itself, and a lease stated after the arming forgot a lapse -, then
        armed on the model, holding; a refusal counted. None once disarm or close is asked, nor once armed."""
        if not self._stands.come(ARMED):
            return
        lease = float(self.fusa.sup.raw.watchdog_s)
        for rig, _joint in self.held:
            with self._bus():
                if self._stands.at >= ASKED_OFF or self._stop.is_set():
                    return
                try:
                    rig.gates.lease(lease)
                    arm_stage(rig, piloted=True)
                    rig.board.drive.configure(source='model')
                    rig.board.drive.hold()
                except LINK_FAULTS:
                    self.arm_refused += 1

    def _run(self):
        """The limb's thread, and its edge: whatever a pass raises turns every drive off, saying why - the thread
        ended on it and left the boards armed on their last angle."""
        try:
            self._passes()
        except Exception as exc:            # the supervisor's edge: a pass raising stands the drives down
            said = '%s: %s' % (type(exc).__name__, exc)
            self.shutdown = ('%s, then %s' % (self.shutdown, said) if self.shutdown
                             else '%s: %s, drives off' % (self.limb, said))
            self._off()

    def _passes(self):
        lost, written = 0, 0
        while self._waited() and not self._stop.is_set() and lost < len(self.held):
            self._shown.clear()
            frame = self._frames
            if self._stands.at >= ASKED_OFF:
                self.shutdown = self.shutdown or ('%s: FuSa STO tripped, drives off' % self.limb)
                self._off()
                return
            self._arm()
            dt = self.fusa.wall_dt()
            angles = self._now['angles']
            targets = [
                float(self.fusa.sup.raw.out_pos[i]) if angles.get(joint) is None else math.radians(angles[joint])
                for i, (_rig, joint) in enumerate(self.held)
            ]
            sto = self.fusa.step(dt, targets, bus_stale=lost, estop=int(bool(self._now.get('estop'))))
            if sto:
                self.shutdown = '%s: FuSa STO (%s), drives off' % (self.limb, self.fusa.why())
                self._off()
                return
            if frame != written:            # woken a hair before the watchdog's time there is no frame's to write
                written, lost = frame, self._framed_on(angles, lost)
        if lost:
            self.shutdown = '%s: %d writes lost in a row, a round of the limb\'s boards: drives off' % (self.limb, lost)
            self._off()

    def _framed_on(self, angles, lost):
        """Each held board whose joint the frame's `angles` tell written its supervisor's own: how many writes in a row
        the link has lost by the last, `lost` before the first."""
        for i, (rig, joint) in enumerate(self.held):
            if self._stop.is_set():
                break
            if angles.get(joint) is None:
                continue
            try:
                if not self._write_held(rig, float(self.fusa.sup.raw.out_pos[i])):
                    break
                lost = 0
            except LINK_FAULTS + (RigError,):
                self.write_lost, lost = self.write_lost + 1, lost + 1
        return lost

    def _off(self):
        with self._bus():
            if self._stands.come(OFF):
                _stood_off(*(rig for rig, _joint in self.held))

    def disarm(self) -> None:
        """Signal non-blocking ISO 13849 STO disarm on this limb's bus thread."""
        self._stands.come(ASKED_OFF)
        self._shown.set()
        if not self._thread.is_alive() and self._stands.at != OFF:
            threading.Thread(target=self._off, daemon=True).start()

    def _close_rigs(self, on_board=None):
        """Stop bus thread, disarm drives/gates, and close every rig; return `(board_count, urls)`. The boards of
        one Renode in turn, as they share a bus, the Renodes side by side: in turn, three boards on a Renode each
        closed in 4.6 s, 1.5 s a board."""
        self._stop.set()
        self._shown.set()
        rigs = list(self.rigs)
        n = len(rigs)
        held = {id(rig) for rig, _joint in self.held}
        shared: dict = {}
        for rig in rigs:
            shared.setdefault(getattr(rig, 'port', None), []).append(rig)

        def close(group):
            try:
                with self._bus():
                    if self._stands.at != OFF:
                        _stood_off(*(rig for rig in group if id(rig) in held))
            finally:
                for rig in group:
                    with suppress(Exception):
                        rig.close()
                    if on_board is not None:
                        on_board()

        try:
            if self._thread.is_alive():
                self._thread.join(timeout=5.0)
        finally:
            self.rigs = []
            try:
                with ThreadPoolExecutor(max_workers=max(1, len(shared))) as pool:
                    for future in [pool.submit(close, group) for group in shared.values()]:
                        future.result()
            finally:
                # closed, the limb is disarmed: a disarm asked after told the closed boards' drives off once more
                self._stands.come(OFF)
        return n, getattr(self, 'urls', (self.url,))

    def close(self, told=None):
        """Stop bus thread, disarm drives/gates, close boards, and stop Renode processes via `told`."""
        total = len(self.rigs)
        closed, lock = [0], threading.Lock()

        def on_board():
            with lock:
                closed[0] += 1
                share = _CLOSE_BOARD_SHARE * closed[0] / max(1, total)
                words = 'CLOSING %d OF %d STM32H753' % (closed[0], total)
                self.unlinked = (share, words)
                if told is not None:
                    told(share, words)

        n, urls = self._close_rigs(on_board=on_board)
        protocol_emulator.release_urls(urls, told=told, span=(_CLOSE_BOARD_SHARE, 1.0))
        note = '%d Renode boards (%s) closed, %d Renode stopped' % (n, self.limb, len(urls))
        self.unlinked = (1.0, note)
        return note


#: The robot's buses on Renode in the order its page lays them (`granted`): the left arm's first - the one limb an
#: EMU page laid on every host before -, then the legs', the right arm's and the axis'.
ORDER = ('LA', 'LL', 'RL', 'RA', 'AX')


def plan_buses(free, order=ORDER):
    """`((bus, emu_boards), ...)` allocating 1 board = 1 Renode = 1 core across `free` remaining cores."""
    out, left = [], max(0, int(free))
    for bus in order:
        if left <= 0:
            break
        take = min(len(SIMULATED_BUSES[bus][1]), left)
        out.append((bus, take))
        left -= take
    return tuple(out)


def granted(free, order=ORDER):
    """The buses of `order` carrying at least one emulated board across `free` Renode cores."""
    return [bus for bus, _n in plan_buses(free, order=order)]


def renodes_of(free, order=ORDER):
    """`(chosen_buses, emu_boards, renodes)` for `free` Renode cores (1 board = 1 Renode = 1 core)."""
    planned = plan_buses(free, order=order)
    emu = sum(n for _b, n in planned)
    return tuple(b for b, _n in planned), emu, emu


def _planned(free, buses):
    """([(bus, its boards)] emulated on `free` cores, the cores a bus is held to or None): `buses` whole where they are
    given, else what the cores hold (`plan_buses`)."""
    if buses is None:
        return list(plan_buses(free)), None
    planned = [(b, len(SIMULATED_BUSES[b][1])) for b in buses]
    return planned, None if free >= sum(n for _b, n in planned) else max(1, int(free))


def _opened(port, planned, per_bus, told):
    """[(bus, the future of its limb)], done: the limbs of `planned` opened and armed side by side, their machines
    started first, each step `told` as a share of the whole."""
    names = [b for b, _n in planned]
    urls = [u for b, cnt in planned for u in dict.fromkeys(limb_urls(port, b, cores=per_bus, count=cnt))]
    shares, lock = dict.fromkeys(names, 0.0), threading.Lock()

    def tell(bus):
        def said(share, words):
            with lock:
                shares[bus] = share
                told(MACHINES_SHARE + LIMBS_SHARE * sum(shares.values()) / len(shares), '%s %s' % (bus, words))
        return said
    told(0.0, 'STARTING %d RENODE: %s' % (len(urls), ' '.join(names)))
    protocol_emulator.started(urls, told=lambda share, words: told(MACHINES_SHARE * share, words))
    with ThreadPoolExecutor(max_workers=max(1, len(planned))) as pool:
        return [(b, pool.submit(EmulatedLimb, port, b, tell(b), per_bus, cnt)) for b, cnt in planned]


class EmulatedBody:

    """The robot's buses on Renode, 1 Renode per board across remaining cores (`renode_cores`, `plan_buses`),
    keeping Windows (Core 0) and SIM free; remaining boards stay SIL. `asked` total boards, `rigs` emulated."""

    def __init__(self, port=EMULATOR_URL, told=None, buses=None, sim_running=False):
        """The limbs of `planned` (`plan_buses(renode_cores(...))` unless `buses` given) opened and armed side
        by side, each step `told` (share, words); fallback cleanly to 0 Renodes when 0 cores remain."""
        told = told or (lambda _share, _words: None)
        self.asked = sum(len(nodes) for _limb, nodes in SIMULATED_BUSES.values())
        planned, per_bus = _planned(renode_cores(sim_running=sim_running), buses)
        if not planned:
            from coaxial.comm.session import Origin
            self.limbs, self.failed, self.rigs, self.renodes = [], (), [], 0
            self.boards, self.limb, self.unlinked = 0, 'none', None
            self.origin = Origin(False, 'Simulated', 0, 'simulated', 'Simulated - 0 free Renode cores', 'SIL', 1)
            return
        laid = _opened(port, planned, per_bus, told)
        self.limbs: list = [future.result() for _bus, future in laid if future.exception() is None]
        failed = [(bus, why) for bus, future in laid if (why := future.exception()) is not None]
        self.failed = tuple(failed)
        if not self.limbs:
            raise failed[0][1]
        self.rigs = [rig for limb in self.limbs for rig in limb.rigs]
        self.renodes = sum(len(limb.urls) for limb in self.limbs)
        raw_origin = self.limbs[0].origin
        self.origin = (raw_origin._replace(port=EMULATOR_URL, label='Emulated MCU at %s' % EMULATOR_URL)
                       if str(port) == EMULATOR_URL else raw_origin)
        self.boards = len(self.rigs)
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
        return '%d Renode boards (%s) closed, %d Renode stopped' % (self.boards, self.limb, self.renodes)

    def disarm(self) -> None:
        """Immediately disarm every emulated limb on FuSa STO / estop."""
        for limb in self.limbs:
            limb.disarm()

    def close(self, told=None):
        """Close every limb's boards in parallel and stop all Renode instances with aggregate progress."""
        total_b = max(1, len(self.rigs))
        closed_b, lock = [0], threading.Lock()

        def on_board():
            with lock:
                closed_b[0] += 1
                share = _CLOSE_BOARD_SHARE * closed_b[0] / total_b
                words = 'CLOSING %d OF %d STM32H753' % (closed_b[0], total_b)
                self.unlinked = (share, words)
                if told is not None:
                    told(share, words)

        with ThreadPoolExecutor(max_workers=max(1, len(self.limbs))) as pool:
            results = [pool.submit(limb._close_rigs, on_board) for limb in self.limbs]
        closed_limbs = [fut.result() for fut in results]
        all_urls = tuple(dict.fromkeys(u for _n, urls in closed_limbs for u in urls))
        for limb, (n_k, urls_k) in zip(self.limbs, closed_limbs):
            limb.unlinked = (1.0, '%d Renode boards (%s) closed, %d Renode stopped' % (n_k, limb.limb, len(urls_k)))

        def on_renode(share, words):
            self.unlinked = (share, words)
            if told is not None:
                told(share, words)

        if all_urls:
            protocol_emulator.release_urls(all_urls, told=on_renode, span=(_CLOSE_BOARD_SHARE, 1.0))
        else:
            on_renode(1.0, '%d OF %d RENODE STOPPED' % (self.renodes, self.renodes))
        self.rigs = []
