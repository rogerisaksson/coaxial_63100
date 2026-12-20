"""The robot's boards on buses: a limb's boards a process, the host's Modbus RTU frames real bytes.

    block = Block(joints, buses); buses = Buses(block, limbs)   # World.wire: the processes up
    bus.arm(index); bus.short(index); bus.off(index)            # gate writes - the next pass
    bus.send(at, now, {index: degrees})     # a pass: the setpoints broadcast, every board polled
    buses.step(); buses.drain(); bus.reading(index)             # lockstep, replies read

The wire is Modbus RTU (`machine.rig.rtu`) on RS485 at BAUD over a TCP socket per bus (`socket://`).
Each pass broadcasts setpoints and polls each board; a board holds its setpoint by PD (`gains`)
within its clamp (`limit`) as its envelope derates it, and its heat (`machine.body.heat`) steps every
THERMAL_S. Shared state lives in `Block` (`FIELDS`).
"""
import collections
import copy
import math
import os
import socket
import subprocess
import sys
import time
from contextlib import suppress
from multiprocessing import resource_tracker, shared_memory
from typing import Any

from machine.body import heat, peripherals
from machine.rig import rtu
from machine.errors import MachineError
from machine.rig import links

_BUS = peripherals.bus()
BAUD, TURN_S = _BUS['baud'], _BUS['turn_s']
LOCKSTEP_S, THERMAL_S = _BUS['lockstep_s'], _BUS['thermal_s']
SPIN_S, STALL_S = _BUS['spin_s'], _BUS['stall_s']
THREADS_A_LIMB = _BUS['threads_a_limb']

#: The block's fields: name, struct format, count - a number, or per joint (J) or bus (B).
FIELDS = (('time', 'd', 1), ('seq', 'q', 1), ('epoch', 'q', 1), ('done', 'q', 'B'),
          ('written', 'q', 'B'), ('sent', 'q', 'B'), ('free_at', 'd', 'B'), ('at', 'd', '2B'),
          ('q', 'd', 'J'), ('qd', 'd', 'J'), ('limit', 'd', 'J'), ('ctrl', 'd', 'J'),
          ('hold', 'd', 'J'), ('gains', 'd', '2J'), ('air', 'd', 'J'), ('rds', 'd', 'J'),
          ('warm', 'd', 'J'), ('envelope', 'd', 1), ('drive', 'd', '6J'), ('rotor', 'd', 'J'),
          ('delta', 'd', 'J'), ('delta_d', 'd', 'J'), ('ahead', 'd', 'J'), ('scale', 'd', 'J'),
          ('emf', 'd', 'J'),
          ('ohm', 'd', 'J'),
          ('volts', 'd', 1), ('pair', 'd', 'J'), ('marked', 'q', 1),
          ('backed', 'q', 1), ('back_to', 'q', 1))

ACCEL_S = _BUS['accel_s']

HOST = links.LOOPBACK

#: What a mark keeps of a bus's boards (`tools.sim.replay`: `marked` bumped, each bus keeps its
#: own; `backed` bumped, each goes back to its mark `back_to`).
MARKED = ('target', 'rate', 'set_at', 'framed', 'accel', 'seen', 'inbox', 'mail', 'heat',
          'heat_at', 'free_at')

#: A board's reading before its first reply: still, at the room's, nothing spent, gates on.
QUIET = (0.0, 0.0, heat.AMBIENT_C, 0.0, 1.0, heat.GATES_ON)


def wire(count, baud=None, prop_s=0.0):
    """Seconds `count` bytes take on the wire, 8N1, plus one-way transmission-line propagation delay `prop_s`."""
    return count * 10.0 / (baud or BAUD) + float(prop_s)


def _count(spec, joints, buses):
    if isinstance(spec, int):
        return spec
    return int(spec[:-1] or 1) * (joints if spec[-1] == 'J' else buses)


def _exactly(sock, count):
    """`count` bytes from the socket."""
    chunks, got = [], 0
    while got < count:
        try:
            chunk = sock.recv(count - got)
        except TimeoutError as exc:
            raise MachineError('the bus timed out') from exc
        if not chunk:
            raise MachineError('the bus closed')
        chunks.append(chunk)
        got += len(chunk)
    return b''.join(chunks)


class Block:

    """The shared block, a memoryview a field: made by the world, opened by name in a process."""

    time: Any
    seq: Any
    epoch: Any
    done: Any
    written: Any
    sent: Any
    free_at: Any
    at: Any
    q: Any
    qd: Any
    limit: Any
    ctrl: Any
    hold: Any
    gains: Any

    def __init__(self, joints, buses, name=None):
        size = 8 * sum(_count(c, joints, buses) for _, _, c in FIELDS)
        if name is None:
            self.shm = shared_memory.SharedMemory(create=True, size=size)
        else:
            try:
                self.shm = shared_memory.SharedMemory(name=name, track=False)
            except TypeError:                 # before 3.13: unregistered by hand, or the
                self.shm = shared_memory.SharedMemory(name=name)   # tracker unlinks at exit
                if os.name != 'nt':
                    resource_tracker.unregister(self.shm._name, 'shared_memory')
        self.name, self.owner = self.shm.name, name is None
        self.joints, self.buses, self.views = joints, buses, []
        self._closed = False
        try:
            buf: Any = self.shm.buf
            if name is None:
                buf[:size] = bytes(size)
            at = 0
            for field, fmt, spec in FIELDS:
                n = 8 * _count(spec, joints, buses)
                view = buf[at:at + n].cast(fmt)
                setattr(self, field, view)
                self.views.append(view)
                at += n
        except BaseException:
            self.close()
            raise

    def close(self):
        if getattr(self, '_closed', False):
            return
        self._closed = True
        for view in self.views:
            view.release()
        self.views = []
        try:
            self.shm.close()
        finally:
            if self.owner:
                with suppress(FileNotFoundError):
                    self.shm.unlink()


# -- the process ---------------------------------------------------------------------------

class Segment:

    """One bus in its process: its socket, the frames in flight, its boards' loops."""

    def __init__(self, block, link, indices, baud, turn, prop_s=0.0):
        self.block, self.link, self.indices = block, link, list(indices)
        self.baud, self.turn, self.prop_s = baud, turn, float(prop_s)
        n = len(self.indices)
        #: Per board: the setpoint held (rad), its rate (rad/s), when it was set (s), and
        #: whether a frame set it - the rate is read between two frames, never from a hold.
        self.target, self.rate, self.set_at = [0.0] * n, [0.0] * n, [0.0] * n
        self.framed, self.accel = [False] * n, [0.0] * n
        #: The joint as its board's encoder sees it, rad (`delta`).
        self.seen = [0.0] * n
        #: Frames landing: (at, {unit: mdeg}); requests to answer: (at, unit, a gate write's
        #: frame or None for a poll).
        self.inbox, self.mail = collections.deque(), collections.deque()
        self.drives = [tuple(block.drive[6 * i:6 * i + 6]) for i in self.indices]
        #: Each parallel pair's boards, (first's, second's) (`pair`).
        at = {i: k for k, i in enumerate(self.indices)}
        self.pairs = [(k, at[int(block.pair[i]) - 1]) for k, i in enumerate(self.indices)
                      if block.pair[i] > 0]
        #: The phases shorted, each joint's torque a rad/s of its speed: kt^2/R, N m s/rad - a
        #: pair's kt its two drives'.
        self.damping = [d[0] * d[0] / d[1] / (2.0 if block.pair[i] else 1.0)
                        for d, i in zip(self.drives, self.indices)]
        self.heat, self.heat_at = heat.Heat(self.drives), 0.0
        self.free_at, self.received, self.bad = 0.0, 0, 0
        self.epoch = block.epoch[0]
        self.snaps, self.marked, self.backed = {}, block.marked[0], block.backed[0]
        self.server = socket.socket()
        try:
            self.server.bind((HOST, 0))
            self.server.listen(1)
            self.port = self.server.getsockname()[1]
        except BaseException:
            self.server.close()
            raise
        self.sock: Any = None

    def accept(self):
        self.server.settimeout(STALL_S)
        try:
            self.sock, _ = self.server.accept()
        except TimeoutError as exc:
            raise MachineError('the bus timed out waiting for host') from exc
        self.sock.settimeout(STALL_S)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.server.close()

    def close(self):
        """The segment's socket to the host and its listening one let go, whichever the segment holds."""
        for sock in (self.sock, self.server):
            if sock is not None:
                try:
                    sock.close()
                except OSError:
                    pass

    def hold(self, now):
        """Every board holding its `hold`, nothing in flight: a reset."""
        b = self.block
        for k, i in enumerate(self.indices):
            self.target[k], self.rate[k], self.set_at[k] = b.hold[i], 0.0, now
            self.framed[k], self.accel[k], self.seen[k] = False, 0.0, b.hold[i]
        self.inbox.clear()
        self.mail.clear()
        self.snaps.clear()
        self.free_at = now
        self.heat, self.heat_at = heat.Heat(self.drives), now

    def hear(self):
        """The host's new bytes: each frame onto the wire at its stamp, or when the wire frees."""
        b, link = self.block, self.link
        want = b.written[link] - self.received
        if want <= 0:
            return
        data = _exactly(self.sock, want)
        self.received += want
        stamps = (b.at[2 * link], b.at[2 * link + 1])
        frames, bad = rtu.requests(data)
        self.bad += bad
        for unit, fc, body in frames:
            if fc == rtu.WRITE and unit == rtu.BROADCAST:
                self.free_at = max(stamps[0], self.free_at) + wire(len(body) + 4, self.baud, self.prop_s)
                self.inbox.append((self.free_at, rtu.setpoints(body)))
            elif fc in (rtu.READ, rtu.WRITE_ONE) and 1 <= unit <= len(self.indices):
                gate = rtu.framed(bytes((unit, fc)) + body) if fc == rtu.WRITE_ONE else None
                start = max(stamps[1], self.free_at) + wire(rtu.POLL_B, self.baud, self.prop_s) + self.turn
                self.mail.append((start, unit, gate))
                self.free_at = start + wire(rtu.GATE_B if gate else rtu.REPLY_B, self.baud, self.prop_s)

    def tick(self, now):
        """A step at `now`: frames landed set the boards' targets, each board's PD writes its
        torque within its clamp, its heat steps, polls landed are answered with the board's
        state now and gate writes with their echoes."""
        b = self.block
        if b.epoch[0] != self.epoch:
            self.epoch = b.epoch[0]
            self.hold(now)
        if b.marked[0] != self.marked:
            self.marked = b.marked[0]
            while len(self.snaps) >= 32:
                self.snaps.pop(next(iter(self.snaps)))
            self.snaps[self.marked] = copy.deepcopy([getattr(self, k) for k in MARKED])
        if b.backed[0] != self.backed:
            self.backed = b.backed[0]
            for k, v in zip(MARKED, copy.deepcopy(self.snaps[b.back_to[0]])):
                setattr(self, k, v)
        h = self.heat
        self.hear()
        while self.inbox and self.inbox[0][0] <= now:
            at, setpoints = self.inbox.popleft()
            for unit, mdeg in setpoints.items():
                k = unit - 1
                if not 0 <= k < len(self.indices):
                    continue
                v, span = math.radians(mdeg / 1000.0), at - self.set_at[k]
                two = self.framed[k] and 1e-9 < span < 0.1
                rate = (v - self.target[k]) / span if two else 0.0
                self.accel[k] = (self.accel[k] + ((rate - self.rate[k]) / span - self.accel[k])
                                 * min(1.0, span / ACCEL_S)) if two else 0.0
                self.rate[k] = rate
                self.target[k], self.set_at[k], self.framed[k] = v, at, True
        # Each board's current asked, A, and its back-EMF, V: a pair's two drives each the
        # first's share plus or less the second's.
        ask: list[Any] = [None] * len(self.indices)
        emf = [0.0] * len(self.indices)
        for k, i in enumerate(self.indices):
            self.seen[k] = b.q[i] + b.delta[i]
            qd = b.qd[i] + b.delta_d[i]
            s = b.scale[i]
            if h.shorted[k]:
                # The drive's braking the world's damping (`physics.World.short`); its windings heat.
                b.ctrl[i] = 0.0
                top = b.limit[i]
                h.load(k, max(-top, min(top, -self.damping[k] * s * b.qd[i])))
            else:
                ref = self.target[k] + self.rate[k] * (now - self.set_at[k]) + b.ahead[i]
                tau = (b.gains[2 * i] * (ref - self.seen[k])
                       + b.gains[2 * i + 1] * (self.rate[k] - qd)
                       + b.rotor[i] * self.accel[k])
                ask[k], emf[k] = tau / (self.drives[k][0] * s), b.emf[i] * s * qd
            if b.warm[i] > 0.0:
                h.warm(k, b.warm[i])
                b.warm[i] = 0.0
        mixed = [(k, j) for k, j in self.pairs if ask[k] is not None and ask[j] is not None]
        top_a = [b.limit[i] / self.drives[k][0] for k, i in enumerate(self.indices)]
        for k, j in mixed:
            ak = max(-top_a[k], min(top_a[k], ask[k]))
            aj = max(-top_a[j], min(top_a[j], ask[j]))
            ask[k], ask[j], emf[k], emf[j] = (ak + aj, ak - aj, emf[k] + emf[j], emf[k] - emf[j])
            top_a[k] = top_a[j] = max(top_a[k], top_a[j]) if (top_a[k] > 0.0 and top_a[j] > 0.0) else 0.0
        got = [0.0] * len(self.indices)
        for k, i in enumerate(self.indices):
            if ask[k] is None:
                continue
            # Motoring, the back-EMF takes from the supply; braking, it adds to it.
            e = abs(emf[k])
            amps = (b.volts[0] + (-e if ask[k] * emf[k] > 0.0 else e)) / b.ohm[i]
            top = (min(top_a[k], max(0.0, amps)) * h.derate[k]
                   if h.gates[k] else 0.0)
            got[k] = max(-top, min(top, ask[k]))
            h.load(k, self.drives[k][0] * got[k])
            b.ctrl[i] = self.drives[k][0] * b.scale[i] * got[k]
        for k, j in mixed:
            one, two = self.indices[k], self.indices[j]
            b.ctrl[one] = self.drives[k][0] * b.scale[one] * (got[k] + got[j]) / 2.0
            b.ctrl[two] = self.drives[j][0] * b.scale[two] * (got[k] - got[j]) / 2.0
        if now - self.heat_at >= THERMAL_S - 1e-9:
            h.envelope = b.envelope[0] > 0.0
            h.step(now - self.heat_at, [b.air[i] for i in self.indices],
                   [b.rds[i] for i in self.indices])
            self.heat_at = now
        out = b''
        while self.mail and self.mail[0][0] <= now:
            _, unit, gate = self.mail.popleft()
            i, k = self.indices[unit - 1], unit - 1
            if gate:
                op = rtu.gate_op(gate)
                (h.short if op == rtu.GATE_SHORT else h.off if op == rtu.GATE_OFF else h.arm)(k)
                out += rtu.echo(gate)
                continue
            celsius, spent, derate, status = h.report(k)
            out += rtu.reply(unit, round(math.degrees(self.seen[k]) * 1000.0),
                             round(math.degrees(b.qd[i]) * 1000.0), round(celsius * 100.0),
                             round(spent * 1e4), round(derate * 1e4), status)
        if out:
            self.sock.sendall(out)
            b.sent[self.link] += len(out)
        b.free_at[self.link] = self.free_at


def serve(argv):
    """A process's buses, `python -m machine.rig.buses NAME J B BAUD TURN_S K=i,i..`: the ports said
    on stdout, a step a byte on stdin, over when stdin closes."""
    block = Block(int(argv[2]), int(argv[3]), argv[1])
    segments = []
    try:
        baud, turn = float(argv[4]), float(argv[5])
        for arg in argv[6:]:
            k, _, spec = arg.partition('=')
            segments.append(Segment(block, int(k), [int(i) for i in spec.split(',')], baud, turn))
        sys.stdout.write(' '.join('%d:%d' % (s.link, s.port) for s in segments) + '\n')
        sys.stdout.flush()
        for segment in segments:
            segment.accept()
        while os.read(0, 1):
            now, seq = block.time[0], block.seq[0]
            for segment in segments:
                segment.tick(now)
            for segment in segments:
                block.done[segment.link] = seq
    finally:
        for segment in segments:
            segment.close()
        block.close()


# -- the host ------------------------------------------------------------------------------

class Bus:

    """One bus as the host has it: its socket, the pass's frames out, the replies in."""

    def __init__(self, block, link, indices, port):
        self.block, self.link, self.indices = block, link, list(indices)
        self.sock = socket.create_connection((HOST, port), timeout=STALL_S)
        self.sock.settimeout(STALL_S)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.polls = b''.join(rtu.poll(unit) for unit in range(1, len(self.indices) + 1))
        self.heard: dict[int, tuple] = {i: QUIET for i in self.indices}
        #: The gate writes for the next pass, {index: rtu op}.
        self.received, self.bad, self.gating = 0, 0, {}

    def send(self, at, now, degrees):
        """The pass: the bus's setpoints {index: degrees} - every board's, none for the polls
        alone - broadcast at `at` s, then every board polled at `now`; a bus still busy a pass
        on gets nothing."""
        b, link = self.block, self.link
        if b.free_at[link] > (at if degrees else now) + LOCKSTEP_S:
            return
        frames = b''.join(rtu.gate(self.indices.index(i) + 1, op)
                          for i, op in self.gating.items()) + self.polls
        self.gating = {}
        if degrees:
            frames = rtu.broadcast(1, [round(degrees[i] * 1000.0) for i in self.indices]) + frames
        b.at[2 * link], b.at[2 * link + 1] = at, now
        self.sock.sendall(frames)
        b.written[link] += len(frames)

    def hold(self, index, degrees):
        """A board holding `degrees` still, as at a reset: what the host has of it."""
        self.heard[index] = (degrees,) + QUIET[1:]
        self.gating = {}

    def arm(self, index):
        """Board `index`'s gates on again, written with the next pass."""
        self.gating[index] = rtu.GATE_ON

    def short(self, index):
        """Board `index`'s phases shorted through the low sides, written with the next pass."""
        self.gating[index] = rtu.GATE_SHORT

    def off(self, index):
        """Board `index`'s gates off - no torque, nothing switched -, written with the next pass."""
        self.gating[index] = rtu.GATE_OFF

    def drain(self):
        """The replies the boards have sent, read: what the host last heard of each."""
        want = self.block.sent[self.link] - self.received
        if want <= 0:
            return
        data = _exactly(self.sock, want)
        self.received += want
        frames, bad = rtu.replies(data)
        self.bad += bad
        for unit, fc, body in frames:
            if fc == rtu.READ and 1 <= unit <= len(self.indices):
                angle, rate, centi_c, spent, derate, status = rtu.state(body)
                self.heard[self.indices[unit - 1]] = (angle / 1000.0, rate / 1000.0,
                                                      centi_c / 100.0, spent / 1e4, derate / 1e4,
                                                      status)

    def reading(self, index):
        """(degrees, deg/s, C, spent, derate, status) of a board as the host last heard it."""
        return self.heard[index]


def share(limbs, threads=None):
    """[[bus, ..], ..]: the limbs by process - one each with THREADS_A_LIMB hardware threads a
    limb, else shared out by their boards, the heaviest first onto the lightest."""
    threads = (os.cpu_count() or 1) if threads is None else threads
    count = max(1, min(len(limbs), threads // THREADS_A_LIMB))
    groups = [[0, []] for _ in range(count)]
    for k in sorted(range(len(limbs)), key=lambda k: -len(limbs[k])):
        lightest = min(groups, key=lambda g: g[0])
        lightest[0] += len(limbs[k])
        lightest[1].append(k)
    return [sorted(g[1]) for g in groups]


class Buses:

    """A world's buses: their processes up and connected, a Bus each - `each` in bus order, `of`
    by joint index."""

    def __init__(self, block, limbs, baud=None, turn=None):
        self.block, self.processes, self.each, self.of, self.seq = block, [], [], {}, 0
        root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
        try:
            for group in share(limbs):
                args = [sys.executable, '-m', 'machine.rig.buses', block.name, str(block.joints),
                        str(block.buses), repr(baud or BAUD), repr(turn or TURN_S)]
                args += ['%d=%s' % (k, ','.join(map(str, limbs[k]))) for k in group]
                self.processes.append(subprocess.Popen(args, cwd=root, stdin=subprocess.PIPE,
                                                       stdout=subprocess.PIPE, bufsize=0))
            ports = {}
            for process in self.processes:
                line = process.stdout.readline().decode()
                if not line:
                    raise MachineError('a bus process ended before it served')
                ports.update((int(k), int(p)) for k, _, p in (w.partition(':') for w in line.split()))
            for k, indices in enumerate(limbs):
                self.each.append(Bus(block, k, indices, ports[k]))
            self.of = {i: bus for bus in self.each for i in bus.indices}
        except BaseException:
            self.close()
            raise

    def step(self):
        """One lockstep: every process told, every bus done."""
        b = self.block
        self.seq += 1
        b.seq[0] = self.seq
        for process in self.processes:
            process.stdin.write(b'\0')
        began = time.perf_counter()
        while min(b.done) < self.seq:
            if time.perf_counter() - began > SPIN_S:
                self._alive(began)
                time.sleep(0)

    def _alive(self, began):
        for k, process in enumerate(self.processes):
            if process.poll() is not None:
                raise MachineError('bus process %d ended (%s)' % (k, process.returncode))
        if time.perf_counter() - began > STALL_S:
            raise MachineError('the buses stalled %.0f s' % STALL_S)

    def drain(self):
        for bus in self.each:
            bus.drain()

    def close(self):
        """The processes over: their stdin closed, then waited for."""
        for process in self.processes:
            for pipe in (process.stdin, process.stdout):
                try:
                    pipe.close()
                except OSError:
                    pass
        for bus in self.each:
            try:
                bus.sock.close()
            except OSError:
                pass
        for process in self.processes:
            try:
                process.wait(2.0)
            except subprocess.TimeoutExpired:
                process.kill()
                try:
                    process.wait(2.0)
                except subprocess.TimeoutExpired:
                    pass
        self.processes, self.each, self.of = [], [], {}


if __name__ == '__main__':
    serve(sys.argv)
