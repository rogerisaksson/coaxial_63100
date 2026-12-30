"""Round-7 checks of the Python layer: locks over a fork, a drop, a refused build, a board's words."""
import json
import os
import shutil
import struct
import subprocess
import sys
import tempfile
import threading
import time

from tools.dev.job_limit import bounded

#: The longest a forked child, a thread holding a lock, an ended interpreter or a client's end is waited for, s by
#: hand - in a relay's job what is left of its limit (`job_limit.bounded`): each a fraction of a second where the code
#: is sound and the host idle, a cold interpreter's start more on a loaded one, and forever where one hangs.
WAIT_S = 5.0
#: The most one wait takes of a relay's job, s: one that stands takes no more, and the checks after it have their time.
MOST_S = 40.0
#: How long a forked child tries a lock its parent's thread held, s: free at once where the child frees it.
HELD_S = 0.2
#: The longest a gate writer is waited for, to tell its first gate or let go, s by hand (`job_limit.bounded`):
#: A writer's own waits as it is let go (`gate_writer`), 7 s at the most, and more; a cold writer's start, git's with it.
CLOSE_S = 8.0
#: A gate's records queued as its writer is dropped, its last held in the writer's pipe till the drop has returned
#: (`_Held`): written in milliseconds by a writer up.
RECORDS = 1000
#: A stand-in robot's boards: (bus, unit, joint index, joint, last on its bus) - two on one bus, one on another.
ROWS = [(0, 1, 0, 'j0', False), (0, 2, 1, 'j1', True), (1, 1, 2, 'j2', True)]
#: Each stand-in board's gearbox ratio: every one homed (a pair's 0 is not).
RATIO = 10.0
#: A board's refusal of the function it is asked: that function with its high bit set, then the exception code - 3,
#: an illegal data value (Modbus application protocol, 7).
REFUSED, ILLEGAL_VALUE = 0x80, 3
#: The bytes of an FC16 write its answer repeats, framed: unit, function, address, count.
ECHOED = 6
#: Each round's functions by bus as a bring-up of ROWS asks them, every board answering: configured and gated,
#: polled, zeroed - the first boards of both buses, then the second of the first.
ROUNDS = [{0: [16, 6], 1: [16, 6]}, {0: [3], 1: [3]}, {0: [16], 1: [16]}, {0: [16, 6]}, {0: [3]}, {0: [16]}]

#: A process asking a build as its interpreter ends, where no thread can start: what `building` left, a JSON line.
_LATE = r'''
import builtins, hashlib, json, uuid
from tools.cores import held
SOURCE = '/* round 7: a build asked as the interpreter ends %s */\n' % uuid.uuid4().hex


class _Late:
    def __del__(self):
        key = hashlib.sha1(SOURCE.encode()).hexdigest()
        try:
            job, raised = held.building(SOURCE, 'round7_late', False), None
        except BaseException as e:
            job, raised = held.BUILDING.get(key), type(e).__name__
        print(json.dumps({'raised': raised, 'done': bool(job and job['done'].is_set()), 'running': held._RUNNING[0],
                          'why': type((job or {}).get('why')).__name__}), flush=True)


builtins._ = _Late()
'''


def _within(seconds):
    """`job_limit.bounded`, MOST_S of it at the most: all that was left of the job went to one hung check, and five after it were told red."""
    return min(MOST_S, bounded(seconds))


def _forked(work):
    """Whether `work()` is true in a forked child inside WAIT_S, the child killed past it; False with no fork."""
    import signal
    import warnings
    if sys.platform == 'win32':
        return False
    with warnings.catch_warnings():
        warnings.simplefilter('ignore', DeprecationWarning)
        pid = os.fork()
    if pid == 0:
        code = 1
        try:
            code = 0 if work() else 1
        finally:
            os._exit(code)
    until = time.monotonic() + _within(WAIT_S)
    while time.monotonic() < until:
        done, status = os.waitpid(pid, os.WNOHANG)
        if done:
            return os.WIFEXITED(status) and os.WEXITSTATUS(status) == 0
        time.sleep(0.005)
    os.kill(pid, signal.SIGKILL)
    os.waitpid(pid, 0)
    return False


def _check_forked_drives(report):
    """A forked child takes the stand-in drive's locks a thread of its parent held at the fork, and runs the drive
    (`slots.freed_on_fork`, `stand.DRIVES_LOCK`): held there for good, its first use hung."""
    name = "a forked child frees the drives' locks its parent's thread held, and runs a drive"
    if sys.platform == 'win32':
        report.skip(name, 'POSIX only')
        return
    from tools.cores import build as c_build
    if c_build.find_cc() is None:
        report.skip(name, 'no C compiler: no stand-in drive')
        return
    from coaxial.simulated.drive import device
    from tools.cores import stand
    drive = device.SimulatedDrive()
    locks = (drive._lock, device.DRIVES._lock, stand.DRIVES_LOCK)
    taken, let = threading.Event(), threading.Event()

    def _hold():
        with drive._lock, device.DRIVES._lock, stand.DRIVES_LOCK:
            taken.set()
            let.wait(_within(WAIT_S))

    holder = threading.Thread(target=_hold, daemon=True)
    holder.start()
    taken.wait(_within(WAIT_S))
    child = _forked(lambda: all([lock.acquire(timeout=HELD_S) for lock in locks]) and bool(drive.state()))
    let.set()
    holder.join(_within(WAIT_S))
    report.check(name, child and not holder.is_alive(), 'child %s' % child)


def _check_collected_beside_the_lock(report):
    """A drive let go in a cycle is collected on one thread while another holds the slots' lock (`slots.Slots._release`), its slot
    back at once: waited for there, a holder that waits on the collecting thread was never let go, and the suite stood its 300 s."""
    import gc
    name = "a drive is collected while another thread holds its slots' lock"
    from tools.cores import build as c_build
    if c_build.find_cc() is None:
        report.skip(name, 'no C compiler: no stand-in drive')
        return
    from coaxial.simulated.drive import device
    was = gc.isenabled()
    gc.disable()                                    # collected below and nowhere before
    try:
        drive = device.SimulatedDrive()
        slot, drive.itself = drive._slot, drive
        del drive
        collecting = threading.Thread(target=gc.collect, daemon=True)
        with device.DRIVES._lock:
            collecting.start()
            collecting.join(_within(WAIT_S))
            ended = not collecting.is_alive()
            back = slot in device.DRIVES.free
        collecting.join(_within(WAIT_S))
    finally:
        if was:
            gc.enable()
    report.check(name, ended and back, 'ended %s, slot %d back %s' % (ended, slot, back))


class _Held:

    """A record's number its gate's pipe takes once `let` is set: the gate held in its writer's pipe till then."""

    def __init__(self, value, let):
        self.value, self.let = value, let

    def __reduce__(self):
        self.let.wait(_within(WAIT_S))
        return float, (self.value,)


def _check_drop_lets_writer_go(report):
    """A telemetry fault's drop lets its gate writer go beside the robot's loop (`gate.Scope.dropped`), the gate
    queued before written whole and told: let go in the loop, the writer was waited for and reaped first. The writer
    up first, a gate of its told, and the gate dropped held in its pipe till the drop has returned (`_Held`): its start
    is no part of the drop's waits, and it cannot end before the drop has returned."""
    from machine.rig import gate
    scope, folder, heard, let = gate.Scope(), tempfile.mkdtemp(prefix='round7_gate_'), [], threading.Event()
    path, meta = os.path.join(folder, 'dropped.jsonl'), {'n': 1, 'name': 'round7', 'streams': {'x': {'kind': 'record'}}}
    scope.writer.write(0, (heard.append, {'t': -1.0}), (os.path.join(folder, 'first.jsonl'), meta, {'x': ([0.0], [0.0])},
                                                         {'n': 1, 'name': 'round7'}))
    writer = scope.writer.begun().process
    up = _until(lambda: heard, _within(CLOSE_S))
    times = [float(t) for t in range(RECORDS)]
    scope.writer.write(1, (heard.append, {'t': 0.0}), (path, meta, {'x': (times, times[:-1] + [_Held(times[-1], let)])},
                                                        {'n': 1, 'name': 'round7'}))
    try:
        scope.dropped({'heard': None})
        beside = writer.poll() is None
    finally:
        let.set()
    closing = scope.writer.closing
    if closing is not None:
        closing.join(_within(CLOSE_S))
    ended = (closing is None or not closing.is_alive()) and writer.poll() is not None
    gates = gate.read(path) if ended and os.path.exists(path) else []
    whole = len(gates) == 1 and gates[0]['trailer'] is not None and heard[1:] == [{'t': 0.0, 'records': RECORDS}]
    shutil.rmtree(folder, ignore_errors=True)
    report.check("a drop lets the gate writer go beside the robot's loop, the gate queued before written whole",
                 up and beside and ended and whole,
                 'writer up %s, beside %s, ended %s, whole %s' % (up, beside, ended, whole))


def _check_refused_builder(report):
    """A build whose thread cannot start (`held._started`, the interpreter ending) is told done with that fault: it
    raised out of `building`, its job left undone and a builder counted that never ran."""
    import tools
    host = os.path.dirname(os.path.dirname(os.path.abspath(tools.__file__)))
    wait_s = _within(WAIT_S)
    try:
        run = subprocess.run([sys.executable, '-X', 'utf8', '-c', _LATE], cwd=host, capture_output=True, text=True,
                             timeout=wait_s, env=dict(os.environ, PYTHONPATH=host))
        said = json.loads(run.stdout.strip().splitlines()[-1]) if run.stdout.strip() else {}
    except subprocess.TimeoutExpired:
        said = {'hung': 'no end in %.0f s' % wait_s}
    report.check('a build whose thread the host refuses is told done with that fault, no builder counted',
                 said.get('raised') is None and said.get('done') is True and said.get('running') == 0, said)


class _Named:

    """A bare object of the attributes given."""

    def __init__(self, **named):
        self.__dict__.update(named)


def _bring_up(refuse=(), lose=()):
    """A stand-in robot of ROWS brought up (`NativeBody._brought_up`) on stand-in boards: those of `refuse` refuse
    their gate, those of `lose` lose their first answer to the line. (each round's functions by bus, each board's
    writes heard, what it raised)."""
    import numpy as np
    from machine.rig import rtu
    from tools.cores import native_body, sil_master
    body = object.__new__(native_body.NativeBody)
    body.rows, body.limbs, body.pair_by, body.imu_k = ROWS, [[0, 1], [2]], {}, None
    body.ratio, body.kt_j = [RATIO] * len(ROWS), [1.0] * len(ROWS)
    rounds, heard = [], {k: [] for k in range(len(ROWS))}

    def _answer(k, frame):
        heard[k].append(frame)
        if frame[1] == rtu.WRITE_ONE and k in refuse:
            return rtu.framed(bytes((frame[0], frame[1] | REFUSED, ILLEGAL_VALUE)))
        if frame[1] == rtu.READ:
            words = struct.pack(sil_master.STATE_FORMAT, *([0] * len(sil_master.STATE_FORMAT[1:])))
            return rtu.framed(struct.pack('>BBB', frame[0], rtu.READ, len(words)) + words)
        return frame if frame[1] == rtu.WRITE_ONE else rtu.framed(frame[:ECHOED])

    def _rounds(frames, step_s=1e-3):
        rounds.append({b: [f[1] for f in out] for b, out in frames.items()})
        said = {}
        for b, out in frames.items():
            for frame in out:
                k = next(k for k, row in enumerate(ROWS) if row[:2] == (b, frame[0]))
                said[k] = said.get(k, b'') + _answer(k, frame)
        return {k: b'' if k in lose and len(heard[k]) <= 2 else got for k, got in said.items()}

    body._rounds = _rounds
    world = _Named(data=_Named(qpos=np.array([0.1, 0.2, 0.3])), qadr=[0, 1, 2], gains=np.ones((len(ROWS), 2)))
    try:
        body._brought_up(world)
    except RuntimeError as error:
        return rounds, heard, str(error)
    return rounds, heard, None


def _check_bring_up_reads_writes(report):
    """A bring-up reads each write's answer as it reads a homing poll's (`NativeBody._told`): a board that refused
    one ran on, untold; every board answering, its rounds and frames are as before."""
    rounds, _heard, raised = _bring_up()
    _r, _h, refused = _bring_up(refuse=(1,))
    report.check("a board refusing a bring-up write is refused by its joint's name; all answering, rounds as before",
                 rounds == ROUNDS and raised is None and refused is not None and 'j1' in refused,
                 (len(rounds), raised, refused))
    rounds, heard, raised = _bring_up(lose=(0,))
    again = [f[1] for f in heard[0][:4]]
    report.check("a bring-up write's answer lost to the line is asked again, the bring-up then whole",
                 raised is None and again == [16, 6, 16, 6] and len(rounds) == len(ROUNDS) + 1,
                 (again, len(rounds), raised))


def _until(ready, wait_s):
    """Whether `ready()` comes true within `wait_s`, looked at every few milliseconds."""
    until = time.monotonic() + wait_s
    while not ready():
        if time.monotonic() > until:
            return False
        time.sleep(0.01)
    return True


def _check_forked_observers(report):
    """A forked child takes the thermal observer's, the DAQ's and the builds' locks a thread of its parent held at the
    fork, forgets that thread's build and keeps its own, and holds the lock its forking thread held (`build_claimed._forked`,
    `slots.freed_on_fork`): held, its first use or build waited for good."""
    name = "a forked child frees the observer's, the DAQ's and the builds' locks, keeps the forking thread's own"
    if sys.platform == 'win32':
        report.skip(name, 'POSIX only')
        return
    from tools.cores import build as c_build, build_claimed as c_build_claimed
    if c_build.find_cc() is None:
        report.skip(name, 'no C compiler: no stand-in observer')
        return
    from coaxial.simulated import slots
    from coaxial.simulated.acquire.daq import SimulatedDaq
    from coaxial.simulated.thermal.observer import SimulatedThermal
    observer, daq, own = SimulatedThermal(), SimulatedDaq(), slots.freed_on_fork(threading.RLock())
    theirs, mine, markers = 'round7_theirs.building', 'round7_mine.building', c_build_claimed.ACTIVE_MARKERS
    taken, let = threading.Event(), threading.Event()
    with c_build_claimed.ACTIVE_LOCK:
        markers[mine] = threading.get_ident()

    def _hold():
        with observer._lock, daq._lock, c_build_claimed.ACTIVE_LOCK:
            markers[theirs] = threading.get_ident()
            taken.set()
            let.wait(_within(WAIT_S))
            markers.pop(theirs, None)

    holder = threading.Thread(target=_hold, daemon=True)
    holder.start()
    taken.wait(_within(WAIT_S))
    with own:
        child = _forked(lambda: all([lock.acquire(timeout=HELD_S) for lock in
                                     (observer._lock, daq._lock, c_build_claimed.ACTIVE_LOCK)])
                        and own._is_owned() and mine in markers and theirs not in markers)
    let.set()
    holder.join(_within(WAIT_S))
    with c_build_claimed.ACTIVE_LOCK:
        markers.pop(mine, None)
    report.check(name, child and not holder.is_alive(), 'child %s' % child)


def _check_told_after_restart(report):
    """A gate written after its writer died is told (`gate.Scope._every`): the writer is asked before the gate is
    laid pending, as its restart empties what is pending - laid first, it was never told."""
    import collections
    from machine.rig import gate
    scope, folder, heard = gate.Scope(), tempfile.mkdtemp(prefix='round7_told_'), []
    ring = {'lay': None, 'period': None, 'd': collections.deque([(0.5, {'x': 1.0})]),
            'meta': {'by': 'round7', 'kind': 'record', 'period_s': None}}
    spec = {'tag': 'round7', 'every_s': 0.1, 'pre_s': 0.0, 'post_s': 0.0, 'count': None}
    scope.gates[0] = {'spec': spec, 'streams': ['events'], 'events': ring, 'told': heard.append,
                      'path': os.path.join(folder, 'told.jsonl'), 'open': None, 'n': 0, 'from': 0.0, 'buckets': {}}
    dead = scope.writer.begun().process
    dead.kill()
    dead.wait(_within(WAIT_S))
    scope._every(0, 1.0, True)
    wait_s = _within(CLOSE_S)
    told = _until(lambda: heard, wait_s)
    scope.close()
    shutil.rmtree(folder, ignore_errors=True)
    report.check("a gate written after its writer died is told, the writer asked before the gate is laid pending",
                 told and heard[0]['event'] == 'every' and heard[0]['records'] == 1,
                 heard if told else 'none told in %.0f s' % wait_s)


def _check_dead_client_reaped(report):
    """A client that queued more commands than the loop's queue holds and then ended, the loop taking none (held or
    paused): its reader sees its end while it waits for room (`introspect._gone`), and its socket is let go before
    its end waits on the loop - waiting on room, its reader, socket and threads were held for good."""
    import contextlib
    import socket
    from machine.process import introspect
    server = introspect.attach({'each': [], 'g': {'t': 0.0}}, 0)       # its hook never run: a loop that takes none
    sock = socket.create_connection(('127.0.0.1', server.server_address[1]), timeout=_within(WAIT_S))
    full = ended = gone = False
    try:
        sock.sendall(b''.join(b'{"x": %d}\n' % k for k in range(introspect.ASKED + 4)))
        full = _until(server.commands.full, _within(WAIT_S))
        sock.shutdown(socket.SHUT_WR)                                    # its end, as a client's that died
        with contextlib.suppress(OSError):
            ended = sock.recv(1) == b''                                  # the server's end let go: an end of file
        gone = _until(lambda: not server.clients, _within(WAIT_S))
    finally:
        sock.close()
        server.shutdown()
        server.server_close()
    report.check("a client that queued past the loop's queue and ended is let go while the loop takes none",
                 full and ended and gone, 'queue full %s, socket let go %s, client gone %s' % (full, ended, gone))


def test_round7_py(report):
    """Verify locks freed in a forked child, a drop beside the loop, a refused build's end and a board's words read."""
    _check_forked_drives(report)
    _check_collected_beside_the_lock(report)
    _check_drop_lets_writer_go(report)
    _check_refused_builder(report)
    _check_bring_up_reads_writes(report)
    _check_forked_observers(report)
    _check_told_after_restart(report)
    _check_dead_client_reaped(report)
