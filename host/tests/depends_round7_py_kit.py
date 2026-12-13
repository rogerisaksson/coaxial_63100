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

#: The longest a forked child, a thread holding a lock or an ended interpreter is waited for, s: each is a fraction of
#: a second where the code is sound, and forever where one hangs.
WAIT_S = 5.0
#: How long a forked child tries a lock its parent's thread held, s: free at once where the child frees it.
HELD_S = 0.2
#: The longest a gate writer let go is waited for, s: `gated.close_writer`'s own waits, 7 s at the most, and more.
CLOSE_S = 8.0
#: A gate's records queued as its writer is dropped: written in milliseconds, so the writer lives on its start.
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
            job, raised = held._BUILDING.get(key), type(e).__name__
        print(json.dumps({'raised': raised, 'done': bool(job and job['done'].is_set()), 'running': held._RUNNING[0],
                          'why': type((job or {}).get('why')).__name__}), flush=True)


builtins._ = _Late()
'''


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
    until = time.monotonic() + WAIT_S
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
    (`slots.freed_on_fork`, `stand._DRIVES_LOCK`): held there for good, its first use hung."""
    name = "a forked child frees the drives' locks its parent's thread held, and runs a drive"
    if sys.platform == 'win32':
        report.check(name, True, 'POSIX only')
        return
    from tools.cores import build as c_build
    if c_build.find_cc() is None:
        report.check(name, True, 'no C compiler: no stand-in drive')
        return
    from coaxial.simulated.drive import device
    from tools.cores import stand
    drive = device.SimulatedDrive()
    locks = (drive._lock, device._DRIVES._lock, stand._DRIVES_LOCK)
    taken, let = threading.Event(), threading.Event()

    def _hold():
        with drive._lock, device._DRIVES._lock, stand._DRIVES_LOCK:
            taken.set()
            let.wait(WAIT_S)

    holder = threading.Thread(target=_hold, daemon=True)
    holder.start()
    taken.wait(WAIT_S)
    child = _forked(lambda: all([lock.acquire(timeout=HELD_S) for lock in locks]) and bool(drive.state()))
    let.set()
    holder.join(WAIT_S)
    report.check(name, child and not holder.is_alive(), 'child %s' % child)


def _check_drop_lets_writer_go(report):
    """A telemetry fault's drop lets its gate writer go beside the robot's loop (`gate.Scope.dropped`), the gate
    queued before written whole and told: let go in the loop, the writer was waited for and reaped first."""
    from machine.rig import gate
    scope, folder, heard = gate.Scope(), tempfile.mkdtemp(prefix='round7_gate_'), []
    path = os.path.join(folder, 'dropped.jsonl')
    jobs, writer = scope._writer(), scope.writer
    taken = {'x': ([float(t) for t in range(RECORDS)], [float(t) for t in range(RECORDS)])}
    scope.pending[0] = (heard.append, {'t': 0.0})
    jobs.put((0, path, {'n': 1, 'name': 'round7', 'streams': {'x': {'kind': 'record'}}}, taken,
              {'n': 1, 'name': 'round7'}))
    scope.dropped({'heard': None})
    beside = writer is not None and writer.poll() is None
    closing = getattr(scope, '_closing', None)
    if closing is not None:
        closing.join(CLOSE_S)
    ended = (closing is None or not closing.is_alive()) and writer is not None and writer.poll() is not None
    gates = gate.read(path) if ended and os.path.exists(path) else []
    whole = len(gates) == 1 and gates[0]['trailer'] is not None and heard == [{'t': 0.0, 'records': RECORDS}]
    shutil.rmtree(folder, ignore_errors=True)
    report.check("a drop lets the gate writer go beside the robot's loop, the gate queued before written whole",
                 beside and ended and whole, 'beside %s, ended %s, whole %s' % (beside, ended, whole))


def _check_refused_builder(report):
    """A build whose thread cannot start (`held._started`, the interpreter ending) is told done with that fault: it
    raised out of `building`, its job left undone and a builder counted that never ran."""
    import tools
    host = os.path.dirname(os.path.dirname(os.path.abspath(tools.__file__)))
    try:
        run = subprocess.run([sys.executable, '-X', 'utf8', '-c', _LATE], cwd=host, capture_output=True, text=True,
                             timeout=WAIT_S, env=dict(os.environ, PYTHONPATH=host))
        said = json.loads(run.stdout.strip().splitlines()[-1]) if run.stdout.strip() else {}
    except subprocess.TimeoutExpired:
        said = {'hung': True}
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


def test_round7_py(report):
    """Verify locks freed in a forked child, a drop beside the loop, a refused build's end and a board's words read."""
    _check_forked_drives(report)
    _check_drop_lets_writer_go(report)
    _check_refused_builder(report)
    _check_bring_up_reads_writes(report)
