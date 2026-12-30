"""Round-6 checks of the process layer: worlds apart, telemetry clients, homing polls, the rcu link."""
import contextlib
import os
import queue
import socket
import struct
import sys
import tempfile
import threading
import time
import types

from tools.dev.job_limit import bounded

#: The most a check waits for a process it started to come up or to say a word, s: a spawn on a busy host. Each wait
#: here is by hand; in a relay's job what is left of its limit (`job_limit.bounded`), a child's passed down to it.
SPAWN_S = 20.0
#: The wait a hang is told by, s: what the fixed code ends at once, the unfixed never - a spawned world's end after its
#: last word is its interpreter's teardown, the longer the more loaded its host.
HANG_S = 2.0
#: An orphaned world's end is waited this long, s: a look at its parent each `apart.PARENT_TURNS` turns of STEP_S.
ORPHAN_S = 10.0
#: A stand-in world's pass and rest, s.
STEP_S = 0.001
#: Half a message as a POSIX pipe carries it: a header that promises WHOLE bytes, HALF of them behind it.
WHOLE, HALF = 64, 4
#: A log bigger than any pipe (Linux 64 KiB, Windows 8): its feeder waits mid-write on a reader.
SPILL = 1 << 22
#: A snapshot's line as a stalled client is fed it, bytes; the commands a flooding client asks; the law passes a
#: stalled client is served.
LINE, FLOOD, FRAMES = 1 << 16, 4096, 8
#: A build's stand-in, run as `python -c BUILD PIDFILE REST`: a helper begun that outlives the build and holds none
#: of its pipes, as cube-cmake leaves its cube, its pid written to PIDFILE, then the build's own end after REST s.
BUILD = ('import subprocess, sys, time\n'
         'helper = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(%d)"], stdin=subprocess.DEVNULL,'
         '                          stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)\n'
         'open(sys.argv[1], "w").write(str(helper.pid))\n'
         'time.sleep(float(sys.argv[2]))\n')
#: How long a stand-in's helper waits, s: past every check here; the long build's rest, s: the short build begins
#: and ends inside it.
HELPER_S, LONG_S = 120, 8.0


def _until(done, wait_s, look_s=0.02):
    """Whether `done()` came true within `wait_s`, looked at each `look_s`."""
    end = time.monotonic() + wait_s
    while not done():
        if time.monotonic() >= end:
            return False
        time.sleep(look_s)
    return True


def _gone(process):
    """Whether a psutil `process` has ended: gone, or a zombie none has reaped."""
    import psutil
    try:
        return not process.is_running() or process.status() == psutil.STATUS_ZOMBIE
    except psutil.Error:
        return True


def _end(queue_, name):
    """A multiprocessing queue's pipe end by its `name` ('_reader', '_writer'): the queue tells neither."""
    return getattr(queue_, name)


def _at_end(reader):
    """Whether a pipe's reading end sees the pipe's end, every writer gone."""
    try:
        return bool(reader.poll(0))
    except OSError:
        return True


def _half_said(commands, states, shown):
    """A world that ends mid-state: half a state on its pipe where a pipe holds a half (POSIX), then gone."""
    if os.name != 'nt':
        os.write(states._writer.fileno(), struct.pack('!i', WHOLE) + b'h' * HALF)
    os._exit(3)


def _logged(commands, states, shown, heard):
    """A world that logs more than its pipe holds, says so and ends of itself: none drains its log."""
    heard.put(b'.' * SPILL)
    states.put('ended')


class _Still:

    """A world that only counts its time: what a loop paces where nothing is simulated."""

    t, epoch = 0.0, 0

    def apply(self, command):
        pass

    def step(self):
        self.t += STEP_S
        return 0.0

    def said(self, ratio, headroom=1.0):
        return {'t': self.t}


def _stilled(commands, states, shown, own):
    """A still world paced apart: on its page's commands, or - `own` - on a queue none else writes."""
    from machine.process import apart
    apart.paced(_Still(), queue.Queue() if own else commands, states, say_s=1.0, rest_s=STEP_S)


def _keeper(said, half, spawn_s):
    """A process that keeps a still world apart, says the world's pid once that has said a state - half a command
    left on its pipe where `half` - and waits to be killed; `spawn_s` its SPAWN_S as its job bounds it."""
    from machine.process import apart
    world = apart.Apart(_stilled, not half)
    try:
        _until(lambda: world.latest() is not None, spawn_s)
        if half:
            os.write(_end(world._commands, '_writer').fileno(), struct.pack('!i', WHOLE) + b'h' * HALF)
        said.send(getattr(world._process, 'pid'))
        time.sleep(spawn_s)
    finally:
        world.close()


def _check_dead_world_read(report):
    """Q1: a world dead mid-state ends its pipe - its parent holds no writing end of it -, and `latest` returns."""
    from machine.process import apart
    world, told = apart.Apart(_half_said), {}

    def read():
        try:
            told['state'] = world.latest()
        except Exception as error:
            told['error'] = error
    try:
        ended = _until(lambda: not world.alive(), bounded(SPAWN_S))
        reader = threading.Thread(target=read, daemon=True)
        reader.start()
        wait_s = bounded(HANG_S)
        reader.join(wait_s)
        hung = reader.is_alive()
        if hung:  # the read that waits for the rest of the state is given it, and ends
            os.write(_end(world._states, '_writer').fileno(), b'h' * (WHOLE - HALF))
            reader.join(bounded(HANG_S))
        closed = _until(lambda: _at_end(_end(world._states, '_reader')), bounded(HANG_S))
    finally:
        world.close(wait=0.2)
    report.check('a world dead mid-state ends its pipe: latest returns the last state, waiting for no rest',
                 ended and not hung and closed and 'error' not in told,
                 'world ended %s, latest hung %s (waited for %.0f s at the most), pipe at its end %s, raised %r'
                 % (ended, hung, wait_s, closed, told.get('error')))


def _check_log_undrained(report):
    """Q2: a world that ends of itself with a log none drains is gone, not held at its exit by the log's feeder."""
    from machine.process import apart
    heard = apart.CONTEXT.Queue()
    world = apart.Apart(_logged, heard, kept=(heard,))
    try:
        said = _until(lambda: world.latest() == 'ended' or not world.alive(), bounded(SPAWN_S))
        began = time.monotonic()
        gone = _until(lambda: not world.alive(), bounded(HANG_S))
        took = time.monotonic() - began
    finally:
        world.close(wait=0.5)
    report.check('a world ended of itself is gone though none drains its log: no feeder joined at its exit',
                 said and gone, 'ended %s, alive %.1f s after' % (said, took) if not gone else 'gone %.2f s after' % took)


def _orphaned(half):
    """(whether a still world apart came up, the s it took to end once its parent was killed - None, it did not -, the
    s its end was waited for)."""
    import psutil
    from machine.process import apart
    here, there = apart.CONTEXT.Pipe(duplex=False)
    keeper = apart.CONTEXT.Process(target=_keeper, args=(there, half, bounded(SPAWN_S)))
    keeper.start()
    there.close()
    orphan, took, wait_s = None, None, 0.0
    try:
        with contextlib.suppress(EOFError, OSError, psutil.Error):
            orphan = psutil.Process(here.recv()) if here.poll(bounded(2 * SPAWN_S)) else None
        keeper.kill()
        keeper.join(bounded(HANG_S))
        began, wait_s = time.monotonic(), bounded(ORPHAN_S)
        if orphan is not None and _until(lambda: _gone(orphan), wait_s):
            took = time.monotonic() - began
    finally:
        here.close()
        if keeper.is_alive():
            keeper.kill()
        keeper.join(bounded(HANG_S))
        if orphan is not None and not _gone(orphan):
            with contextlib.suppress(psutil.Error):
                orphan.kill()
    return orphan is not None, took, wait_s


def _check_orphans_end(report):
    """Q3: a paced world whose parent is killed ends - at its look at the parent, and at its commands' pipe's end."""
    up, took, wait_s = _orphaned(False)
    report.check("a paced world whose parent is killed ends at its next look at the parent's life",
                 up and took is not None, 'came up %s, %s' % (up, 'still paced %.0f s after' % wait_s if took is None
                                                              else 'ended %.2f s after' % took))
    name = "a paced world left half a command by a killed parent ends at the pipe's end"
    if os.name == 'nt':
        return report.skip(name, 'POSIX only')
    up, took, wait_s = _orphaned(True)
    report.check(name, up and took is not None, 'came up %s, %s' % (up, 'still reading %.0f s after' % wait_s
                                                                    if took is None else 'ended %.2f s after' % took))


class _Asking(dict):

    """A client whose every command handled asks another, FLOOD at the most: a flood as fast as the loop drains."""

    def __init__(self, commands):
        super().__init__(gate=None, end=False)
        self.commands, self.handled = commands, 0

    def __setitem__(self, key, value):
        super().__setitem__(key, value)
        self.handled += 1
        if self.handled < FLOOD:
            with contextlib.suppress(queue.Full):
                self.commands.put_nowait((self, None))


class _Counted:

    """A snapshot that counts how often it is laid whole."""

    laid = 0

    def whole(self):
        self.laid += 1
        return {'t': 0.0}


def _flooded(report, introspect, server, hook, s):
    """A pass takes a bounded share of a flood of commands; one asked of a full queue waits for room, not lost."""
    asking = _Asking(server.commands)
    server.commands.put_nowait((asking, None))
    hook(s)
    bound = server.commands.maxsize
    while not server.commands.empty():
        server.commands.get_nowait()
    report.check("a pass takes no more of a flood of commands than the loop's queue holds",
                 0 < bound and asking.handled <= bound,
                 'a pass took %d of %d asked, the queue holds %s' % (asking.handled, FLOOD, bound or 'any number'))
    queued, late, filler = getattr(introspect, '_queued', None), {'line': introspect.Line()}, {'line': introspect.Line()}
    asker = threading.Thread(target=queued or time.sleep, args=(server, late, {'y': 2}) if queued else (0.0,),
                             daemon=True)
    while bound and not server.commands.full():
        server.commands.put_nowait((filler, None))
    asker.start()
    asker.join(3 * introspect.CLIENT_POLL_S)
    waited = asker.is_alive()
    # room for one, and its asker waited for, not the queue: a look between its command laid and its thread's end saw one
    # alive and nothing there, and waited on that empty queue for all that was left of the job
    taken = [server.commands.get_nowait()] if bound else []
    asker.join(bounded(HANG_S))
    late['line'].stands(introspect.ENDED)
    taken += [server.commands.get_nowait() for _ in range(server.commands.qsize())]
    own = sum(1 for who, _what in taken if who is late)
    report.check("a command asked while the loop's queue is full waits for room, and is not lost",
                 waited and not asker.is_alive() and own == 1,
                 'waited on a full queue %s, then %d of %d taken were its own' % (waited, own, len(taken)))


def _stalled(report, introspect, server):
    """A client idle, then taking none of its frames, then reading again: kept throughout, laid none meanwhile."""
    sock = socket.create_connection(('127.0.0.1', server.server_address[1]), timeout=bounded(2 * HANG_S))
    got, tail, snap, big = bytearray(), b'{"t": 0.0}\n', _Counted(), b'.' * LINE

    def taking():
        with contextlib.suppress(OSError):
            while got[-len(tail):] != tail:
                chunk = sock.recv(SPILL)
                if not chunk:
                    break
                got.extend(chunk)
    try:
        up = _until(lambda: len(server.clients) == 1, bounded(HANG_S))
        c = server.clients[0] if up else {'q': queue.Queue(), 'line': introspect.Line(introspect.ENDED)}
        line, asked = b'', (None, None)
        time.sleep(3 * introspect.CLIENT_POLL_S)
        introspect.put(c['q'], b'{"k": 1}')
        sock.sendall(b'{"x": 1}\n')
        with contextlib.suppress(OSError):
            line = sock.recv(WHOLE)
        with contextlib.suppress(queue.Empty):
            asked = server.commands.get(timeout=bounded(HANG_S))
        idle = up and line == b'{"k": 1}\n' and asked[0] is c and asked[1] == {'x': 1} and c['line'].at != introspect.ENDED

        def fed():
            for _ in range(introspect.QUEUED):
                introspect.put(c['q'], big)
            return c['line'].at == introspect.STALLED
        marked = up and _until(fed, bounded(2 * HANG_S))
        for _ in range(FRAMES):
            introspect.served(server, None, snap)
        quiet, kept = snap.laid, c in server.clients
        reader = threading.Thread(target=taking, daemon=True)
        reader.start()
        caught = _until(lambda: c['line'].at != introspect.STALLED and c['q'].empty(), bounded(2 * HANG_S))
        introspect.served(server, None, snap)
        reader.join(bounded(2 * HANG_S))
        whole = got[-len(tail):] == tail and set(bytes(got).split(b'\n')) <= {big, tail[:-1], b''}
        report.check('a client that takes none of its frames is kept and laid none; reading again, it has them whole',
                     idle and marked and quiet == 0 and kept and caught and snap.laid == 1 and whole,
                     'idle, kept and heard %s; taking none: stalled %s, laid %d of %d, kept %s; reading again: caught '
                     'up %s, laid %d, its lines whole %s' % (idle, marked, quiet, FRAMES, kept, caught,
                                                             snap.laid - quiet, whole))
    finally:
        sock.close()


def _check_telemetry_bounds(report):
    """Q4: the loop's commands bounded a pass and in all; a client that takes no frames costs the loop none."""
    from machine.process import introspect
    s = {'each': [], 'g': {'t': 0.0}}
    server = introspect.attach(s, 0)
    try:
        _flooded(report, introspect, server, s['each'][0], s)
        _stalled(report, introspect, server)
    finally:
        server.shutdown()
        server.server_close()


def _check_homing_retry(report):
    """Q6: a board whose homing poll goes unanswered is polled again and homed; silent throughout, refused by name."""
    import numpy as np
    from machine.rig import rtu
    from tools.cores import native_body, sil_master
    rows = [(0, 1, 0, 'hip', False), (0, 2, 1, 'knee', True), (1, 1, 2, 'elbow', True)]
    world = types.SimpleNamespace(data=types.SimpleNamespace(qpos=np.array([1.0, 2.0, 3.0])), qadr=np.arange(3),
                                  gains=np.zeros((3, 2)))

    def homed(silent):
        """(the zero each board was last told, None its first alone; the rounds asked; the refusal, if any) of a
        bring-up of stand-in boards, board k's first `silent[k]` homing polls unanswered."""
        body = native_body.NativeBody.__new__(native_body.NativeBody)
        body.rows, body.limbs, body.pair_by, body.ratio, body.kt_j = rows, [[0, 1], [2]], {}, [10.0] * 3, [1.0] * 3
        body.imu_k = None                                 # no board of these reads the robot's attitude
        asked, polls, refused = [], {}, None

        def rounds(frames, step_s=1e-3):
            asked.append(frames)
            said = {}
            for b, frame in ((b, frame) for b, out in frames.items() for frame in out):
                k = next(k for k, row in enumerate(rows) if row[:2] == (b, frame[0]))
                if frame[1] != rtu.READ:          # a write answered as a board answers it: FC06 echoed, FC16 its head
                    echo = frame if frame[1] == rtu.WRITE_ONE else rtu.framed(frame[:sil_master.WRITE_ECHO_B])
                    said[k] = said.get(k, b'') + echo
                    continue
                polls[k] = polls.get(k, 0) + 1
                if polls[k] > silent.get(k, 0):
                    said[k] = said.get(k, b'') + rtu.framed(
                        struct.pack('>BBB', frame[0], rtu.READ, 2 * sil_master.STATE_WORDS)
                        + struct.pack(sil_master.STATE_FORMAT, 250000 * (k + 1),
                                      *[0] * (len(sil_master.STATE_FORMAT) - 2)))
            return said
        body._rounds = rounds
        try:
            body._brought_up(world)
        except RuntimeError as error:
            refused = str(error)
        told = [[f for frames in asked for f in frames.get(b, ()) if f[0] == unit and f[1] == rtu.WRITE]
                for b, unit, *_rest in rows]
        return [struct.unpack('>i', t[-1][19:23])[0] * 1e-6 if len(t) > 1 else None for t in told], len(asked), refused

    want = [0.75, 1.5, 2.25]
    near = lambda zeros: all(z is not None and abs(z - w) < 1e-6 for z, w in zip(zeros, want))
    whole, lost, mute = homed({}), homed({1: 1}), homed({2: 99})
    report.check('a board whose homing poll goes unanswered is polled again and homed; silent throughout, refused',
                 near(whole[0]) and whole[1:] == (6, None) and near(lost[0]) and lost[2] is None
                 and mute[2] is not None and 'elbow' in mute[2],
                 'all answering: %d rounds; a poll lost: zeros %s in %d rounds; a board silent: %s'
                 % (whole[1], lost[0], lost[1], mute[2] or 'brought up unhomed, no word'))


def _check_rcu_publish(report):
    """Q7: the tuner's table goes into the block by the core's one call, its sequence stored last, a release."""
    import numpy as np
    from machine.process import rcu
    from tools.cores import build as c_build
    name = "the tuner's table is published by the core's one call, its sequence stored last"
    if c_build.find_cc() is None:
        return report.skip(name, 'no C compiler here')
    link = rcu.Link.made((), cols=2, capacity=4)
    try:
        one = np.arange(6.0).reshape(3, 2).T
        called = hasattr(rcu.rcu_core(), 'wbh_rcu_published')
        first, held = link.published(one), link.published(one + 1.0)
        got, words = link.taken(), [link.word(w) for w in ('seq', 'bank', 'rows')]
        second = link.published(one + 1.0)
        again = link.taken()
    finally:
        link.closed()
    told = (first and not held and got is not None and got[0] == 1 and np.array_equal(got[1], one)
            and words == [1, 1, 3] and second and again is not None and again[0] == 2
            and np.array_equal(again[1], one + 1.0))
    report.check(name, called and told, "the core's call %s; a table told, held till taken, then the next: %s"
                 % ('there' if called else 'absent: numpy stores, no release', told))


def _helper(path):
    """The psutil process whose pid a stand-in build wrote to `path`, or None before it is written."""
    import psutil
    try:
        with open(path, encoding='ascii') as handle:
            return psutil.Process(int(handle.read()))
    except (OSError, ValueError, psutil.Error):
        return None


def _check_builds_apart(report):
    """Two builds side by side, each in its own job (tools.dev.jobs, ran.heard's `own`): the one that ends first
    ends the helper it began and leaves the other's running, and the other ends its own at its end. A reap by name
    and time ended the other's: the baselines' build that linked and answered 1."""
    from tools.setup import ran
    with tempfile.TemporaryDirectory() as folder:
        paths = {name: os.path.join(folder, name) for name in ('long', 'short')}
        said = {}

        def build(name, rest):
            said[name] = ran.heard([sys.executable, '-c', BUILD % HELPER_S, paths[name], str(rest)], False,
                                   HELPER_S, own=True)

        long = threading.Thread(target=build, args=('long', LONG_S), daemon=True)
        long.start()
        up = _until(lambda: _helper(paths['long']) is not None, SPAWN_S)
        build('short', 0.0)
        mine, other = _helper(paths['short']), _helper(paths['long'])
        first = (mine is None or _until(lambda: _gone(mine), HANG_S), other is not None and not _gone(other))
        long.join(LONG_S + SPAWN_S)
        report.check('two builds side by side: the first to end ends the helper it began, the other\'s left running',
                     up and first == (True, True) and said.get('short', (1,))[0] == 0, (up, first, said.get('short')))
        report.check('and the other ends its own at its end',
                     other is not None and _until(lambda: _gone(other), HANG_S) and said.get('long', (1,))[0] == 0,
                     said.get('long'))


def test_round6_procs(report):
    """Round 6, the process layer: each check fails on the code before its fix, a hang told by its own bounded wait."""
    _check_homing_retry(report)
    _check_telemetry_bounds(report)
    _check_dead_world_read(report)
    _check_log_undrained(report)
    _check_orphans_end(report)
    _check_rcu_publish(report)
    _check_builds_apart(report)
