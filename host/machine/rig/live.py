"""A machine run live: chunks streamed in, played from a buffer, a failsafe on silence.

The machine never waits on whoever writes - a model on this computer or behind a network.

    live = Live(machine, timeout=1.0, horizon=2.0)   # failsafe: the machine's own
    live.start()                       # armed; the loop runs, holding, until stop()
    live.send('0.5 left_knee=30')      # a whole chunk: None, or why not in a line
    live.feed(tokens)                  # text as it is written: each line plays once finished
    live.wait()                        # blocks until low, tripped or failsafe: one line + now
    live.stop()                        # the failsafe, then disarmed

A chunk is checked whole on arrival (names, ranges, routines) and refused whole. Fed text
goes a line at a time; a line naming a label, a jump or a group waits for its block's blank
line. The buffer holds at most `horizon` seconds, the chunk playing included: past it the
writer is told to wait. Empty, the loop holds the last setpoints; `timeout` seconds of that
plays the failsafe, once a silence. A trip, a fault or a lost node plays the failsafe without
limits, then stops.

`status` alone says where the machine is. A flag beside it said the failsafe had been played, and
no chunk after it took that back: silent a second time, the machine held its last setpoints for
good, and stopped then its failsafe was passed by. What is queued, and a line half fed, are the
running machine's: they go as it ends, however it ends - left there by a trip, they moved the
machine as it was started again, nothing sent since. Started as it runs it is refused, and runs on.
"""
import collections
import contextlib
import re
import threading
import time

from machine.errors import MachineError
from machine.rig.alarms import Tripped
from machine.rig.sequencer import Sequencer

#: The longest `wait` sleeps between its looks at what is left to play, s: no event tells of time passing.
LOOK_S = 0.05
#: Where a machine has ended: nothing is taken, nothing is queued.
ENDED = ('tripped', 'fault', 'stopped')
#: What ties a line to others: it waits for its block's blank line.
_TIED = re.compile(r'\b(label|goto|then|else|group)=')


class Live:

    """One thread plays chunks on the machine's loop; `send`, `feed`, `wait` from another."""

    def __init__(self, machine, failsafe=None, timeout=1.0, horizon=2.0, clock=None):
        self.machine, self.timeout, self.horizon = machine, float(timeout), float(horizon)
        self._clock = clock or getattr(getattr(machine, 'loop', None), '_clock', time.perf_counter)
        self._failsafe = failsafe or getattr(machine, 'failsafe', None)
        self._chunks = collections.deque()
        self._lock = threading.RLock()
        self._cond = threading.Condition(self._lock)
        #: The thread that plays, the last begun: before any, one that never runs.
        self._thread = threading.Thread()
        self._stop, self._passed = threading.Event(), threading.Event()
        self._until, self._partial, self._block = 0.0, '', []
        self._idle, self._parsing = self._clock(), 0
        #: Where the machine stands, and why: told together, so that none reads one's status with another's why.
        self._stands = 'stopped', None
        self.errors, self.waits, self.played = [], [], 0
        self.events, self._heard, self._told = [], 0, 0
        if self._failsafe:
            self._parse(self._failsafe)      # a failsafe that would be refused is refused now

    @property
    def status(self):
        """Where the machine stands: running, failsafe, or one of ENDED."""
        return self._stands[0]

    @property
    def reason(self):
        """Why it stands there, None where nothing says."""
        return self._stands[1]

    def _parse(self, text):
        m = self.machine
        seq = Sequencer.parse(text, ranges=m.ranges, alarms=m.alarms, routines=m.routines)
        seq.checked(m.loop)
        return seq

    def buffered(self):
        """Seconds to play: what is queued, and what is left of the chunk playing."""
        with self._lock:
            return (sum(seq.seconds() for _, seq in self._chunks)
                    + max(0.0, self._until - self._clock()))

    def touch(self):
        """Reset the silence timer once the caller can send again."""
        with self._lock:
            self._idle = self._clock()

    def send(self, text):
        """Queue a chunk: None, or why not - in a line, for the writer to act on."""
        if self.status in ENDED:
            return self._ended()
        with self._lock:
            self._parsing += 1
        try:
            try:
                seq = self._parse(text)
            except (MachineError, ValueError) as exc:
                msg = str(exc).splitlines()[-1]
                with self._lock:
                    self.errors.append(msg)
                    if len(self.errors) > 256:
                        del self.errors[:-50]
                return 'refused: ' + msg
            with self._cond:
                if self.status in ENDED:            # it ended while the chunk was read
                    return self._ended()
                if self.buffered() + seq.seconds() > self.horizon:
                    return 'refused: %.2f s buffered, the horizon %.2f s - send when it drains' % (
                        self.buffered(), self.horizon)
                now = self._clock()
                self._chunks.append((now, seq))
                self._idle = now
                self._cond.notify_all()
            return None
        finally:
            with self._lock:
                self._parsing -= 1

    def _ended(self):
        status, reason = self._stands
        return 'refused: the machine is %s%s' % (status, ' - ' + reason if reason else '')

    def _dropped(self):
        """What was sent and not played, gone: the queue, the chunk playing, a line or a block half fed."""
        with self._cond:
            self._chunks.clear()
            self._until, self._partial, self._block = 0.0, '', []

    def feed(self, text):
        """Text as the model writes it: each finished line checked and queued at once, so
        motion starts on the first line, not the last. What was refused, a line each."""
        self._partial += text
        *lines, self._partial = self._partial.split('\n')
        return [said for line in lines for said in self._line(line)]

    def flush(self):
        """The end of an answer: its last line, and a block still open, sent."""
        tail, self._partial = self._partial, ''
        return self._line(tail) + (self._close() if self._block else [])

    def _line(self, line):
        if not line.strip():
            return self._close() if self._block else []
        body = line.split('#')[0].strip()
        if not body:
            return []
        if self._block or _TIED.search(body):
            self._block.append(body)
            return []
        said = self.send(body)
        return [said] if said else []

    def _close(self):
        text, self._block = '\n'.join(self._block), []
        said = self.send(text)
        return [said] if said else []

    def wait(self, low=0.5, timeout=5.0):
        """Until `low` seconds or less are left to play, an event (an alarm, a failsafe, a
        trip, a fault, a stop) or `timeout`: then one line - what happened, and what changed.
        Each event is told once, in the order it came, the rest kept for the next wait: told
        the last, a runner that stalled a row past its seconds woke the writer on the row's
        timeout, the H alarm before it never told."""
        deadline = self._clock() + timeout
        with self._cond:
            while True:
                if self._told < len(self.events):
                    what = self.events[self._told]
                    self._told += 1
                    break
                status, reason = self._stands
                if status in ENDED:
                    what = status + (': ' + reason if reason else '')
                    break
                if self.buffered() <= low:
                    what = 'low %.2f s' % self.buffered()
                    break
                if self._clock() >= deadline:
                    what = 'playing %.2f s' % self.buffered()
                    break
                self._cond.wait(LOOK_S)
        return '%s | %s' % (what, self.machine.status(changed=True))

    def _event(self, status, reason=None):
        with self._cond:
            self._stands = status, reason
            self.events.append(status + (': ' + reason if reason else ''))
            self._cond.notify_all()

    def _alarmed(self, *_):
        """The handler's new log lines, each an event in the order logged: `wait` wakes on
        an alarm. A play's watch, so a pass after its line: told at the chunk's end, an H
        alarm 0.2 s into a row woke the writer at 0.43 s."""
        log = self.machine.alarms.log
        with self._cond:
            new = log[self._heard:]
            if new:
                self.events += ['alarm ' + line for line in new]
                self._heard += len(new)  # not len(log): a stop logged meanwhile is next
                self._cond.notify_all()

    def start(self):
        """Arm, then play from the buffer, empty, on a thread of its own; refused as it plays already. An arming that raised
        is disarmed whole before it is raised again: the actuators armed before the fault were left on with no thread to
        play their failsafe."""
        if self._thread.is_alive():
            raise MachineError('the machine is %s already - stop() it first' % self.status)
        self._dropped()
        try:
            self.machine.arm()
        except BaseException:
            with contextlib.suppress(Exception):        # every actuator tried (`Machine.disarm`), the arming's raised
                self.machine.disarm()
            raise
        # No lease stated here yet: the nodes keep the board's 5 s default (`coaxial.devices.gates.LEASE_S`). The
        # loop's silence is timed on time.monotonic, which steps 15.6 ms on Windows before Python 3.13 - a coarser
        # clock than the board's millisecond; once the rig times its intervals by time.perf_counter, each node's
        # gates are leased to self.timeout (`GateControl.lease`).
        self._heard, self._told = self.machine.alarms.begin(), len(self.events)
        self._stands = 'running', None
        self._stop.clear()
        self._passed.clear()
        self._thread = threading.Thread(target=self._play, daemon=True)
        self._thread.start()
        self._passed.wait(1.0)              # one pass in: the bus holds a reading
        return self

    def _chunk_played(self, chunk, loop):
        """A chunk played out: how long it waited, its alarms watched, and the wait for the next begun."""
        sent, seq = chunk
        self.waits.append(self._clock() - sent)
        if len(self.waits) > 256:
            del self.waits[:-50]
        self._stands = 'running', None
        try:
            seq.play(loop, watch=self._alarmed)
        finally:
            self._alarmed()
        self.played += 1
        with self._cond:
            self._idle = self._clock()
            self._until = 0.0
            self._cond.notify_all()

    def _play(self):
        loop = self.machine.loop
        with self._lock:
            self._idle = self._clock()
        try:
            while not self._stop.is_set():
                with self._cond:
                    chunk = self._chunks.popleft() if self._chunks else None
                    if chunk is not None:
                        self._until = self._clock() + chunk[1].seconds()
                if chunk is not None:
                    self._chunk_played(chunk, loop)
                    continue
                loop.run(loop.pause, watch=self._limits)
                with self._lock:
                    silent = (not self._chunks and not self._parsing
                              and self._clock() - self._idle > self.timeout)
                if self.status != 'failsafe' and self._failsafe and silent:
                    self._event('failsafe', 'nothing sent for %.2f s' % self.timeout)
                    self._parse(self._failsafe).play(loop, watch=self._alarmed)
            if self.status != 'failsafe':
                self._safe(loop)
        except Tripped as trip:
            self._event('tripped', str(trip))
            self._safe(loop)
        except Exception as fault:          # a lost node, a link, a fault: the machine stops
            self._event('fault', '%s: %s' % (type(fault).__name__, fault))
            self._safe(loop)
        finally:
            try:
                self.machine.disarm()
            finally:
                if self.status not in ENDED:
                    self._event('stopped')
                self._dropped()

    def _limits(self, loop):
        """The alarm handler on a holding pass: its levels, its stop."""
        self._passed.set()
        try:
            self.machine.alarms.check(loop.bus)
        finally:
            self._alarmed()
        return False

    def _safe(self, loop):
        if self._failsafe:
            try:
                self._parse(self._failsafe).play(loop, watch=self._alarmed, trips=False)
            except Exception as exc:        # the failsafe itself failed: disarm is next
                self.errors.append('failsafe: %s' % exc)
            finally:
                self._alarmed()

    def stop(self):
        """Stop playing: whatever is queued is dropped; the failsafe; disarmed."""
        self._stop.set()
        self._dropped()
        if self._thread.is_alive():
            self._thread.join()
        return self.state()

    def state(self):
        waits, (status, reason) = self.waits[-50:], self._stands
        return {'status': status, 'reason': reason, 'buffered': self.buffered(),
                'queued': len(self._chunks), 'played': self.played,
                'wait_max': max(waits) if waits else None,
                'wait_mean': sum(waits) / len(waits) if waits else None,
                'errors': self.errors[-5:]}
