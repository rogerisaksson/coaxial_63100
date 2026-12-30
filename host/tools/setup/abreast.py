"""Setup's tasks side by side: each begun once what it takes of others is laid, all told as one report.

A task is a program that says its rows in setup's own lines (tools/setup/said.py); tools/setup/tasks.py names them all
and what each waits for. One loop reads every running program fairly in round-robin order (non-blocking selector on
POSIX, bounded per-lane queues on Windows): a line is whole whatever runs beside it, no bursty task starves a sibling's
lines, a program's own words stand under the row it lays, and `doing` is said of what is being laid and of nothing else.
A task that did not end whole stops those that take something of it, each told so, and no other.
"""
import collections
import os
import queue
import re
import selectors
import subprocess
import threading
import time
from typing import Any, NamedTuple

from tools import REPO
from tools.setup import ran, said

#: How long the programs' words are waited for before the tasks are looked at again, s.
POLL_S = 0.5
MINUTE_S = 60
#: Non-blocking pipe read chunk size on POSIX, bytes, and per-lane backpressure queue depth on Windows.
READ_BYTES, LANE_QUEUE = 4096, 1
#: A program's escapes, and a spinner's turn alone on its line: no words of it.
ESCAPE = re.compile(r'\x1b(?:\[[0-?]*[ -/]*[@-~]|\][^\x07\x1b]*(?:\x07|\x1b\\)|.)')
_TURN = re.compile(r'^[\s\-\\|/]*$')
_POSIX = os.name != 'nt'


class Task(NamedTuple):
    """A task: its name; those it takes something of, one not in the run passed over; what it must have to itself; the
    head and the rows it always lays, shown waiting till it begins."""
    name: str
    after: tuple[str, ...] = ()
    holds: tuple[str, ...] = ()
    shows: tuple[str, ...] = ()


def clock(seconds):
    """`seconds` as minutes and seconds."""
    return '%d:%02d' % divmod(int(seconds), MINUTE_S)


class _Lane:
    """A task that runs: its program, its line buffer, the head its rows stand under, the row its words are of, the
    rows it is laying - each with its detail and whether it was said missing alone, so laid till another is said -, the
    rows it always lays that it has not said yet, whether it held so far."""

    def __init__(self, task, argv, env, poller):
        self.task, self.began, self.whole = task, time.monotonic(), True
        self.head, self.at, self.laying, self.unsaid = '', None, {}, list(task.shows[1:])
        self.eof = False
        self._buf = bytearray()
        self._deque: collections.deque[str] = collections.deque()
        self._queue: queue.Queue[str | None] = queue.Queue(maxsize=LANE_QUEUE)
        self._woke: threading.Event | None = poller.woke
        if _POSIX:
            self.program = subprocess.Popen(
                argv, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                cwd=REPO, env=env, bufsize=0)
            assert self.program.stdout is not None
            self.fd: int | None = self.program.stdout.fileno()
            os.set_blocking(self.fd, False)
            poller.add(self)
        else:
            self.program = subprocess.Popen(
                argv, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                cwd=REPO, env=env, text=True, encoding='utf-8', errors='replace')
            self.fd = None
            threading.Thread(target=self._read, name='task-' + task.name, daemon=True).start()

    def _read(self):
        """Hand each line to the bounded per-lane queue on Windows, then None."""
        assert self.program.stdout is not None
        with self.program.stdout as words:
            for text in words:
                self._queue.put(text)
                if self._woke is not None:
                    self._woke.set()
        self._queue.put(None)
        if self._woke is not None:
            self._woke.set()

    def pump(self):
        """Read non-blocking bytes on POSIX and split complete UTF-8 lines into `_deque`."""
        if self.eof or self.fd is None:
            return
        try:
            chunk = os.read(self.fd, READ_BYTES)
        except BlockingIOError:
            return
        except OSError:
            chunk = b''
        if chunk:
            self._buf.extend(chunk)
            self._split_lines()
            return
        if self._buf:
            self._deque.append(self._buf.decode('utf-8', 'replace'))
            self._buf.clear()
        self.eof = True
        if self.program.stdout is not None:
            self.program.stdout.close()

    def _split_lines(self):
        """Move complete newline-terminated lines from `_buf` to `_deque`."""
        while (nl := self._buf.find(b'\n')) >= 0:
            raw = bytes(self._buf[:nl + 1])
            del self._buf[:nl + 1]
            self._deque.append(raw.decode('utf-8', 'replace'))

    def has_ready(self):
        """Whether this lane has a buffered line or pending EOF ready for the main loop."""
        return bool(self._deque) or self.eof if _POSIX else not self._queue.empty()

    def next_line(self) -> tuple[bool, str | None]:
        """Pop one buffered line as `(True, text)`, `(True, None)` on EOF, or `(False, None)` if idle."""
        if _POSIX and self._deque:
            return True, self._deque.popleft()
        if _POSIX:
            return (True, None) if self.eof else (False, None)
        try:
            return True, self._queue.get_nowait()
        except queue.Empty:
            return False, None

    def told(self, report, text):
        """One line of the program's told on `report`: a row under its own head, what it leaves, or words."""
        text = ESCAPE.sub('', text).rstrip()
        read = said.read(text)
        if read is None and _TURN.match(text):
            return
        if read is None:
            report.words(self.at or self.task.name, text.strip())
        elif read[0] == said.HEAD:
            self.head = read[1]
        elif read[0] in (said.LEFT, said.LATER):
            self.whole = self.whole and read[0] == said.LATER
            report.left(read[1], later=read[0] == said.LATER)
        elif read[0] == said.SAID:
            report.words(*read[1:])
        else:
            self._row(report, *read)

    def _row(self, report, state, name, detail):
        """A row in its state. One said missing is being laid from then on, till its end or another is said; one said ok
        that was waited for is done."""
        self._passed(report, [row for row, (_detail, alone) in self.laying.items() if alone and row != name])
        awaited = self.laying.pop(name, None) is not None or name in self.unsaid
        self.unsaid = [row for row in self.unsaid if row != name]
        if state == said.DOING or (state == said.MISSING and not detail.startswith(said.OPTIONAL)):
            self.laying[name], self.at = (detail, state == said.MISSING), name
            state = said.DOING
        elif state == said.OK and awaited:
            state = said.DONE
        self.whole = self.whole and state != said.FAILED
        report.head(self.head)
        report.row(state, name, detail)

    def _passed(self, report, rows):
        """The `rows` being laid passed with no word of their end: missing still."""
        for name in rows:
            report.head(self.head)
            report.row(said.MISSING, name, self.laying.pop(name)[0])

    def close(self):
        """The program and all it began ended, where it still runs."""
        ran.stopped(self.program)
        if _POSIX and self.program.stdout is not None:
            self.program.stdout.close()
        while not _POSIX and not self._queue.empty():
            try:
                self._queue.get_nowait()
            except queue.Empty:
                break

    def ended(self, report):
        """The program at its end, its exit code held against it: whether the task ended whole. A row it always lays and
        said nothing of was there."""
        code = self.program.wait()
        self._passed(report, list(self.laying))
        for name in self.unsaid if self.whole and not code else ():
            report.head(self.task.shows[0])
            report.row(said.DONE, name, 'there already')
        if code:
            report.head(self.head or self.task.name)
            report.row(said.FAILED, self.task.name, 'exit %d' % code)
            report.left('setup: %s ended with %d - read its output' % (self.task.name, code))
        return self.whole and code == 0


class _Poller:
    """Fair multiplexer across running lanes: non-blocking `selectors` on POSIX, `Event` on Windows."""

    def __init__(self):
        self._sel: Any = selectors.DefaultSelector() if _POSIX else None
        self.woke: threading.Event | None = None if _POSIX else threading.Event()

    def add(self, lane):
        if self._sel is not None and lane.fd is not None:
            self._sel.register(lane.fd, selectors.EVENT_READ, lane)

    def drop(self, lane):
        if self._sel is not None and lane.fd is not None:
            try:
                self._sel.unregister(lane.fd)
            except (KeyError, ValueError):
                pass

    def _pumped(self, lanes):
        """The lanes the system tells ready read, those at their end dropped."""
        timeout = 0.0 if any(lane.has_ready() for lane in lanes) else POLL_S
        for key, _mask in self._sel.select(timeout):
            key.data.pump()
            if key.data.eof:
                self.drop(key.data)
        return

    def poll(self, lanes):
        """Pump ready bytes on POSIX or wait for a Windows lane wakeup when no lane has a line ready."""
        if self._sel is not None:
            return self._pumped(lanes)
        if self.woke is not None and not any(lane.has_ready() for lane in lanes):
            self.woke.wait(POLL_S)
            self.woke.clear()

    def close(self):
        if self._sel is not None:
            self._sel.close()


def _ready(left, lanes, ended):
    """The first of `left` that may begin: what it comes after ended or not in the run, what it holds let go."""
    held = {thing for lane in lanes for thing in lane.task.holds}
    unmet = {task.name for task in left} | {lane.task.name for lane in lanes}
    return next((task for task in left if not unmet & set(task.after) and not held & set(task.holds)
                 and all(ended.get(name, True) for name in task.after)), None)


def _shown(report, task, state, detail):
    """The rows `task` always lays, in a state none of its own programs said."""
    for row in task.shows[1:]:
        report.head(task.shows[0])
        report.row(state, row, detail)


def _stopped(report, left, ended):
    """Those of `left` that take something of a task that did not end whole taken out of it, each told so, and those that
    take something of them."""
    while (found := next(((task, name) for task in left for name in task.after if ended.get(name) is False), None)):
        task, broke = found
        left.remove(task)
        ended[task.name] = False
        print('%s is not begun: %s did not end whole' % (task.name, broke), flush=True)
        _shown(report, task, said.MISSING, 'not begun: %s did not end whole' % broke)


def _told(took, wall):
    """How long the tasks took side by side and would have one by one, as a line."""
    return 'laid side by side in %s, %s one by one: %s' % (clock(wall), clock(sum(took.values())), ', '.join(
        '%s %s' % (name, clock(seconds)) for name, seconds in took.items()))


def _step_lanes(lanes, poller, report, ended, took):
    """Take at most one line (or EOF) per running lane in round-robin order."""
    for lane in list(lanes):
        got, text = lane.next_line()
        if not got:
            continue
        if text is not None:
            lane.told(report, text)
            continue
        poller.drop(lane)
        lanes.remove(lane)
        ended[lane.task.name], took[lane.task.name] = lane.ended(report), time.monotonic() - lane.began


def run(tasks, command, report, environment=lambda: None):
    """`tasks` run, the first of them that may begin first: {name: whether it ended whole}. `command`: a task's program
    by its name; `environment`: what a program begins with, asked anew for each, as one before may have laid a PATH."""
    began, left, lanes, ended, took = time.monotonic(), list(tasks), [], {}, {}
    poller = _Poller()
    names = {task.name for task in left}
    for task in left:
        waits = [name for name in task.after if name in names]
        _shown(report, task, said.WAITING, 'after ' + ', '.join(waits) if waits else 'among the first')
    try:
        while True:
            _stopped(report, left, ended)
            while (task := _ready(left, lanes, ended)) is not None:
                left.remove(task)
                lanes.append(_Lane(task, command(task.name), environment(), poller))
            if not lanes:
                break
            poller.poll(lanes)
            _step_lanes(lanes, poller, report, ended, took)
    finally:
        for lane in lanes:
            poller.drop(lane)
            lane.close()
        poller.close()
    print(_told(took, time.monotonic() - began), flush=True)
    return ended
