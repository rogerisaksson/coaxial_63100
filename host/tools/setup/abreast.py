"""Setup's tasks side by side: each begun once what it takes of others is laid, all told as one report.

A task is a program that says its rows in setup's own lines (tools/setup/said.py); tools/setup/tasks.py names them all
and what each waits for. A thread reads each program, one alone tells: a line is whole whatever runs beside it, a
program's own words stand under the row it lays, and `doing` is said of what is being laid and of nothing else. A task
that did not end whole stops those that take something of it, each told so, and no other.
"""
import queue
import re
import subprocess
import threading
import time
from typing import NamedTuple

from tools import REPO
from tools.setup import ran, said

#: How long the programs' words are waited for before the tasks are looked at again, s.
POLL_S = 0.5
MINUTE_S = 60
#: A program's escapes, and a spinner's turn alone on its line: no words of it.
ESCAPE = re.compile(r'\x1b(?:\[[0-?]*[ -/]*[@-~]|\][^\x07\x1b]*(?:\x07|\x1b\\)|.)')
_TURN = re.compile(r'^[\s\-\\|/]*$')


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
    """A task that runs: its program, the head its rows stand under, the row its words are of, the rows it is laying -
    each with its detail and whether it was said missing alone, so laid till another is said -, the rows it always lays
    that it has not said yet, whether it held so far."""

    def __init__(self, task, argv, env, heard):
        self.task, self.began, self.whole = task, time.monotonic(), True
        self.head, self.at, self.laying, self.unsaid = '', None, {}, list(task.shows[1:])
        self.program = subprocess.Popen(argv, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                        cwd=REPO, env=env, text=True, encoding='utf-8', errors='replace')
        threading.Thread(target=self._read, args=(heard,), name='task-' + task.name, daemon=True).start()

    def _read(self, heard):
        """Each line handed on, then None."""
        assert self.program.stdout is not None
        with self.program.stdout as words:
            for text in words:
                heard.put((self, text))
        heard.put((self, None))

    def told(self, report, text):
        """One line of the program's told on `report`: a row under its own head, what it leaves, or words."""
        text = ESCAPE.sub('', text).rstrip()
        read = said.read(text)
        if read is None:
            if not _TURN.match(text):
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


def run(tasks, command, report, environment=lambda: None):
    """`tasks` run, the first of them that may begin first: {name: whether it ended whole}. `command`: a task's program
    by its name; `environment`: what a program begins with, asked anew for each, as one before may have laid a PATH."""
    began, left, lanes, ended, took = time.monotonic(), list(tasks), [], {}, {}
    heard: queue.SimpleQueue = queue.SimpleQueue()
    names = {task.name for task in left}
    for task in left:
        waits = [name for name in task.after if name in names]
        _shown(report, task, said.WAITING, 'after ' + ', '.join(waits) if waits else 'among the first')
    try:
        while True:
            _stopped(report, left, ended)
            while (task := _ready(left, lanes, ended)) is not None:
                left.remove(task)
                lanes.append(_Lane(task, command(task.name), environment(), heard))
            if not lanes:
                break
            try:
                lane, text = heard.get(timeout=POLL_S)
            except queue.Empty:
                continue
            if text is not None:
                lane.told(report, text)
                continue
            lanes.remove(lane)
            ended[lane.task.name], took[lane.task.name] = lane.ended(report), time.monotonic() - lane.began
    finally:
        for lane in lanes:
            lane.close()
    print(_told(took, time.monotonic() - began), flush=True)
    return ended
