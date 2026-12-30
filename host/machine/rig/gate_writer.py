"""A scope's writer: the process its gates are written in, let go beside the robot's loop.

    writer = gate_writer.Writer(after)            # none runs yet; its pipe begins once the thread `after` has ended
    writer.write(job, told, gate)                 # a gate to write, its client told once it is
    writer.close()                                # let go: what is queued is written first
    gate_writer.writing()                         # the writers let go that write yet, each its thread
"""
import json
import os
import pickle
import queue
import subprocess
import sys
import threading
from contextlib import suppress
from typing import Any

#: The longest a writer let go is waited for, s - a cold Python on a machine with every core taken, git's word and its gates'
#: lines -, and one ended, or each of its threads.
WRITTEN_S, REAPED_S = 60.0, 1.0
#: What a gate its writer never wrote is told as, in place of 'gated'; the thread a writer is let go in, by its name.
LOST, LET_GO = 'lost', 'gate writer let go'


def piped(writer, jobs, after=None):
    """Each gate of `jobs` pickled into the writer's pipe, once `after` - the last writer's letting go, if any
    (`Writer.close`) - has ended: two writers never append to one file at once; the queue ended (`Writer.close`),
    the pipe closed."""
    try:
        if after is not None:
            after.join()
        for job in iter(jobs.get, None):
            try:
                pickle.dump(job, writer.stdin, protocol=pickle.HIGHEST_PROTOCOL)
                writer.stdin.flush()
            except OSError:
                break
    finally:
        try:
            writer.stdin.close()
        except OSError:
            pass


def writer_argv():
    """The writer's process's command line (`gated.writes`), its git's time told it: `commit.GIT_S`, in a relay's job what
    is left of its limit as this process reckons it (`job_limit.bounded`) - the writer's own, younger, would reckon
    more than is left."""
    from machine.process import commit
    from tools.dev.job_limit import bounded
    return [sys.executable, '-X', 'utf8', '-m', 'machine.rig.gate', '--writes', '--git-s', repr(bounded(commit.GIT_S))]


def _reaped(writer):
    """The writer's process ended where it has not of itself: asked first, killed where it does not go."""
    if writer.poll() is None:
        with suppress(OSError):
            writer.terminate()
    try:
        writer.wait(timeout=REAPED_S)
    except subprocess.TimeoutExpired:
        with suppress(OSError):
            writer.kill()
        with suppress(OSError, subprocess.TimeoutExpired):
            writer.wait(timeout=REAPED_S)


class _Run:

    """A writer as it runs (`python -m machine.rig.gate --writes`): its process, the queue of the gates to write, its two
    threads - one pickles each gate into its pipe, once `after` has ended, the other hears each written -, and what is told
    of each gate it has not told written, {its job: (the client's hearing, its notice)}."""

    def __init__(self, after):
        self.process: Any = subprocess.Popen(writer_argv(), stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                              cwd=os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
        self.jobs, self.pending = queue.Queue(), {}
        self.threads = (threading.Thread(target=piped, args=(self.process, self.jobs, after), daemon=True),
                        threading.Thread(target=heard, args=(self.process, self.pending), daemon=True))
        for thread in self.threads:
            thread.start()

    def close(self):
        """Let go: its queue ended - `piped` closes its pipe after the last gate -, and its process waited for as it writes
        them and ends of itself, WRITTEN_S at the most. Each gate it never told written is told LOST. Ended 4 s after it was
        let go, a recording's writer whose Python came up 6 s late on a loaded machine had not read a gate: the recording
        was gone, and nothing said so."""
        from tools.dev.job_limit import bounded
        self.jobs.put(None)
        with suppress(subprocess.TimeoutExpired):
            self.process.wait(timeout=bounded(WRITTEN_S))
        _reaped(self.process)
        for thread in self.threads:
            thread.join(timeout=REAPED_S)
        for pipe in (self.process.stdin, self.process.stdout):
            with suppress(OSError):
                pipe.close()
        for told_fn, notice in [self.pending.pop(job) for job in list(self.pending)]:
            told_fn(dict(notice, event=LOST))


class Writer:

    """What writes a scope's gates: a process of its own while there is any to write."""

    def __init__(self, after=None):
        #: The writer as it runs, None with none.
        self.run: _Run | None = None
        #: The last writer let go (`close`), another scope's `after` till then: a next writer's pipe begins once it has ended.
        self.closing: threading.Thread | None = after

    @property
    def pending(self):
        """What is told of each gate not told written yet."""
        return {} if self.run is None else self.run.pending

    def begun(self):
        """The writer as it runs, begun where none does; one that died is let go first."""
        if self.run is None or self.run.process.poll() is not None:
            self.close()
            self.run = _Run(self.closing)
        return self.run

    def write(self, job, told, gate):
        """`gate` - (its file, its metadata, what it took, its trailer) - to be written as `job`: `told`, (the client's
        hearing, its notice), once it is. Told to the writer that runs: laid pending before a dead one was begun anew, a
        gate went with it and was never told."""
        run = self.begun()
        run.pending[job] = told
        run.jobs.put((job,) + gate)

    def close(self):
        """The writer let go (`_Run.close`) in a thread of its own, `closing`: the gates queued to it written, its process
        and its threads ended - left open, every recording's Scope kept a process and two threads for the robot's session.
        Let go in the robot's loop, the robot stood 1.7 s at every recording's end. No daemon: a process that ends waits for
        what it has recorded."""
        run, self.run = self.run, None
        if run is None:
            return
        closing = threading.Thread(target=run.close, name=LET_GO, daemon=False)
        try:
            closing.start()
        except RuntimeError:  # no thread to be had (the interpreter ending): let go here
            run.close()
            return
        self.closing = closing

    def waited(self, within):
        """Whether the last writer let go has written what it was handed and ended, `within` s waited for it at the most."""
        if self.closing is not None:
            self.closing.join(timeout=within)
        return self.closing is None or not self.closing.is_alive()


def heard(writer, pending):
    """Each gate written, told to its client with the records it holds, from `pending` - its writer's own, so one let go
    tells its own beside the next's -; the writer's pipe closed."""
    try:
        for line in writer.stdout:
            job, n = json.loads(line)
            told_fn, notice = pending.pop(job, (None, None))
            if told_fn is not None:
                told_fn(dict(notice, records=n))
    finally:
        with suppress(OSError):
            writer.stdout.close()


def writing():
    """The writers let go that write yet, this process's scopes' all: each its thread (`Writer.close`)."""
    return [thread for thread in threading.enumerate() if thread.name == LET_GO]
