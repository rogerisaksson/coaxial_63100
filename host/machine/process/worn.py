"""The robot's wear windows beside its loop: each read and filtered, its load laid LAND passes on.

A window's parts stood the robot's loop's thread 3 to 13 ms each, twenty a window (`wear.wearing`). Here
(`Here`, a run's) they run one a pass as they did; apart (`Apart`, the robot's page's worker's) a process of
its own reads the window off a ring both map, told only where it lies - the robot's loop's share a row a pass.
Either way `wear`'s own arithmetic on the same rows, and the robot's load laid (`wear.landed`) LAND passes
after its window shut, not when its last part ran: the same pass here and apart, so the same bits.

    worn = Here(dt) | Apart(dt).start()     # beside the robot's loop, the process spawned warm
    worn.laid(w)                            # its wear as laid on its body (`wear_movers.laid`), its window empty
    if worn.put(y, tau): worn.shut(at)      # a pass's edge array and drives' torques; a window whole at `at`
    told = worn.due(at, g)                  # a part a pass; at its landing the robot's load laid: `wear_told.told`, else None
"""
import copy
import os
import queue
import sys
from contextlib import suppress
from typing import Any

from machine.body.figure import JOINTS
from machine.identify import sysid, wear, wear_movers, wear_told
from machine.process import aside
from machine.senses import edge
from machine.errors import MachineError

#: Passes from a window shut to its load laid on the robot: its twenty-odd parts here, or its 0.12 s read
#: apart, done well within it flat out or paced.
LAND = 500
#: A ring's row: the robot's edge array, then its drives' torques.
WIDTH = edge.SENSED + len(JOINTS)
ASIDE_CLOSE_S = 0.2
#: What a read moves of a wear (`wear.step`, `wear.boxed`, `wear.torso_loading`): put back after a rehearsal.
MOVED = ('z', 'P', 'hours', 'residual', 'read', 'zero', 'boxes', 'box_n', 'torso')


def _steps(dt):
    """A window's passes at `dt`, its rows one more: the next window's first is its last."""
    return int(round(wear_movers.WINDOW_S / dt))


class Ring:

    """A window's rows on a ring two windows long - a window apart is read long before its first row comes
    round again -, a pass's edge array and drives' torques a row; in shared memory where `shared` or named
    (`name`, mapped), its own else."""

    def _shared(self, name, np):
        """The rows in memory another process may map: made here, or the one `name` names."""
        from multiprocessing import resource_tracker, shared_memory
        kept = {'track': False} if name is not None and sys.version_info >= (3, 13) else {}
        self.block = shared_memory.SharedMemory(name=name, create=name is None, size=self.cap * WIDTH * 8, **kept)
        self.unnamed = [self.block] if name is None else []
        try:
            if name is not None and sys.version_info < (3, 13) and os.name != 'nt':
                resource_tracker.unregister(self.block._name, 'shared_memory')   # else its process's tracker unlinks it
            self.name = self.block.name
            self.rows = np.ndarray((self.cap, WIDTH), dtype=np.float64, buffer=self.block.buf)
        except BaseException:
            self.close()
            raise

    def __init__(self, steps, shared=False, name=None):
        import numpy as np
        self.steps, self.cap, self.block, self.name = steps, 2 * (steps + 1), None, None
        #: The block whose name is this ring's to let go: made here, and not let go yet (`mapped`).
        self.unnamed = []
        if shared or name is not None:
            self._shared(name, np)
        else:
            self.rows = np.zeros((self.cap, WIDTH))
        try:
            from tools.cores import quick
            self._put = quick.row_putter()
        except BaseException:
            self.close()
            raise
        self.start, self.n = 0, 0

    def put(self, y, tau):
        """A pass's row onto the window at hand: whether it is whole (its steps and one more)."""
        idx = (self.start + self.n) % self.cap
        if self._put is None or not self._put(self.rows, idx, y, tau, edge.SENSED, WIDTH - edge.SENSED):
            row = self.rows[idx]
            row[:edge.SENSED], row[edge.SENSED:] = y, tau
        self.n += 1
        return self.n > self.steps

    def window(self, start=None, n=0):
        """(the robot's edge arrays, its drives' torques but the last) of the window at `start`, `n`
        rows - the one at hand where not given -, laid contiguous in their own copies."""
        import numpy as np
        start, n = (self.start, self.n) if start is None else (start, n)
        if n <= 0:
            return np.zeros((0, edge.SENSED)), np.zeros((0, WIDTH - edge.SENSED))
        start %= self.cap
        end = start + n
        if end <= self.cap:
            rows = self.rows[start:end]
            return np.ascontiguousarray(rows[:, :edge.SENSED]), np.ascontiguousarray(rows[:-1, edge.SENSED:])
        first = self.cap - start
        rows = np.vstack((self.rows[start:], self.rows[:n - first]))
        return np.ascontiguousarray(rows[:, :edge.SENSED]), np.ascontiguousarray(rows[:-1, edge.SENSED:])

    def next(self):
        """The next window begun at this one's last row, as the robot's worker's lists began it."""
        self.start, self.n = (self.start + self.n - 1) % self.cap, 1

    def mapped(self):
        """The block's name let go where it was made here, once every process that maps it does: its memory stays
        while mapped, and a process ended after - the robot's, cut in its closing - leaves no name behind for its
        tracker to remove and tell of ("leaked shared_memory objects")."""
        while self.unnamed:
            with suppress(OSError):
                self.unnamed.pop().unlink()

    def close(self):
        """The ring's block let go, unlinked where it was made here."""
        block = self.block
        if block is None:
            return
        self.block = None
        if hasattr(self, 'rows'):
            del self.rows
        try:
            block.close()
        finally:
            self.mapped()


def _read(w, ys, taus, dt):
    """A window's parts as `wear.wearing` ran them, but the laying of its load: rows, filter, boxes; its
    return the load's corrections (`wear.deltas`)."""
    got = yield from wear.windowing(w, ys, taus, dt)
    wear.step(w, got)
    yield
    wear.boxed(w, ys, taus, dt)
    yield
    return wear.deltas(w)


def _rehearsed(w, ys, taus, dt):
    """A window read and nothing of it kept: a process's first read is its slowest, 264 to 268 ms against 180 to 212
    for those after it, its kernels' and arrays' first use in it."""
    was = {k: copy.deepcopy(w[k]) for k in MOVED}
    try:
        sysid.done(_read(w, ys, taus, dt))
    finally:
        w.update(was)


class Window:

    """A window in flight, landing at pass `due_at`: its rows read apart (`rows`: their start and their count), or here in
    `parts`, one a pass, `got` what they came to once all are run."""

    def __init__(self, due_at, rows=None, parts=None, got=None):
        self.due_at, self.rows, self.got = due_at, rows, got
        self.parts: Any = parts

    def run(self, whole):
        """A part of it run here, all that are left where `whole`: what they came to, None while any is left."""
        while self.got is None:
            try:
                next(self.parts)
            except StopIteration as end:
                self.got = end.value
            if not whole:
                break
        return self.got


class Here:

    """The robot's wear's windows in its loop's process: a window's parts one a pass, its load laid at
    its landing."""

    apart = False

    def __init__(self, dt, ring=None):
        self.dt, self.ring = dt, ring or Ring(_steps(dt))
        self.w, self.window = None, None

    @property
    def due_at(self):
        """The pass the window in flight lands at, None with none."""
        return None if self.window is None else self.window.due_at

    def laid(self, w):
        """The robot's wear as laid on its body (`wear_movers.laid`) at an epoch: its window empty, none in
        flight."""
        self.w, self.window = w, None
        self.ring.n = 0

    def put(self, y, tau):
        """A pass's edge array and drives' torques onto the window: whether it is whole."""
        return self.ring.put(y, tau)

    def emptied(self):
        """The window begun anew - the robot fell, a scene was laid -; one in flight lands as it would."""
        self.ring.n = 0

    def shut(self, at):
        """The window shut at pass `at`: its parts begun, its load due LAND passes on."""
        ys, taus = self.ring.window()
        self.window = Window(at + LAND, parts=_read(self.w, ys, taus, self.dt))
        self.ring.next()

    def due(self, at, g):
        """At pass `at` a part of the window in flight; at its landing - any part left run first - its load
        laid on the robot (`wear.landed`, `g`): its wear told, else None."""
        if self.window is None:
            return None
        lands = at >= self.window.due_at
        moved = self.window.run(whole=lands)
        return self._landed(moved, g) if lands else None

    def _landed(self, moved, g):
        wear.landed(self.w, moved, g)
        self.window = None
        return wear_told.told(self.w)

    def close(self, wait=1.0):
        self.ring.close()

    def ready(self):
        """The wear reader warm before the robot's first pass (`Apart.ready`)."""
        return None


#: The ask its process rehearses by (`main`): rows read, nothing kept.
REHEARSE = 'rehearse'


class _Beside:

    """The process the robot's wear's windows are read on (`main`): its asks, the answers it owes, its end."""

    def __init__(self):
        self.aside, self.answers = aside.Aside('machine.process.worn', 'its wear'), queue.Queue()
        #: What it was asked and has not answered, in the order it will; the kinds it was ever asked.
        self.owed, self.asked = [], set()
        #: Whether it has ended: the robot's windows are read here from then on.
        self.over = False

    def start(self):
        """The process spawned, where it is not yet, its answers heard as they come."""
        if self.aside.process is None and not self.over:
            self.aside.start().heard(self.answers)

    def ask(self, *ask):
        """`ask` sent it, by its first word an answer owed."""
        self.start()
        self.aside.send(ask)
        self.owed.append(ask[0])
        self.asked.add(ask[0])

    def answer(self):
        """The next answer, waited for: None once the process has ended."""
        got = self.answers.get()
        del self.owed[:got is not None]
        return got

    def end(self, wait):
        """Let go, `wait` s to end by itself: it owes nothing any more."""
        self.over = True
        self.owed.clear()
        self.aside.close(wait)


class Apart(Here):

    """The robot's wear's windows on a process of their own (`main`), spawned warm at `start`: a window told
    where it lies on the ring both map, read and filtered there, its load laid here at its landing. The robot's
    wear's filter is its process's; a lay refused there - a body not the robot's own - or its end said once, the
    robot's windows are read here again (`Here`), on its wear as laid here."""

    apart = True
    #: Paced to the wall (`worker.run`'s `realtime`): a read not in at its landing is laid the pass it comes and the
    #: loop never waits on it. Flat out the loop waits, the same pass every run - the same bits.
    paced = False

    def __init__(self, dt):
        ring = Ring(_steps(dt), shared=True)
        try:
            super().__init__(dt, ring)
            self.beside = _Beside()
        except BaseException:
            ring.close()
            raise

    @property
    def flight(self):
        """The rows its process reads - their start, their count -, None with none in flight there."""
        return None if self.window is None else self.window.rows

    def start(self):
        """The process spawned, its answers heard as they come; itself."""
        self.beside.start()
        return self

    def laid(self, w):
        flew = self.flight is not None
        super().laid(w)
        if flew:
            self._heard(block=True)
        if not self.beside.over:
            self._ask('laid', self.ring.name, self.ring.steps, self.dt, w['nominal'])

    def ready(self):
        """Wait until the wear process has laid its body and warmed its kernels."""
        self._heard(block=True)

    def put(self, y, tau):
        whole = super().put(y, tau)
        if self.ring.n == LAND and not self.beside.over and REHEARSE not in self.beside.asked:
            # its process reads the first window's rows so far and keeps nothing: its first read is not a landing's
            self._ask(REHEARSE, self.ring.start, self.ring.n)
        return whole

    def emptied(self):
        """The window begun anew past the rows of the one in flight: none of them is written while it flies, read
        there late or here at its process's end."""
        if self.flight is not None:
            self.ring.start = sum(self.flight) % self.ring.cap
        super().emptied()

    def shut(self, at):
        if self.flight is not None:
            # paced, its process a window behind: the one in flight lands as it comes, this one goes unread
            return self.emptied()
        self._heard(block=False)
        if self.beside.over:
            return super().shut(at)
        rows = self.ring.start, self.ring.n
        self.window = Window(at + LAND, rows=rows)
        self._ask('read', *rows)
        self.ring.next()
        return None

    def _read_here(self, at, g, ys, taus):
        """The window that was in flight as its process went: paced, a part a pass from now, laid LAND on; else at once."""
        parts = _read(self.w, ys, taus, self.dt)
        if not self.paced:
            return self._landed(sysid.done(parts), g)
        self.window = Window(at + LAND, parts=parts)
        return None

    def due(self, at, g):
        window = self.window
        if window is None or window.rows is None:
            return super().due(at, g)
        if at < window.due_at:
            return None
        got, (start, n) = self._heard(block=not self.paced), window.rows
        if got is None and self.paced and self.beside.owed:
            return None
        self.window = None
        if got is None:
            return self._read_here(at, g, *self.ring.window(start, n))
        moved, told = got
        wear.landed(self.w, moved, g)
        return told

    def _ask(self, *ask):
        try:
            self.beside.ask(*ask)
        except (MachineError, OSError) as e:
            self._ended(e)

    def _heard(self, block):
        """The process's answers taken as they come - a lay said, refused, a read, its end -; blocking, up to the read in
        flight's: its (moved, told), None where it was not read there."""
        got = None
        while self.beside.owed and (block or not self.beside.answers.empty()):
            answer = self.beside.answer()
            if answer is None:
                self._ended('the process ended')
                return None
            self.ring.mapped()                  # its first answer is its first lay's: the ring mapped there
            if isinstance(answer, str):
                self._ended(answer)
            elif answer is not True:
                got = answer or None
        return got

    def _ended(self, why):
        """The robot's windows read here from now on: said once, its process let go."""
        if not self.beside.over:
            print('the robot\'s wear apart ended, its windows read here: %s' % why, file=sys.stderr)
            self.beside.end(ASIDE_CLOSE_S)

    def close(self, wait=1.0):
        try:
            if not self.beside.over:
                self.beside.end(wait)
        finally:
            super().close(wait)


def _ring_named(kept, steps, name):
    """The ring of this name taken up, the one before let go."""
    old = kept.pop('ring', None)
    if old is not None:
        old.close()
    kept['ring'], kept['name'] = Ring(steps, name=name), name


def _laid_for(ask, kept):
    """The wear laid on the body asked about, its cores met once: True, or why not."""
    _kind, name, steps, dt, nominal = ask
    if kept.get('name') != name:
        _ring_named(kept, steps, name)
    from machine.stack import wbc
    w = wear_movers.laid(wbc.Body())
    same = w['nominal'].shape == nominal.shape and w['nominal'].tobytes() == nominal.tobytes()
    if same:
        import numpy as np
        from machine.identify import regressor
        from tools.cores import identify as c_id
        c_id.ensure()
        lay, m = w['lay'], w['body'].m
        nb, nh, nd = len(lay['bodies']), len(lay['hinge']), len(lay['driven'])
        z = np.zeros
        frames = (z((1, nb, 3)), z((1, nb, 3, 3)), z((1, nh, 3)), z((1, nh, 3)))
        regressor.in_c(lay, w['body'], z((1, m.nq)), z((1, m.nv)), z((1, m.nv)), z((1, 3)), z((1, nd)), frames=frames)
        regressor.in_c(lay, w['body'], z((1, m.nq)), z((1, m.nv)), z((1, m.nv)), z((1, 3)), None, frames=frames)
    kept['w'], kept['dt'] = (w if same else None), dt
    return True if same else 'laid on a body not the robot\'s own: its nominal %s, the robot\'s own %s' % (
        w['nominal'].shape, nominal.shape)


def main():
    """The robot's wear apart (`aside.serve`): its body built and its wear laid as the robot's
    loop's - refused where its nominal is not the robot's own -, each window read off the ring both map: its
    load laid on its own body, its corrections and the robot's wear told."""
    kept = {}

    def answered(ask):
        if ask[0] == 'laid':
            return _laid_for(ask, kept)
        w = kept.get('w')
        if w is None:
            return False
        ys, taus = kept['ring'].window(ask[1], ask[2])
        if ask[0] == REHEARSE:
            _rehearsed(w, ys, taus, kept['dt'])
            return True
        moved = sysid.done(_read(w, ys, taus, kept['dt']))
        wear.landed(w, moved)
        return moved, wear_told.told(w)
    try:
        aside.serve(answered)
    finally:
        if 'ring' in kept:
            kept['ring'].close()


if __name__ == '__main__':
    main()
