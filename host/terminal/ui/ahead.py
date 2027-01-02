"""A page's 3D drawn a frame ahead in a process of its own, its raster its own.

The render - a pure function of what it is given - is asked for the next frame as this one begins
(at the next frame's instant on the beat, `beat.drawn_next`) and taken as that one begins: the
page's own work, its instruments and rich, on one core while the drawing takes another.

    ahead = Ahead('coaxial.graphics.gynoid', 'render')     # started; the page starts beside it
    ahead.name                                             # its raster's name, once it is up
    lines = ahead.drawn(*args, lit=True, **kwargs)         # the frame before's asked; this one's asked
    ahead.waits = False                                    # a live page's: the newest drawn, never waited for
    Ahead(module, function, laid=True)                     # its ANSI lines read there (`marquee.laid`), not here
    ahead.behind                                           # the calls since the drawing returned was asked
    ahead.close()

A page that waits for each drawing (`waits`, a smoke's, its frames each of its own state) stands still while the
drawing takes longer than a frame: no key read, its first frame's cold render 3 s and more. A live page does not wait:
it shows the newest drawing done - none before the first - and asks the next once the one asked is drawn, its keys and
its instruments at the frame's pace whatever the drawing costs.

A drawing can be started before its page opens and kept for it (`keep`, `take`, `let_go`): the
terminal starts the pages' that say so (their AHEAD) as it opens and after a page closes.

A module with a `warm()` has it run in the worker before the worker says it is up: what its first
frame waits on, built while the page opens its board. The worker is a daemon and has no children:
nothing it draws or warms may start a pool or a process crew (`coaxial.draw.easel` decimates
itself).
"""
import importlib
import inspect
import os
import sys
import threading
import time
import traceback
import types

from machine.process import collector, placed, tether
from machine.process.apart import CONTEXT
from terminal.ui import frame_trace

#: How often a page waiting on a drawing looks whether the drawing's worker still runs, s. A drawing is waited
#: for while its worker runs - the robot's first frame loads its meshes and its raster, 4 s on an idle core and
#: the page's first two 15 s beside a container relay, and a bound of 60 s failed the humanoid page under a whole
#: relay -; a worker that ended unsaid is told at once with its exit code, where one dead at its start had the
#: page wait out the 60 s to say the drawing said nothing.
LOOK_S = 0.5

#: A module asked as an argument goes by its name, (MODULE, name): a module does not pickle.
MODULE = 'module'


#: Bounded live-frame grace wait (s) when a non-blocking worker is milliseconds from completing.
GRACE_S = 0.008
#: How long a close waits on the worker between two looks at its queue, s, on one it had to kill, and to reap exitcode after pipe EOF.
JOIN_S, KILLED_S, EXIT_S = 0.05, 0.2, 2.0


def _lit(held, found):
    """The worker's lit raster on `found`, made on the first ask for it; None without a card."""
    from coaxial.graphics import gpu
    if 'lit' not in held:
        held['lit'] = gpu.LitRaster(found=found) if found is not None else None
    return held['lit']


def _quiet():
    """This process's prints kept off the page's terminal: its first two descriptors the null device's."""
    null = os.open(os.devnull, os.O_WRONLY)
    os.dup2(null, 1)
    os.dup2(null, 2)
    os.close(null)


def _warmed(drawer, module, render, held, found):
    """The `drawer` module's `warm()` run where it has one, on the card's raster where it takes one; the robot's parts
    where it is the robot's."""
    lit, warm_fn = (lambda: _lit(held, found) if found is not None else None), getattr(drawer, 'warm', None)
    if warm_fn is not None:
        warm_fn(*([lit()] if inspect.signature(warm_fn).parameters else []))
    elif module == 'coaxial.graphics.gynoid':
        from coaxial.graphics.gpu_motion import warm_gynoid
        warm_gynoid(render, lit())


def _drawn_by(asks, drawn, render, held, found, *, lay):
    """Each ask drawn by `render` and said, till the page tells it to stop."""
    from terminal.ui import marquee
    while True:
        try:
            ask = asks.recv()
        except (EOFError, OSError):
            return
        if ask is None:
            return
        args, kwargs = ask
        kwargs = {k: importlib.import_module(v[1]) if isinstance(v, tuple) and v[:1] == (MODULE,)
                  else v for k, v in kwargs.items()}
        if kwargs.get('lit') is True:
            kwargs['lit'] = _lit(held, found)
        got = render(*args, **kwargs)
        drawn.send(('drawn', marquee.laid_fast(got) if lay else got))


def serve(asks, drawn, module, function, lay=False):
    """The worker: the render `module.function` on its own raster (`lit=True` asks for it), the
    module's `warm()` first where it has one, each ask drawn and said - its ANSI lines read into runs
    here where `lay` (`marquee.laid`: the page's own reading of them was a quarter of its work) -; its
    prints kept off the page's terminal, a fault said as its trace."""
    _quiet()
    with open(os.devnull, 'w', encoding='utf-8') as sink:
        sys.stdout = sys.stderr = sink
        placed.placed()
        held = {}
        try:
            from coaxial.graphics import card
            found = card.adapter()
            drawer = importlib.import_module(module)
            render = getattr(drawer, function)
            _warmed(drawer, module, render, held, found)
            with collector.Held():
                drawn.send(('ready', found.info.get('device', 'GPU') if found is not None else None))
                _drawn_by(asks, drawn, render, held, found, lay=lay)
        except Exception:
            try:
                drawn.send(('error', traceback.format_exc()))
            except (BrokenPipeError, EOFError, OSError):
                pass
        finally:
            if held.get('lit') is not None:
                held['lit'].close()
            for conn in (asks, drawn):
                try:
                    conn.close()
                except OSError:
                    pass


def _word(said):
    """What the worker said, (kind, value): its value, its fault raised as its trace's last line."""
    kind, value = said
    if kind == 'error':
        raise RuntimeError('the drawing: ' + value.strip().splitlines()[-1])
    return value


class Ahead:

    """`module.function` drawing in a process of its own, a frame ahead of the page that asks."""

    def __init__(self, module, function, waits=True, laid=False, grace_s=0.0):
        self._lock = threading.RLock()
        asks_r, self._asks = CONTEXT.Pipe(duplex=False)
        self._drawn, drawn_w = CONTEXT.Pipe(duplex=False)
        self._process = None
        try:
            proc = CONTEXT.Process(target=serve, daemon=True,
                                   args=(asks_r, drawn_w, module, function, laid))
            proc.start()
            tether.hold(proc)
            self._process = proc
        except BaseException:
            for each in (asks_r, self._asks, self._drawn, drawn_w):
                try:
                    each.close()
                except (OSError, ValueError):
                    pass
            raise
        else:
            asks_r.close()
            drawn_w.close()
        self._up = None
        self._laid = bool(laid)
        # Each drawing waited for, or the newest drawn (`drawn`); the calls since the one returned was asked; the
        # calls so far, the call whose ask is being drawn - 0 before any - and the one whose drawing was returned; that
        # drawing.
        self.waits, self.behind, self.grace_s = waits, 0, float(grace_s)
        self._calls, self._at, self._of, self._shown = 0, 0, 0, None
        # when the one being drawn was asked for, and how long the last one took, s
        self._asked_at, self._took = 0.0, 0.0

    def alive(self):
        """Whether its worker runs."""
        return self._process is not None and self._process.is_alive()

    def _ready(self):
        """The card the worker draws on, or None: waited for once, its start and `warm()` done."""
        with self._lock:
            if self._up is None:
                self._up = (self._take(),)
            return self._up[0]

    @property
    def name(self):
        return self._ready()

    def _take(self):
        """What the worker says next (`_word`), waited for while the worker runs; a worker that ended
        without a word raised at once, its exit code said."""
        while True:
            try:
                if self._drawn.poll(LOOK_S):
                    return _word(self._drawn.recv())
            except (EOFError, OSError, ValueError):
                break
            if not self.alive():
                break
        try:
            if self._drawn.poll():
                return _word(self._drawn.recv())
        except (EOFError, OSError, ValueError):
            pass
        if self._process is not None:
            self._process.join(timeout=EXIT_S)
        code = self._process.exitcode if self._process is not None else None
        raise RuntimeError('the drawing ended, exit %s, and said nothing' % code) from None

    def up(self):
        """Whether the worker has said it is up, asked without waiting; its fault raised."""
        with self._lock:
            if self._up is not None:
                return True
            try:
                if not self._drawn.poll():
                    return False
                said = self._drawn.recv()
            except (EOFError, OSError, ValueError):
                return self._take()
            self._up = (_word(said),)
            return True

    def _ask(self, item):
        """Send one ask down the worker's pipe, surfacing its exit or fault if the pipe broke."""
        try:
            self._asks.send(item)
        except (BrokenPipeError, EOFError, OSError, ValueError):
            self._take()

    def _waited(self, args, kwargs):
        """The picture of these arguments, or of those asked for before, waited for."""
        if not self._at:
            self._ask((args, kwargs))
            self._at = self._calls
        self._shown, self._of = self._take(), self._at

    def _received(self):
        """The drawing asked for taken in where it is done; (what is shown instead,) while it is not, or its drawer gone."""
        due_s = self._asked_at + self._took - time.perf_counter()               # one that takes as long as the last
        wait_s = self.grace_s if self._shown is not None and abs(due_s) < self.grace_s else 0.0
        try:
            ready = self._drawn.poll(wait_s) if wait_s > 0.0 else self._drawn.poll()
            said = self._drawn.recv() if ready else None
        except (EOFError, OSError, ValueError):
            return (self._take(),)
        if not ready:
            return (self._told(),)
        self._shown, self._of, self._took = _word(said), self._at, time.perf_counter() - self._asked_at
        return None

    def drawn(self, *args, **kwargs):
        """What the frame before asked to be drawn - this frame's, drawn while it was shown - and
        `args`, `kwargs` asked for the next; the first frame waits for its own. Not `waits`: the newest
        drawing done, never waited for - None before the first -, `args` asked only once the one asked
        is drawn; `behind` the calls since the one returned was asked."""
        kwargs = {k: (MODULE, v.__name__) if isinstance(v, types.ModuleType) else v
                  for k, v in kwargs.items()}
        self._ready()
        self._calls += 1
        if self.waits:
            self._waited(args, kwargs)
        instead = self._received() if self._at and not self.waits else None
        if instead is not None:
            return instead[0]
        self._ask((args, kwargs))
        self._at, self._asked_at = self._calls, time.perf_counter()
        return self._told()

    def _told(self):
        """The drawing shown, `behind` the calls since it was asked - 1 a frame's own, more one shown again -, a
        line of the frame trace (`frame_trace`)."""
        self.behind = self._calls - self._of
        frame_trace.told('drawing', self.behind)
        return self._shown

    def close(self, wait=1.0):
        """The worker asked to end and given `wait` s for it, then ended; the drawing holds none after. A worker still
        ending KILLED_S after it was told to stayed held before, and the drawing closed said its worker ran."""
        proc = self._process
        if proc is None:
            return
        try:
            try:
                self._asks.send(None)
            except (BrokenPipeError, EOFError, OSError, ValueError):
                pass
            until = time.monotonic() + wait
            while proc.is_alive() and time.monotonic() < until:
                try:
                    if self._drawn.poll():
                        self._drawn.recv()
                except (EOFError, OSError, ValueError):
                    pass
                proc.join(timeout=min(JOIN_S, max(0.0, until - time.monotonic())))
        finally:
            for end in (proc.terminate, proc.kill):       # a worker a loaded machine is slow to end is ended for certain
                if proc.is_alive():
                    end()
                    proc.join(timeout=min(KILLED_S, wait))
            for each in (self._asks, self._drawn):
                try:
                    each.close()
                except (OSError, ValueError):
                    pass
            if not proc.is_alive():
                try:
                    proc.close()
                except ValueError:
                    pass
            # closed, the drawing holds no worker and says none runs: one not yet gone has been told to go, twice
            self._process = None


#: Drawings started before the page that draws with them, by (module, function).
KEPT: dict = {}
KEPT_LOCK = threading.Lock()


def keep(module, function, laid=False):
    """A drawing of `module.function` started now and kept for the page that takes it; one a
    drawing, the one kept left running."""
    pair, want_laid = (module, function), bool(laid)
    with KEPT_LOCK:
        kept = KEPT.get(pair)
        if kept is not None and kept.alive() and kept._laid == want_laid:
            return
    fresh = Ahead(module, function, laid=want_laid)
    drop = None
    with KEPT_LOCK:
        cur = KEPT.get(pair)
        if cur is not None and cur.alive() and cur._laid == want_laid:
            drop = fresh
        else:
            drop = cur
            KEPT[pair] = fresh
    if drop is not None:
        drop.close()


def take(module, function, waits=True, laid=False, grace_s=0.0):
    """The kept drawing of `module.function` where it runs, else one started now."""
    want_laid = bool(laid)
    with KEPT_LOCK:
        kept = KEPT.pop((module, function), None)
    if kept is not None and kept.alive() and kept._laid == want_laid:
        kept.waits = waits
        kept.grace_s = float(grace_s)
        return kept
    if kept is not None:
        kept.close()
    return Ahead(module, function, waits=waits, laid=want_laid, grace_s=grace_s)


def _dead(pair, kept):
    """A kept process that is gone let go: False."""
    dead = None
    with KEPT_LOCK:
        if KEPT.get(pair) is kept:
            dead = KEPT.pop(pair, None)
    if dead is not None:
        dead.close()
    return False


def is_warm(pair) -> bool:
    """True if `(module, function)` has a live kept background renderer ready to serve."""
    if not pair:
        return False
    with KEPT_LOCK:
        kept = KEPT.get(pair)
    if kept is None:
        return False
    if not kept.alive():
        return _dead(pair, kept)
    try:
        return bool(kept.up())
    except (RuntimeError, OSError, ValueError):
        bad = None
        with KEPT_LOCK:
            if KEPT.get(pair) is kept:
                bad = KEPT.pop(pair, None)
        if bad is not None:
            bad.close()
        return False


def let_go():
    """Every kept drawing closed: the terminal on its way out."""
    let_go_except(None)


def let_go_except(keep_pair=None):
    """Close every kept drawing except `keep_pair` `(module, function)` so idle workers release GPUs."""
    with KEPT_LOCK:
        drop = [v for k, v in list(KEPT.items()) if k != keep_pair and KEPT.pop(k, None) is not None]
    for each in drop:
        each.close()
