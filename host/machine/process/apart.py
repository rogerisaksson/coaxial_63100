"""A world stepped in a process of its own, paced to the wall and kept to what its page has shown.

Behind the wall by more than a slice, its debt is dropped rather than run off; given what its page
has `shown`, it runs no further than `lead_s` past it; commands in, states said out. The robot's body
(`machine.process.worker`) and the crafts' flights (`terminal.views.quad.flying`) run on it, each
placed as a loop from its process's start (`looped`): what is found for one loop's process is every one's.

    apart = Apart(target, *args)       # target(commands, states, shown, *args), a spawned process
    apart.send(**command); newest = apart.latest(into=said); apart.shown(t); apart.close()

    paced(world, commands, states)     # a target's loop on a world: its `t` and `epoch`, `apply`
                                       # (a command), `step` (wall s left out of the pace), `said`
                                       # (its ratio to the wall, its headroom)
"""
import gc
import math
import multiprocessing
import queue
import time
import weakref

from machine.process import placed, tether

#: Behind the wall by more than SLICE_S, a world runs one slice and drops the rest of its debt;
#: held to its page, it runs LEAD_S of its time past what that has shown at the most, s, and refills
#: its lead cushion up to LEAD_FLOOR of LEAD_S after any transient stall.
SLICE_S, LEAD_S, LEAD_FLOOR = 0.05, 0.15, 0.6

#: The processes run apart are spawned: none inherits the page's threads.
CONTEXT = multiprocessing.get_context('spawn')

#: The worlds apart now running, each its newest (passes a wall second, ratio, headroom) or None.
LIVE = weakref.WeakSet()

#: Closing, a state is read off each queue every DRAIN_S s while the world ends.
DRAIN_S = 0.01

#: Terminated after close's wait, the process is joined TERM_JOIN_S s at the most.
TERM_JOIN_S = 0.2

#: A paced world looks at its parent's life each PARENT_TURNS turns of its loop: a second or so at the robot's and
#: the crafts' rests (4 ms a turn), the look a zero wait on the parent's sentinel - none of it in a pass.
PARENT_TURNS = 256


#: A world's pace is told over as long at the least, s: over a pass alone it told of its loop's turns.
PACE_S = 0.5

#: Relaxed GC threshold inside real-time physics workers after world boot freezes static state.
PACED_GC_THRESHOLD = (180000, 30, 30)


def put(states, item):
    """`item` on `states`, the oldest dropped while it is full."""
    while states.full():
        try:
            states.get_nowait()
        except queue.Empty:
            break
    try:
        states.put_nowait(item)
    except queue.Full:
        pass


def gc_held():
    """The paced loop's collector: every object laid so far frozen out of its passes, the young threshold
    PACED_GC_THRESHOLD's; the threshold before, for `gc_let`."""
    prev = gc.get_threshold()
    gc.collect()
    gc.freeze()
    gc.set_threshold(*PACED_GC_THRESHOLD)
    return prev


def gc_let(prev):
    """The collector as it was before `gc_held`: threshold `prev`, the frozen objects its own again."""
    gc.set_threshold(*prev)
    gc.unfreeze()


def rate():
    """(passes a wall second, ratio to the wall, headroom) of the newest-told world apart, None none."""
    told = [w.mj for w in list(LIVE) if w.mj is not None]
    return max(told, key=lambda m: m[3])[:3] if told else None


def _heeded(world, commands):
    """(whether any command was applied to `world`, whether its end was told) of the `commands` waiting: a None, or their
    pipe at its end."""
    heard = False
    try:
        while True:
            try:
                command = commands.get_nowait()
            except (EOFError, OSError):
                return heard, True
            if command is None:
                return heard, True
            world.apply(command)
            heard = True
    except queue.Empty:
        return heard, False


class _Pace:

    """A world's pace (`paced`): the wall's and its own time it is paced from, and what it has run and spent since it was
    last said."""

    def __init__(self, world, states, shown, *, lead_s, realtime, say_s, slice_s):
        self.world, self.states, self.shown = world, states, shown
        self.lead_s, self.realtime, self.say_s, self.slice_s = lead_s, realtime, say_s, slice_s
        self.ratio, self.headroom, self.hz = 1.0, 1.0, None
        self.sim0, self.said_at, self.spent, self.ran, self.passes = world.t, 0.0, 0.0, 0.0, 0
        self.wall0 = self.wall_said = time.perf_counter()

    def anew(self, now):
        """The pace begun again at wall time `now`: the world's epoch is a new one."""
        self.wall0 = self.wall_said = now
        self.sim0, self.said_at, self.spent, self.ran, self.passes = self.world.t, 0.0, 0.0, 0.0, 0

    def due(self, began):
        """The world's time to run to from wall time `began`: the wall's, a slice on at the most - what it is later than
        that let go -, no later than the page has shown of it by LEAD_FLOOR of its lead, no further than its lead."""
        world, slice_s = self.world, self.slice_s
        due = self.sim0 + (began - self.wall0) if self.realtime else world.t + slice_s
        if self.realtime and due - world.t > slice_s:
            due = world.t + slice_s
            self.wall0, self.sim0 = began - slice_s, world.t
        if self.shown is None:
            return due
        floor_lead = self.shown.value + LEAD_FLOOR * self.lead_s
        if self.realtime and world.t < floor_lead and due < floor_lead:
            due = min(floor_lead, world.t + slice_s)
            self.wall0, self.sim0 = began, due
        due = min(due, self.shown.value + self.lead_s)
        return due

    def run(self, due, began, epoch):
        """The world stepped to `due`, or till its epoch is past `epoch` or a slice of the wall's time since `began` is spent;
        said each `say_s` of its time."""
        world, say_s, clock = self.world, self.say_s, time.perf_counter
        from_t = step_t0 = world.t
        while world.t < due - 1e-9 and world.epoch == epoch:
            t_step = clock()
            left_out = world.step()
            self.wall0 += left_out
            self.wall_said += left_out
            now_w = clock()
            self.spent += max(0.0, (now_w - t_step) - left_out)
            self.ran += world.t - from_t
            from_t = world.t
            self.passes += 1
            if world.epoch == epoch and world.t - self.said_at >= say_s:
                self.say(now_w)
            if self.realtime and world.t > step_t0 and now_w - began >= self.slice_s:
                break

    def say(self, now_w):
        """The world said at wall time `now_w` with its passes a second, its ratio to the wall and its headroom, over PACE_S at the least."""
        wall_dt = now_w - self.wall_said
        if (self.hz is None or wall_dt >= PACE_S) and wall_dt > 1e-6:
            self.headroom = self.ran / self.spent if self.spent > 1e-6 else self.headroom
            self.ratio = min(1.0, self.ran / wall_dt) if self.realtime else self.headroom
            self.hz = self.passes / wall_dt
        if wall_dt >= PACE_S:
            self.wall_said, self.spent, self.ran, self.passes = now_w, 0.0, 0.0, 0
        told = self.world.said(self.ratio, self.headroom)
        if isinstance(told, dict):
            told = dict(told, mj=(self.hz or 0.0, self.ratio, self.headroom))
        self.said_at = self.world.t
        put(self.states, told)


def paced(world, commands, states, shown=None, lead_s=LEAD_S, realtime=True, say_s=0.0,
          *, rest_s=0.0, slice_s=SLICE_S):
    """`world` stepped until a None command: paced to the clock (`realtime`, or flat out a slice
    at a time without it), no further than `lead_s` past `shown` (a shared double) given one;
    each command applied before the passes after it; said on `states` first, every `say_s` of
    its time - each pass at none - with its ratio to the wall and its headroom (its time a wall
    second stepping, the waits left out), and at each new epoch. A pass's `step` returns the wall
    seconds it spent that the pace leaves out; `rest_s` the loop's least turn while it waits. Ended too
    where its parent is gone - looked at each PARENT_TURNS turns, a world apart alone - or its commands'
    pipe is at its end: left running, it kept its processes, its memory and its cores from the next."""
    put(states, world.said(None))
    prev_gc = gc_held()
    wake = getattr(world, 'wake', None)
    pace = _Pace(world, states, shown, lead_s=lead_s, realtime=realtime, say_s=say_s, slice_s=slice_s)
    parent, turn = multiprocessing.parent_process(), -1
    try:
        while True:
            if parent is not None:
                turn = (turn + 1) % PARENT_TURNS
            if parent is not None and not turn and not parent.is_alive():
                return
            epoch = world.epoch
            heard, ended = _heeded(world, commands)
            if ended:
                return
            if heard and world.epoch == epoch and say_s > 0.0:
                put(states, world.said(None))
            began = time.perf_counter()
            if world.epoch == epoch:
                pace.run(pace.due(began), began, epoch)
            last_wall = time.perf_counter()
            if world.epoch != epoch:
                pace.anew(last_wall)
                put(states, world.said(None))
                continue
            rest = rest_s - (last_wall - began) if realtime else 0.0
            if not rest > 0.0:
                continue
            time.sleep(rest)
            if wake is not None:
                wake()
    finally:
        gc_let(prev_gc)


def looped(target, *args):
    """`target(*args)` in a loop's process from its start: placed as a loop's by the robot's host's topology
    (`placed.placed(True)`: a cache group of its own, its thread held to it, not throttled) before its target lays
    anything, so every process it starts leaves it that group. The robot's worker and each craft's flight alike -
    placed each by its own target, the robot's crafts' flights were placed as any other process, their pace 2-6 %
    under. None of its queues' feeders is joined as it ends but its states' (`args[1]`), its page's to drain: a log
    none drained (the robot's `heard`) held its exit for good, its loop dead and its process alive; its states let
    go, a fault said as it ended went with the feeder unsent - the quad's page told its flight ended "before
    saying a state" 2 runs of 3. The commands' pipe is let go where it writes (`_let_go`)."""
    for k, each in enumerate(args):
        if k != 1 and hasattr(each, 'cancel_join_thread'):
            each.cancel_join_thread()
    _let_go(args[:1])
    placed.placed(True)
    target(*args)


def _let_go(queues):
    """This process's writing end of each of `queues` closed, queues it only reads: a pipe whose every writer is
    gone reads its end (EOFError, OSError). Held open here, half a message a peer left as it died mid-write was
    waited on for good - no end could come."""
    for each in queues:
        each._writer.close()


class Apart:

    """`target(commands, states, shown, *args)` in a spawned process, placed as a loop's (`looped`): `send` it commands, read its
    `latest` state, tell it what the page has `shown` - none till then, past `shown` -; `kept`
    more of its queues, the world's to write and this side's to read, drained on `close`. `states` the
    most its queue holds. Started, this side lets go of its writing end of each queue it reads (`_let_go`)."""

    def __init__(self, target, *args, states=8, kept=(), shown=math.inf):
        self._commands, self._states = CONTEXT.Queue(), CONTEXT.Queue(maxsize=states)
        self._kept = tuple(kept)
        self._process = None
        try:
            for each in (self._commands, self._states) + self._kept:
                each.cancel_join_thread()
            self._shown = CONTEXT.Value('d', shown, lock=False)
            proc = CONTEXT.Process(target=looped, daemon=True,
                                   args=(target, self._commands, self._states, self._shown) + args)
            proc.start()
            tether.hold(proc)               # ended with this process however it ends (`tether`)
            self._process = proc
            _let_go((self._states,) + self._kept)
        except BaseException:
            for each in (self._commands, self._states) + self._kept:
                try:
                    each.close()
                except (OSError, ValueError):
                    pass
                thr = getattr(each, '_thread', None)
                if thr is not None and thr.is_alive():
                    thr.join(timeout=DRAIN_S)
            raise
        self._last = self.mj = None
        LIVE.add(self)

    def send(self, **command):
        """`command` to the world, applied before its next pass."""
        self._commands.put(command)

    def latest(self, into=None):
        """The newest state the world has said, or the last one if nothing new; every one said
        since appended to `into` if given. A world that died mid-state leaves half of one: its pipe at
        its end, the read ends there (EOFError, OSError) and the last whole state stands."""
        try:
            while True:
                self._last = self._states.get_nowait()
                if isinstance(self._last, dict) and 'mj' in self._last:
                    self.mj = self._last.pop('mj') + (time.perf_counter(),)
                if into is not None:
                    into.append(self._last)
        except (queue.Empty, EOFError, OSError):
            pass
        return self._last

    def shown(self, t):
        """The page has shown the world up to `t`, its time: it runs no further than its lead
        past that."""
        self._shown.value = t

    def alive(self):
        return self._process is not None and self._process.is_alive()

    def _drained(self, proc, wait, heard):
        """The world's queues read while `proc` ends, `wait` s at the most, again from each state `heard` says is its closing's."""
        until = time.perf_counter() + wait
        while proc.is_alive() and time.perf_counter() < until:
            for each in (self._states,) + self._kept:
                try:
                    state = each.get_nowait()
                except (queue.Empty, EOFError, OSError, ValueError):
                    continue
                if heard is not None and heard(state):
                    until = time.perf_counter() + wait
            proc.join(timeout=DRAIN_S)
        # Ended of itself, its queue's feeder flushed whole: its last steps said, none half written.
        while heard is not None and not proc.is_alive() and proc.exitcode == 0:
            try:
                heard(self._states.get_nowait())
            except (queue.Empty, EOFError, OSError, ValueError):
                break

    def close(self, wait=1.0, heard=None):
        """The world stopped: a None command, its queues drained while it ends - `wait` s at the
        most, again from each state `heard` (state) says is its closing's step - or ended, and not
        read after: ended mid-write it leaves half a state on a POSIX pipe, and a read waits for
        the rest (the robot's page hung so in close on CI's runner)."""
        LIVE.discard(self)
        proc = self._process
        if proc is None:
            return
        try:
            try:
                self._commands.put_nowait(None)
            except (queue.Full, OSError, ValueError):
                pass
            self._drained(proc, wait, heard)
        finally:
            if proc.is_alive():
                proc.terminate()
                proc.join(timeout=min(TERM_JOIN_S, wait))
            if proc.is_alive():
                proc.kill()
                proc.join(timeout=TERM_JOIN_S)
            for each in (self._commands, self._states) + self._kept:
                try:
                    each.close()
                except (OSError, ValueError):
                    pass
                thr = getattr(each, '_thread', None)
                if thr is not None and thr.is_alive():
                    thr.join(timeout=DRAIN_S)
            if not proc.is_alive():
                try:
                    proc.close()
                except ValueError:
                    pass
                self._process = None
