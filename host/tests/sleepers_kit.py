"""What the views' beat suites share: bare sleepers on a beat, a host's own baseline beside a view's."""
import sys

from tools.dev.job_limit import bounded
from views_kit import HOST
from machine import sown


#: The frame beat's spread the writer may add to the host's own, ms (test_views_jitter): independent spreads add in
#: variance, so a beat is held to sqrt(BEAT_MS^2 + host^2), the host's a bare sleeper's on the same beat (`Sleeper`),
#: its worst window of the writer's length - on an idle desk 1.200 to 1.203 ms (the sleeper 0.001 to 0.090), the bound
#: as it was. A host whose bare sleeper alone spreads its beat this much or more cannot show the writer's own, told as a
#: skip with both numbers: four logical cores here beside three to eight bursting loads spread the writer's beat up to
#: 10.8 ms, a red in 28 of 46 runs against the bare 1.2, and a bare sleeper's beside it 1.3 to 17.5 in the runs skipped.
BEAT_MS = 1.2

#: What the writer may add, at the median, to a bare sleeper's lateness past its slot beside it on the same beat
#: (`Sleeper.late`), ms (test_views_jitter): a frame's bytes written at its beat's instant (`beat.drawn_at`), held to
#: 0.8 ms alone as it was. Lateness adds where spreads add in variance: the host's own wakes, a loaded one's later
#: than that, are not the writer's.
LATE_MS = 0.8

#: What a view may add to a bare sleeper's beat on the host it runs on (test_views_flying's frames on their beat), s: a
#: frame's bytes left from its instant at most, and its gaps' change gap to gap at p90. A host that holds a bare sleeper
#: this much or more itself cannot show the view's own - the most of two heavy tails a lottery there -, told as a skip
#: with the numbers: below normal priority beside 48 bursting loads here, 2 of 18 runs red against the sleepers before
#: and after alone (a frame 37.8 ms late, the sleepers 0.8 and 0.9), 1 of 8 with the draw's sleeps beside them as well
#: (76.6 against 65.3), none of 10 with this skip (2 skipped).
LEFT_S, EVEN_S = 0.008, 0.005


def slept(dice, frames, period):
    """[(woke, slot)] of a bare sleeper on this host as it is now: `frames` frames of the view's work (20 to 45 ms
    at random), each slept to its slot on a `period` beat - a `period` after the last slot, or after the work where
    that ran past it, as `beat.Beat` lays them: what the host's own scheduler leaves on any beat."""
    import time
    out, slot = [], time.perf_counter() + period
    for _ in range(frames):
        time.sleep(sown.uniform(dice, 0.02, 0.045))
        worked = time.perf_counter()
        if slot > worked:
            time.sleep(slot - worked)
        out.append((time.perf_counter(), slot))
        slot = max(slot, worked) + period
    return out


def beat_of(left):
    """(the most a frame left from its instant, its gaps' median, their change gap to gap at p90), s, of
    [(left, instant)] - the first five dropped, its beat not yet laid."""
    import statistics
    left = left[5:]
    gaps = [b[0] - a[0] for a, b in zip(left, left[1:])]
    change = sorted(abs(b - a) for a, b in zip(gaps, gaps[1:]))
    return max(abs(t - at) for t, at in left), statistics.median(gaps), change[int(0.9 * (len(change) - 1))]


def held_within(held, since, till):
    """s of `since` to `till` the host held a fine sleeper beside off the processor (`held`, `Sleeper.held`)."""
    import bisect
    s, j = 0.0, bisect.bisect_left(held, since, key=lambda each: each[1])
    while j < len(held) and held[j][0] <= till:
        s += max(0.0, min(held[j][1], till) - max(held[j][0], since))
        j += 1
    return s


def unheld(left, held):
    """[(left, instant)] of frames, each one's leaving less the time the host held a fine sleeper beside off the
    processor (`held_within`) within the frame's own lateness, its instant to its leaving: what stays is the view's
    own."""
    return [(t - held_within(held, at, t), at) for t, at in left]


#: A bare sleeper on a beat in a process of its own: woken through the writer's own wait (`tty_out.sleep_until`) at each
#: slot until a line on its stdin, its wakes and their slots said then, perf_counter's s.
SLEEPER = ('import sys, threading, time\n'
           'from terminal.ui import tty_out\n'
           'period, woke, told = float(sys.argv[1]), [], threading.Event()\n'
           'threading.Thread(target=lambda: (sys.stdin.readline(), told.set()), daemon=True).start()\n'
           'with tty_out.high_res_timer():\n'
           '    print("ready", flush=True)\n'
           '    slot = time.perf_counter() + period\n'
           '    while not told.is_set():\n'
           '        tty_out.sleep_until(slot)\n'
           '        woke.append((time.perf_counter(), slot))\n'
           '        slot += period\n'
           'print(" ".join("%r %r" % each for each in woke), flush=True)\n')
#: A bare sleeper on a fine beat in a process of its own, sleeping plainly: each wake more than its beat late said at
#: a line on its stdin, the wake and its slot, perf_counter's s (one clock to every process of a host) - a stretch
#: the host held it off the processor (`Sleeper.held`). A frame's leaving is judged less those stretches within its
#: own lateness (`unheld`): the most of 35 frames against the most of 120 bare wakes at other instants was a lottery,
#: a stall that fell on a frame and on no bare wake a red - beside bursting loads of its class 15 of 240 rounds on one
#: processor here and 5 of 480 on a runner's one (windows-11-arm), none of either so. On two processors 25 of 540,
#: and 3 so: there a stall can hold the view's thread and not that sleeper, or shift the beat's next slot
#: (`Beat.slot`) and a gap with it. A wait laid 15 ms long in the view reads 15.1 ms and red still. On one processor
#: the view's own work past the fine beat holds that sleeper too.
FINE = ('import sys, threading, time\n'
        'from terminal.ui import tty_out\n'
        'period, held, told = float(sys.argv[1]), [], threading.Event()\n'
        'threading.Thread(target=lambda: (sys.stdin.readline(), told.set()), daemon=True).start()\n'
        'with tty_out.high_res_timer():\n'
        '    print("ready", flush=True)\n'
        '    slot = time.perf_counter() + period\n'
        '    while not told.is_set():\n'
        '        time.sleep(max(0.0, slot - time.perf_counter()))\n'
        '        woke = time.perf_counter()\n'
        '        if woke - slot > period:\n'
        '            held.append((woke, slot))\n'
        '        slot = max(slot + period, woke)\n'
        'print(" ".join("%r %r" % each for each in held), flush=True)\n')
#: The fine sleeper's beat, s: a quarter of what a view may add (`LEFT_S`), twice the timer's own grain.
FINE_S = 0.002
#: How long by hand the bare sleeper may take to say it is ready, and to stop and say its wakes, s - in a relay's job
#: what is left of its limit (`job_limit.bounded`): a child's start on a loaded host, its stop a line on its stdin.
READY_S, ENDED_S = 60.0, 10.0


class Sleeper:

    """A bare sleeper (`SLEEPER`, or `script`'s) on `period`'s beat beside what this process times: begun a `span`
    before it, ended a `span` after (`spread`) - the host's scheduler just before, during and after, at this process's
    priority and on its cores (a child's own)."""

    def __init__(self, period, span, script=SLEEPER):
        import subprocess
        self.span, self.wakes = span, None
        self.proc = subprocess.Popen([sys.executable, '-X', 'utf8', '-c', script, repr(period)], cwd=HOST,
                                     stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)

    def __enter__(self):
        import threading
        import time
        said, bound = [], bounded(READY_S)
        reader = threading.Thread(target=lambda: said.append(self.proc.stdout.readline() if self.proc.stdout else ''),
                                  daemon=True)
        reader.start()
        reader.join(bound)
        if not said or said[0].strip() != 'ready':
            self.__exit__()
            raise RuntimeError('the bare sleeper said %r, not ready, in the %.0f s waited' % (said[:1], bound))
        time.sleep(self.span)
        return self

    def __exit__(self, *_exc):
        if self.proc.poll() is None:
            self.proc.kill()
        self.proc.wait()

    def _woken(self):
        """[(woke, slot)] of its run, perf_counter's s: a `span` more of the host waited first, then stopped."""
        import subprocess
        import time
        if self.wakes is None:
            time.sleep(self.span)
            bound = bounded(ENDED_S)
            try:
                out, _err = self.proc.communicate('stop\n', timeout=bound)
            except subprocess.TimeoutExpired:
                self.__exit__()
                raise RuntimeError('the bare sleeper did not stop and say its wakes in the %.0f s waited' % bound)
            said = [float(t) for t in out.split()]
            self.wakes = list(zip(said[0::2], said[1::2]))
        return self.wakes

    def held(self):
        """[(since, till)] the host held it off the processor, in time's order, perf_counter's s: a fine sleeper's
        (`FINE`) late wakes, each from its slot to its wake."""
        return [(slot, woke) for woke, slot in self._woken()]

    def spread(self, gaps):
        """The most its gaps' stdev, ms, over any `gaps` gaps in a row of its run - before, beside and after, a `span`
        more of the host waited first: the host's worst in a window of the writer's own length."""
        import statistics
        woke = [w for w, _slot in self._woken()]
        ms = [(b - a) * 1e3 for a, b in zip(woke, woke[1:])]
        return max((statistics.stdev(ms[k:k + gaps]) for k in range(len(ms) - gaps + 1)), default=0.0)

    def late(self, frames):
        """The most its wakes' median lateness past their slots, ms, over any `frames` wakes in a row of its run - as
        `spread` reads its gaps: the host's worst in a window of the writer's own length."""
        import statistics
        ms = [(w - slot) * 1e3 for w, slot in self._woken()]
        return max((statistics.median(ms[k:k + frames]) for k in range(len(ms) - frames + 1)), default=0.0)
