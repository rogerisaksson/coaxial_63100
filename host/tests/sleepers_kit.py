"""What the views' beat suites share: bare sleepers on a beat, a host's own baseline beside a view's."""
import sys

from views_kit import HOST
from machine import sown


#: The frame beat's spread the writer may add to the host's own, ms (test_views_jitter): independent spreads add in
#: variance, so a beat is held to sqrt(BEAT_MS^2 + host^2), the host's a bare sleeper's on the same beat (`Sleeper`),
#: its worst window of the writer's length - on an idle desk 1.200 to 1.203 ms (the sleeper 0.001 to 0.090), the bound
#: as it was. A host whose bare sleeper alone spreads its beat this much or more cannot show the writer's own, told as a
#: skip with both numbers: four logical cores here beside three to eight bursting loads spread the writer's beat up to
#: 10.8 ms, a red in 28 of 46 runs against the bare 1.2, and a bare sleeper's beside it 1.3 to 17.5 in the runs skipped.
BEAT_MS = 1.2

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


#: A bare sleeper on a beat in a process of its own: woken through the writer's own wait (`tty_out.sleep_until`) at each
#: slot until a line on its stdin, its wakes said then, perf_counter's s.
SLEEPER = ('import sys, threading, time\n'
           'from terminal.ui import tty_out\n'
           'period, woke, told = float(sys.argv[1]), [], threading.Event()\n'
           'threading.Thread(target=lambda: (sys.stdin.readline(), told.set()), daemon=True).start()\n'
           'with tty_out.high_res_timer():\n'
           '    print("ready", flush=True)\n'
           '    slot = time.perf_counter() + period\n'
           '    while not told.is_set():\n'
           '        tty_out.sleep_until(slot)\n'
           '        woke.append(time.perf_counter())\n'
           '        slot += period\n'
           'print(" ".join(repr(t) for t in woke), flush=True)\n')


class Sleeper:

    """A bare sleeper (`SLEEPER`) on `period`'s beat beside what this process times: begun a `span` before it, ended
    a `span` after (`spread`) - the host's scheduler just before, during and after, at this process's priority and on
    its cores (a child's own)."""

    def __init__(self, period, span):
        import subprocess
        self.span = span
        self.proc = subprocess.Popen([sys.executable, '-X', 'utf8', '-c', SLEEPER, repr(period)], cwd=HOST,
                                     stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)

    def __enter__(self):
        import time
        if self.proc.stdout is not None:
            self.proc.stdout.readline()
        time.sleep(self.span)
        return self

    def __exit__(self, *_exc):
        if self.proc.poll() is None:
            self.proc.kill()
        self.proc.wait()

    def spread(self, gaps):
        """The most its gaps' stdev, ms, over any `gaps` gaps in a row of its run - before, beside and after, a `span`
        more of the host waited first: the host's worst in a window of the writer's own length."""
        import statistics
        import time
        time.sleep(self.span)
        out, _err = self.proc.communicate('stop\n', timeout=10.0)
        woke = [float(t) for t in out.split()]
        ms = [(b - a) * 1e3 for a, b in zip(woke, woke[1:])]
        return max((statistics.stdev(ms[k:k + gaps]) for k in range(len(ms) - gaps + 1)), default=0.0)
