"""The robot's hot passes profiled call by call: each function's calls, its own time, its callees'."""
import cProfile
import io
import pstats
import threading

#: The functions a profile of calls lists, by own time; how often its watch looks at the errand's phase, s.
LISTED, LOOK_S = 36, 0.005


class Calls:

    """A deterministic profile (cProfile, every thread's: this interpreter profiles them all) of what runs while
    `hot()` holds - the errand's hot pace, its first second and its closing out of it -, turned on and off by a
    thread of its own as `hot()` changes. A call costs its profile's own bookkeeping too: what is called most is
    over-weighed, a sampler's shares (`--profile`) the truer split; the calls' counts and their order are exact."""

    def __init__(self, hot):
        self.hot, self.profile, self.done = hot, cProfile.Profile(), threading.Event()
        self.watch = threading.Thread(target=self._watch, name='calls watch', daemon=True)
        self.watch.start()

    def _watch(self):
        on = False
        while not self.done.wait(LOOK_S):
            now = self.hot()
            if now != on:
                (self.profile.enable if now else self.profile.disable)()
                on = now
        if on:
            self.profile.disable()

    def lines(self, listed=LISTED):
        """The profile, the watch ended: its functions by own time, then by their time with what they call, `listed`
        of each, as pstats tells them."""
        self.done.set()
        self.watch.join()
        out = io.StringIO()
        stats = pstats.Stats(self.profile, stream=out)
        for key in ('tottime', 'cumulative'):
            stats.sort_stats(key).print_stats(listed)
        return [line for line in out.getvalue().splitlines() if line.strip()]
