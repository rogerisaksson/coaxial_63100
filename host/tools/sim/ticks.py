"""A loop's tail: each pass's wall time, the collector's pauses and the slowest passes.

Told by `tools.sim.pace --ticks` (`--ticks --profile` for where a slow pass's time went).

    t = Ticks(named, every, hot)              # named() what the loop does, every its law's period in passes
    t.passed(ns, t_world)                     # each pass, as it ends
    sampled(stack)                            # a sampler's stack (outermost last), kept where its pass runs late
    t.close(); t.lines(name)                  # its tick line and its slowest passes'
"""
import collections
import gc
import heapq
import time

#: `--ticks`: the slowest passes a tick line names; the percentiles it tells of a hot pass's wall time.
WORST_PASSES, TAILS = 6, (50.0, 99.0, 99.9)
#: `--ticks --profile`: a pass running past SLOW_S has its samples kept (SLOWS, by its count), its deepest frame on
#: SHARED of them told beside it; the pass now running and its wall clock as it began (`Ticks.passed`).
SLOW_S, SHARED, SLOWS, NOW = 0.002, 0.6, {}, [0, 0.0]


class Ticks:
    """Each hot pass's wall time and the collector's pauses beside them (`gc.callbacks`): a loop's tail, its slowest
    passes named by `named()` - what was being done - and the collector's highest generation run in each, -1 none;
    the law's period `every` passes, the deadline a law's pass and the passes after it share; counted while `hot()`."""

    def __init__(self, named, every=1, hot=lambda: True):
        from array import array
        self.named, self.every, self.hot = named, every, hot
        self.walls = array('q')
        self.pauses: dict = {}
        self.worst: list = []
        self.began, self.gen, self.t0, self.t1, self.count = 0, -1, 0.0, 0.0, 0
        SLOWS.clear()
        NOW[:] = (0, time.perf_counter())
        gc.callbacks.append(self.collected)

    def collected(self, phase, info):
        if phase == 'start':
            self.began = time.perf_counter_ns()
        elif self.hot():
            g = info['generation']
            self.pauses.setdefault(g, []).append(time.perf_counter_ns() - self.began)
            self.gen = max(self.gen, g)

    def _walled(self, t, ns):
        """A pass's wall time kept, with the longest of them what ran in it."""
        if not self.walls:
            self.t0 = t
        self.walls.append(ns)
        self.t1 = t
        if len(self.worst) < WORST_PASSES or ns > self.worst[0][0]:
            push = (heapq.heappush, heapq.heappushpop)[len(self.worst) >= WORST_PASSES]
            push(self.worst, (ns, t, self.named(), self.gen, self.count))

    def passed(self, ns, t):
        """A pass of `ns` wall nanoseconds ended at world time `t`; counted once the errand is hot."""
        if self.hot():
            self._walled(t, ns)
        self.gen, self.count = -1, self.count + 1
        NOW[:] = (self.count, time.perf_counter())

    def close(self):
        gc.callbacks.remove(self.collected)

    def lines(self, name):
        """The tick line of errand `name` and its slowest passes' line."""
        import numpy as np
        ms = np.frombuffer(self.walls, np.int64) / 1e6
        if ms.size < 2:
            return ['ticks  %-6s no hot passes' % name]
        period = 1e3 * (self.t1 - self.t0) / (ms.size - 1)
        tails = ' '.join('p%g %.3f' % (q, v) for q, v in zip(TAILS, np.percentile(ms, TAILS)))
        gcs = ' '.join('g%d %dx p50 %.2f max %.2f ms' % (g, len(p), float(np.median(p)) / 1e6, max(p) / 1e6)
                       for g, p in sorted(self.pauses.items())) or 'none'
        worst = '; '.join('%.2f ms at t %.3f %s%s%s' % (ns / 1e6, t, doing[:14], '' if g < 0 else ' gc%d' % g,
                                                        deepest(SLOWS.get(k, ())))
                          for ns, t, doing, g, k in sorted(self.worst, reverse=True))
        laws = np.convolve(ms, np.ones(self.every), 'valid')
        return ['ticks  %-6s %d passes of %.3f ms: %s max %.3f ms, %d late (%.3f %%) | law %d passes: max %.3f of '
                '%.3f ms, %d late | gc %s'
                % (name, ms.size, period, tails, float(ms.max()), int((ms > period).sum()),
                   100.0 * float((ms > period).mean()), self.every, float(laws.max()), self.every * period,
                   int((laws > self.every * period).sum()), gcs),
                '  worst %s' % worst]


def deepest(stacks, callers=7):
    """The deepest frame on SHARED of a slow pass's sampled `stacks` (each outermost first) and its `callers`, with
    its share: where the pass's time went; '' none sampled."""
    if not stacks:
        return ''
    at = collections.Counter((d, name) for stack in stacks for d, name in enumerate(stack))
    (d, name), k = max(((key, k) for key, k in at.items() if k >= SHARED * len(stacks)), key=lambda e: e[0][0])
    chain = next(stack for stack in stacks if d < len(stack) and stack[d] == name)[max(0, d - callers):d + 1]
    return ' in %s (%d of %d)' % (' < '.join(chain[::-1]), k, len(stacks))

def sampled(stack):
    """A sampled `stack` (innermost first) kept by the pass now running where it has run past SLOW_S."""
    k, since = NOW
    if time.perf_counter() - since > SLOW_S:
        SLOWS.setdefault(k, []).append(stack[::-1])
