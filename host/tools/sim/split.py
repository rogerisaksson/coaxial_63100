"""Functions timed apart on the robot's law passes and its other passes, as the hot passes call them."""
import statistics
import sys
import time

#: The monitoring tool's id (sys.monitoring): neither a debugger's, a coverage's nor a profiler's - cProfile's.
TOOL = 4


class Split:

    """Each of `codes` ({name: a function's code object}) timed call by call while `hot()` holds, apart on the
    passes `law` starts in (`machine.process.sprung._law_pass`) and the passes it does not, a pass begun by
    `passed` (`sprung.passed`): what a law pass does to a function's time is told, as a mean over all passes hides
    it - the world's step's join waits on its first half's thread where a pass has little to do beside it.
    sys.monitoring's events on these code objects alone: no other function pays for them. Each code object is kept
    by its id: a code object's hash is laid anew from its whole body at each look, 22 us a call of the twist's
    governor, which takes 0.23."""

    def __init__(self, hot, codes, passed, law):
        self.hot, self.passed, self.law, self.codes = hot, passed, law, dict(codes)
        self.names = {id(code): name for name, code in self.codes.items()}
        self.times = {name: ([], []) for name in self.codes}
        self.lawful, self.begun = False, {}
        mon = sys.monitoring
        mon.use_tool_id(TOOL, 'pace split')
        mon.register_callback(TOOL, mon.events.PY_START, self._start)
        mon.register_callback(TOOL, mon.events.PY_RETURN, self._end)
        for code in set(self.codes.values()) | {passed, law}:
            mon.set_local_events(TOOL, code, mon.events.PY_START | mon.events.PY_RETURN)

    def _start(self, code, _offset):
        self.lawful = (code is self.law) or (self.lawful and code is not self.passed)
        self.begun[id(code)] = time.perf_counter_ns()

    def _end(self, code, _offset, _value):
        name = self.names.get(id(code))
        began = self.begun.pop(id(code), None)
        if name is not None and began is not None and self.hot():
            self.times[name][int(self.lawful)].append(time.perf_counter_ns() - began)

    def lines(self):
        """Each function's line, the monitoring let go: its calls, mean and median, on the other passes, then on
        the law's."""
        mon = sys.monitoring
        for code in set(self.codes.values()) | {self.passed, self.law}:
            mon.set_local_events(TOOL, code, 0)
        mon.free_tool_id(TOOL)
        out = []
        for name, kinds in self.times.items():
            told = ['%s %6d x %7.1f us mean %7.1f median' % (kind, len(ns), 1e-3 * statistics.fmean(ns),
                                                               1e-3 * statistics.median(ns)) if ns else '%s none' % kind
                    for kind, ns in zip(('others', 'law'), kinds)]
            out.append('  %s | %s  %s' % (told[0], told[1], name))
        return out
