"""The frame rate, a frame's cost, a Braille frametime sparkline, and the physics pace."""
import collections
import time
import weakref

from rich.cells import cell_len
from rich.segment import Segment

from machine.process import apart


#: The newest frame's weight in the drawing's rate: about five frames
#: smoothed, so the figure reads rather than flickers.
RATE_WEIGHT = 0.2
#: Sparkline history samples (2 per Braille cell -> 4 cells), full-scale ceiling (ms), and warning floor (ms).
SPARK_SAMPLES, SPARK_CAP_MS, WARN_MS = 8, 33.3, 28.0
_SPARK_L = (0x40, 0x44, 0x46, 0x47)
_SPARK_R = (0x80, 0xA0, 0xB0, 0xB8)

_RATES = weakref.WeakKeyDictionary()


def _eased(was, now):
    return now if was is None else was + RATE_WEIGHT * (now - was)


class Rate:
    """Frames a second, start to start, and one frame's cost from the
    draw's start to the terminal's write: the drawing's top-left corner."""

    def __init__(self):
        self.began = self.fps = self.ms = None
        self.hist = collections.deque(maxlen=SPARK_SAMPLES)

    def tick(self, started, work_s=None, at=None):
        mark = started if at is None else at
        sample_ms = 1000.0 * ((time.monotonic() - started) if work_s is None else max(0.0, float(work_s)))
        self.ms = _eased(self.ms, sample_ms)
        self.hist.append(sample_ms)
        if self.began is not None and mark > self.began:
            self.fps = _eased(self.fps, 1.0 / (mark - self.began))
        self.began = mark

    def sparkline(self):
        """Compact 1..4-cell Braille bargraph of recent frame times scaled against `SPARK_CAP_MS`."""
        vals = list(self.hist)
        if len(vals) < 2:
            return ''
        if len(vals) % 2:
            vals = [vals[0]] + vals
        out = []
        for i in range(0, len(vals), 2):
            a = min(3, max(0, int(vals[i] / SPARK_CAP_MS * 3.99)))
            b = min(3, max(0, int(vals[i + 1] / SPARK_CAP_MS * 3.99)))
            out.append(chr(0x2800 | _SPARK_L[a] | _SPARK_R[b]))
        return ''.join(out)

    def style_name(self):
        """Theme style for the corner readout: warm amber near 30 FPS ceiling, dim teal otherwise."""
        return 'rate.warn' if (self.ms is not None and self.ms >= WARN_MS) else 'rate'

    def label(self):
        if self.ms is None:
            return ''
        fps = '%.1f fps  ' % self.fps if self.fps is not None else ''
        spark = self.sparkline()
        graph = (' ' + spark) if spark else ''
        mj = apart.rate()
        # The physics apart: its passes a wall second, its pace to the wall, how fast it could go.
        world = '  mj %.0f Hz x%.2f (x%.2f max)' % mj if mj is not None else ''
        return '%s%.0f ms%s%s' % (fps, self.ms, graph, world)


def rate_of(console):
    """The frame rate drawn on this console, made on first ask."""
    if console not in _RATES:
        _RATES[console] = Rate()
    return _RATES[console]


class Corner:
    """`inner` with `label` painted over its top-left cells: the frame rate
    in the drawing's own corner, no box of its own."""

    def __init__(self, inner, label):
        self.inner, self.label = inner, label

    def __rich_console__(self, console, options):
        lines = console.render_lines(self.inner, options, pad=True)
        wide = cell_len(self.label)
        if lines and 0 < wide < options.max_width:
            cut = list(Segment.divide(lines[0], [wide, options.max_width]))
            # Text.render drops a base style with no spans: the label came out white.
            lines[0] = ([Segment(self.label, console.get_style(rate_of(console).style_name()))]
                        + (cut[1] if len(cut) > 1 else []))
        newline = Segment.line()
        for line in lines:
            yield from line
            yield newline
