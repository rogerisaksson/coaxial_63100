"""The frame rate, a frame's cost and its sparkline, the physics pace, the CRT's effects tuned to them."""
import collections
import time
import weakref

from rich.cells import cell_len
from rich.segment import Segment

from machine.process import apart
from terminal import compiling


#: The newest frame's weight in the drawing's rate: about five frames
#: smoothed, so the figure reads rather than flickers.
RATE_WEIGHT = 0.2
#: Sparkline history samples (2 per Braille cell -> 4 cells), full-scale ceiling (ms), and warning floor (ms).
SPARK_SAMPLES, SPARK_CAP_MS, WARN_MS = 8, 33.3, 28.0
#: The CRT's optional work by level, the cheapest last - what `chrome.Crt.lines` leaves out at each: its phosphor's
#: trail; its field still - snow, sweep, burn-in, jolts -, which dirtied every row a frame: the robot's page at
#: 260x70 sent 30k characters a frame with it, 2.6k still; its grading, 2.5 ms of a frame there, no characters.
EFFECTS = ('all', 'no trail', 'still', 'no grade')
#: A frame's work held under this share of WARN_MS by stepping EFFECTS (`Rate.tuned`): the frame's whole work, the
#: terminal's write in it, at the window's size - a 260x70 window drew the robot's page in 22-25 ms headless, its
#: effects 5 ms of it, before the terminal took its characters.
BUDGET_SHARE = 0.85
#: Frames a level is held before it is judged; the most frames a cheaper level waits before the richer is tried.
HOLD_FRAMES, PROBE_MOST = 15, 960
_SPARK_L = (0x40, 0x44, 0x46, 0x47)
_SPARK_R = (0x80, 0xA0, 0xB0, 0xB8)
#: The slowest a page redraws, frames a second.
LEAST_HZ = 0.2
#: What takes a frame's share of the cap to one of a column's four heights, the cap itself to the last.
SPARK_LEVELS = 3.99

_RATES = weakref.WeakKeyDictionary()


#: What a level of the CRT's work does after a frame: a cheaper one, a trial held for good, a richer one on trial, none.
CHEAPER, PROVEN, RICHER, STAYS = 'cheaper', 'proven', 'richer', 'stays'


def move_of(level, wait, trying, held, over):
    """The move of `level` `held` for so many frames, `over` its budget or not: judged once HOLD_FRAMES have passed, the
    richer tried after `wait` of them, `trying` whether this level is such a trial."""
    if held < HOLD_FRAMES:
        return STAYS
    if over and level < len(EFFECTS) - 1:
        return CHEAPER
    if trying:
        return PROVEN
    return RICHER if not over and level > 0 and held >= wait else STAYS


def moved(move, level, wait, trying):
    """(level, wait, trying) after `move`: a trial that ran over doubles the wait, to PROBE_MOST; one that held resets it."""
    return {CHEAPER: (level + 1, min(PROBE_MOST, 2 * wait) if trying else wait, False),
            PROVEN: (level, HOLD_FRAMES, False),
            RICHER: (level - 1, wait, True),
            STAYS: (level, wait, trying)}[move]


def _eased(was, now):
    return now if was is None else was + RATE_WEIGHT * (now - was)


class Rate:
    """Frames a second, start to start, and one frame's cost from the
    draw's start to the terminal's write: the drawing's top-left corner."""

    def __init__(self):
        self.began = self.fps = self.ms = None
        self.hist = collections.deque(maxlen=SPARK_SAMPLES)
        #: The CRT's level (EFFECTS) at this window's size; that size; its work since the level was set, eased, and
        #: its frames; the frames before the richer level is tried; whether this level is that trial; each size's.
        self.level, self.size, self.cost, self.held, self.wait, self.trying = 0, None, None, 0, HOLD_FRAMES, False
        self.sizes: dict = {}

    def tick(self, started, work_s=None, at=None, size=None):
        mark = started if at is None else at
        sample_ms = 1000.0 * ((time.monotonic() - started) if work_s is None else max(0.0, float(work_s)))
        self.ms = _eased(self.ms, sample_ms)
        self.hist.append(sample_ms)
        if self.began is not None and mark > self.began:
            self.fps = _eased(self.fps, 1.0 / (mark - self.began))
        self.began = mark
        if size is not None:
            self.tuned(size, sample_ms)

    def tuned(self, size, sample_ms):
        """The CRT's level (EFFECTS) after a frame of `sample_ms` at window `size`: a level cheaper where the frame's
        work, eased, is past BUDGET_SHARE of WARN_MS once HOLD_FRAMES have passed; the richer tried after `wait`
        frames where the work is under it - the cheapest level, still over, tried the richer each `wait` -, `wait`
        doubled - to PROBE_MOST - where that trial runs over, HOLD_FRAMES again where it holds. Each
        window size keeps its own level, wait and trial: a window resized is tuned anew, one met before from where it
        was - a trial forgotten there had its overrun leave `wait` as it stood."""
        resized = size != self.size
        if resized and self.size is not None:
            self.sizes[self.size] = (self.level, self.wait, self.trying)
        if resized:
            self.size, (self.level, self.wait, self.trying) = size, self.sizes.get(size, (0, HOLD_FRAMES, False))
        cost, held = (None, 0) if resized else (self.cost, self.held)
        cost, held = _eased(cost, sample_ms), held + 1
        move = move_of(self.level, self.wait, self.trying, held, cost > BUDGET_SHARE * WARN_MS)
        self.level, self.wait, self.trying = moved(move, self.level, self.wait, self.trying)
        # another level's work is measured anew
        self.cost, self.held = (None, 0) if move in (CHEAPER, RICHER) else (cost, held)
        return self.level

    def sparkline(self):
        """Compact 1..4-cell Braille bargraph of recent frame times scaled against `SPARK_CAP_MS`."""
        vals = list(self.hist)
        if len(vals) < 2:
            return ''
        if len(vals) % 2:
            vals = [vals[0]] + vals
        out = []
        for i in range(0, len(vals), 2):
            a = min(3, max(0, int(vals[i] / SPARK_CAP_MS * SPARK_LEVELS)))
            b = min(3, max(0, int(vals[i + 1] / SPARK_CAP_MS * SPARK_LEVELS)))
            out.append(chr(0x2800 | _SPARK_L[a] | _SPARK_R[b]))
        return ''.join(out)

    def style_name(self):
        """Theme style for the corner readout: warm amber near 30 FPS ceiling and while C is compiled, dim teal otherwise."""
        return 'rate.warn' if (self.ms is not None and self.ms >= WARN_MS) or compiling.glance() else 'rate'

    def label(self):
        """The corner's words: what is compiled now, then the frames a second, a frame's cost, the effects left out and the physics' pace."""
        told = compiling.glance()
        if self.ms is None:
            return told
        fps = '%.1f fps  ' % self.fps if self.fps is not None else ''
        spark = self.sparkline()
        graph = (' ' + spark) if spark else ''
        mj = apart.rate()
        # The physics apart: its passes a wall second, its pace to the wall, how fast it could go.
        world = '  mj %.0f Hz x%.2f (x%.2f max)' % mj if mj is not None else ''
        tuned = '  crt %s' % EFFECTS[self.level] if self.level else ''
        return '%s%s%.0f ms%s%s%s' % (told and told + '  ', fps, self.ms, graph, tuned, world)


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
