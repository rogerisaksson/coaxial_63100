"""A tube's cell planes walked whole against a terminal of the kit's own: frames, a curtain, a resize."""
import io
import random
import re

from machine.rig import ansi
from terminal.ui import chrome, chrome_row, tty_out, tty_plane
from walked_kit import Machine, walked

#: A terminal's sizes (columns, rows), the second a window resized; the rows a wide character and a link lie on.
SIZES, WIDE, LINK = ((60, 16), (53, 13)), 3, 9
#: The profiles a frame is graded in; what a terminal is told, piece by piece.
PROFILES = (None, 'nostromo')
TOLD = re.compile(r'\x1b\[(\d+);(\d+)H|\x1b\[H|\x1b\[([0-9;]*)m|\x1b\]8;[^\x1b]*\x1b\\|(\n)|(.)', re.S)
#: What a curtain leaves in each cell: no frame's.
JUNK = ('#', ansi.PLAIN, None)


def shown(payload, screen):
    """`payload` on `screen` (rows of (char, fg, bg) cells) as a terminal shows it: a wide character over two cells,
    a link's escapes none."""
    from rich.cells import cell_len
    r = c = 0
    fg, bg = ansi.PLAIN, None
    for m in TOLD.finditer(payload):
        if m.group(1) or m.group(0) == '\x1b[H':
            r, c = (int(m.group(1)) - 1, int(m.group(2)) - 1) if m.group(1) else (0, 0)
        elif m.group(3) is not None:
            codes, j = [int(x) for x in m.group(3).split(';') if x] or [0], 0
            while j < len(codes):
                fg, bg, took = ansi.step(codes, j, fg, bg)
                j += took
        elif m.group(4):
            r, c = r + 1, 0
        elif m.group(5):
            for ch in (m.group(5), '')[:cell_len(m.group(5))]:
                screen[r][c], c = (ch, fg, bg), c + 1
    return screen


def _console(size, colours=True):
    from rich.console import Console
    return Console(file=io.StringIO(), force_terminal=True, width=size[0], height=size[1],
                   color_system='truecolor' if colours else None, legacy_windows=False)


def _frames(size, seed):
    """{a frame's name: its rows} at `size`: one plain, one with four rows changed, one with a wide character's row,
    one with a link's - the last two rows C lays not, the twin's."""
    from rich.color import Color
    from rich.segment import Segment
    from rich.style import Style
    rng, (w, h) = random.Random(seed), size
    inks = [None] + [Style(color=Color.from_rgb(16 * k + 7, 250 - 9 * k, 40 + 11 * k), bold=k % 4 == 1,
                           bgcolor=(None, Color.from_rgb(9, 20, k))[k % 3 == 0]) for k in range(14)]
    linked = Style(color=Color.from_rgb(1, 2, 3), link='file:///plane')

    def row(odd=None):
        segs, at = [], 0
        while at < w:
            n = min(w - at, rng.randrange(1, 9))
            segs.append(Segment(''.join(rng.choice(' \u2800\u28ff\u2502ab') for _ in range(n)), rng.choice(inks)))
            at += n
        return chrome_row.Row([Segment('\u5b57' + 'x' * (w - 2), inks[2])] if odd == 'wide' else
                              [Segment(segs[0].text, linked)] + segs[1:] if odd == 'link' else segs)

    plain = [row() for _ in range(h)]
    changed = [row() if r in (1, WIDE, 7, LINK) else plain[r] for r in range(h)]
    wide = [row('wide') if r == WIDE else plain[r] for r in range(h)]
    link = [row('link') if r == LINK else plain[r] for r in range(h)]
    return {'plain': plain, 'changed': changed, 'wide': wide, 'linked': link}


def _copied(value):
    """`value` as a plane holds it, its arrays and tables its own: the styles themselves the same, met by address."""
    import numpy as np
    if isinstance(value, np.ndarray):
        return value.copy()
    if isinstance(value, tuple):
        return tuple(_copied(each) for each in value)
    if isinstance(value, dict):
        return {key: _copied(each) for key, each in value.items()}
    return list(value) if isinstance(value, list) else value


class Tube(Machine):

    """`tty_plane.Plane` writing to a terminal of the kit's own: what the terminal shows after each frame. The styles a
    plane holds are few here (SLOTS), so that a few frames of new ones fill it."""

    SLOTS = 64
    FRAMES = {size: _frames(size, 11 + k) for k, size in enumerate(SIZES)}
    WORDS = {
        'a frame': lambda t: t.framed('plain'),
        'a frame changed': lambda t: t.framed('changed'),
        "a frame with a wide character's row": lambda t: t.framed('wide'),
        "a frame with a link's row": lambda t: t.framed('linked'),
        'a frame to a terminal of no colours': lambda t: t.framed('plain', colours=False),
        'a frame of new styles': lambda t: t.restyled(),
        'a curtain drawn': lambda t: t.curtained(),
        'the window resized, a frame at its size': lambda t: t.resized(),
        'another profile': lambda t: setattr(t, 'profile', 1 - t.profile),
        'the looks let go': lambda t: t.plane._looks_let_go(),
    }
    STANDS = (("the terminal shows another picture than the frame's", lambda s: s['right']),)

    def __init__(self):
        self.told = {}
        self.plane, self.size, self.profile, self.right, self.shows = self._slotted(tty_plane.Plane), 0, 0, True, None
        self.screen = self._blank(JUNK)

    def _slotted(self, call):
        """`call` with a plane's slots few."""
        real = tty_plane.SLOTS
        setattr(tty_plane, 'SLOTS', self.SLOTS)
        try:
            return call()
        finally:
            setattr(tty_plane, 'SLOTS', real)

    def tell(self, word):
        return self._slotted(lambda: self.WORDS[word](self))

    def _blank(self, cell):
        w, h = SIZES[self.size]
        return [[cell] * w for _ in range(h)]

    def _twin(self, name, prof, colours):
        """(the terminal as the twin's whole frame `name` shows it, the twin's rows) at this size, told once."""
        key = (self.size, name, prof, colours)
        if key not in self.told:
            size = SIZES[self.size]
            whole, rows = tty_out.encode_rows(_console(size, colours), chrome.graded(self.FRAMES[size][name], prof))
            self.told[key] = shown(whole, self._blank((' ', ansi.PLAIN, None))), rows
        return self.told[key]

    def framed(self, name, diff=True, colours=True, rows=None):
        """A frame to the terminal: right where the terminal then shows what the twin's whole frame shows."""
        size, prof = SIZES[self.size], PROFILES[self.profile]
        drawn = self.FRAMES[size][name] if rows is None else rows
        shown(self.plane.frame(_console(size, colours), drawn, prof, diff).decode(), self.screen)
        self.shows = (name, prof, colours)
        self.right = self.right and self.screen == self._twin(name, prof, colours)[0]

    def curtained(self):
        """A curtain over the terminal, the plane told (`forget`): no cell is the frame before's."""
        self.plane.forget()
        self.screen, self.shows = self._blank(JUNK), None

    def resized(self):
        """The window at its other size, nothing on it the frame before's, and a frame drawn there: a size is known
        to a plane by the frame that comes at it."""
        self.size = 1 - self.size
        self.screen, self.shows = self._blank(JUNK), None
        self.framed('plain')

    def restyled(self):
        """The plain frame, twelve of its segments' styles new ones of the same look."""
        from rich.segment import Segment
        left, rows = [12], []
        for row in self.FRAMES[SIZES[self.size]]['plain']:
            segs = []
            for seg in row.segs:
                new = left[0] > 0 and seg.style is not None
                left[0] -= new
                segs.append(Segment(seg.text, seg.style.copy() if new else seg.style))
            rows.append(chrome_row.Row(segs))
        self.framed('plain', rows=rows)

    def state(self):
        plane = self.plane
        sent = None if plane.dims is None else tuple(int(plane.sent[r]) for r in (WIDE, LINK) if r < plane.dims[0])
        shown = plane.dims is not None and self.shows is not None and plane.dims == SIZES[self.size][::-1]
        rows = self._twin(*self.shows)[1] if shown else ()
        stale = shown and any(plane.sent[r] == tty_plane.TWIN and plane.strings[r] is not None and plane.strings[r] != rows[r]
                              for r in (WIDE, LINK))
        return {'size': self.size, 'profile': self.profile, 'held': plane.held is not None,
                'twin': plane.twin_rows is not None, 'dims': plane.dims, 'sent': sent, 'stale': stale,
                'styles': len(plane.styles), 'shows': self.shows, 'right': self.right}

    def save(self):
        return ({name: _copied(value) for name, value in vars(self.plane).items()}, self.size, self.profile, self.right,
                self.shows, [list(row) for row in self.screen])

    def load(self, kept):
        held, self.size, self.profile, self.right, self.shows, screen = kept
        self.plane = tty_plane.Plane.__new__(tty_plane.Plane)
        vars(self.plane).update({name: _copied(value) for name, value in held.items()})
        self.screen = [list(row) for row in screen]


def test_a_tube_s_planes_in_every_order(report):
    """Frames plain and changed, with a wide character's row and a link's, of new styles, to a terminal of no colours,
    a curtain, a resize, another profile and the looks let go, in every order: after each frame the terminal shows
    what the Python twin's whole frame shows, cell and colour."""
    walk = walked(Tube())
    report.check("a tube's planes told anything in any order leave the twin's picture on the terminal", walk.right, walk.said())


TESTS = (test_a_tube_s_planes_in_every_order,)
