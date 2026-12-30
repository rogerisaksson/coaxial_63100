"""A tube's frames written from flat cell planes in C (`tools.cores.raster_tty`).

Each cell's character and its style's look: a style interned once and graded by a table, a row's cells against the
frame before, the bytes written in C.

The rows C does not lay - a wide character's, a link's, a control's - and a host with no compiler are the Python
twin's (`chrome.graded`, `tty_out.encode_rows`), for the same screen. The planes are sized by the frame's own rows:
a window resized, or the styles let go, is sent whole."""
from rich.style import Style

from terminal.ui import chrome, chrome_row, crt_retro, phosphor, tty_cells, tty_out
from tools.cores import raster_tty

#: A source style's keys: its vignette band (0..2) by two and its row's parity (quick_tty.c's TTY_KINDS).
KINDS = 8
#: The source styles a plane holds first: no style, and no style on ink (graded as a bare `Style()`).
BARE, INKED = 0, 1
#: The styles a plane interns by address before it lets them go and starts again - a page makes new ones every
#: frame, the robot's viewport 25-100 -; their slots twice as many, a power of two (quick_tty.c takes half its
#: slots as its cap). The looks - each a style's SGR, interned by value - outlive them, and the frame before with
#: them: letting styles go sends no frame whole. Past LOOKS_CAP the looks are let go too, and a frame sent whole.
STYLES_CAP = tty_out.STYLE_CACHE_CAP
SLOTS = 2 * STYLES_CAP
LOOKS_CAP = 16 * STYLES_CAP
#: A lay's answer where the styles are full (quick_tty.c's TTY_FULL).
FULL = -2
#: A look the table has none for yet, and a link's: its row is the twin's (raster_tty.c).
UNKNOWN, LINKED = -1, -2
#: How a row is sent (raster_tty.c): its changed spans, whole from its first cell, or by the twin.
SPANS, WHOLE, TWIN = 0, 1, 2
#: A cell's bytes past its look's SGR at the most - its character's UTF-8, a reset -, and a row's past its cells:
#: two cursors and a newline (raster_tty.c's `room` and row room).
CELL_BYTES, ROW_BYTES = 8, 29
_HOME = tty_out.CURSOR_HOME.encode()


class Plane:
    """A tube's frames as cell planes: the styles met and their looks, the frame before."""

    def __init__(self):
        from coaxial.model.blocks import numpy as np
        self.dims = self.cs = self.twin_rows = self.laid = None
        self.out, self.bare = np.empty(0, np.uint8), Style()
        self._looks_let_go()

    def _styles_let_go(self):
        """No style met by address: the styles, their slots and the graded tables let go - and the keys laid by them,
        a row C lays no more (a wide character's) keeping no id of a style let go for the grade to look up."""
        from coaxial.model.blocks import numpy as np
        self.styles = [None, None]
        self.slots, self.sids = np.zeros(SLOTS, np.uint64), np.zeros(SLOTS, np.int32)
        self.tables = {}
        if self.dims is not None:
            self.key[:] = 0

    def _looks_let_go(self):
        """No look met: the looks and their SGR, the styles graded by value, the styles - the frame before with them,
        its looks no more these."""
        from coaxial.model.blocks import numpy as np
        self.looks, self.valued, self.longest = {}, {}, 0
        self.blob = np.zeros(LOOKS_CAP, np.uint8)
        self.at, self.lens, self.plain = (np.zeros(STYLES_CAP, np.int32), np.zeros(STYLES_CAP, np.int32),
                                          np.ones(STYLES_CAP, np.uint8))
        self.held = None
        self._styles_let_go()

    def forget(self):
        """The screen no more the frame before's (a curtain drawn over it): the next frame sent whole."""
        self.held = self.twin_rows = None

    def payload(self, console, crt, diff) -> bytes:
        """`crt`'s frame for `console` as UTF-8: its changes against the frame before where `diff`, whole else - and
        whole after anything was printed through `console` (`window.Staged.over`), drawn over the frame before; its
        rows and profile kept as `laid` where a judge asks for its cells (`tty_cells.traced`)."""
        if getattr(console, 'over', False):
            console.over = False
            self.forget()
        rows, prof = crt.laid(console, console.options)
        self.laid = (rows, prof) if tty_cells.traced() else None
        return self.frame(console, rows, prof, diff)

    def frame(self, console, rows, prof, diff) -> bytes:
        """`chrome.Crt.laid`'s `rows` graded in `prof` (None: as they are), as `payload` sends them."""
        from coaxial.model.blocks import numpy as np
        lay, lib, cs = raster_tty.lay(), raster_tty.lib(), console._color_system
        if lay is None or lib is None or cs is None or not rows or not rows[0].text:
            return self._twin(console, rows, prof, diff)
        h, w = len(rows), len(rows[0].text)
        self._kept_within(cs, h, w)
        now = self.now

        def laid():
            return lay(rows, w, self.bands, self.bounds, self.slots, self.sids, self.styles, prof == 'spinner',
                       self.glyph[now], self.key, self.ok, self.mark)
        got = laid()
        if got == FULL:
            self._styles_let_go()
            got = laid()
        if got < 0:
            return self._twin(console, rows, prof, diff)
        diff = diff and self.held is not None
        table = self.tables.get(prof)
        if table is None:
            table = self.tables[prof] = np.full(STYLES_CAP * KINDS, UNKNOWN, np.int32)
        look = self.look[now]
        while lib.rs_tty_grade(self.key.ctypes.data, table.ctypes.data, look.ctypes.data, look.size):
            self._graded(table, prof, look)
        self.mode[:] = np.where(self.ok == 0, TWIN, np.where(diff & (self.sent != TWIN), SPANS, WHOLE))
        size = self._encoded(lib, h, w, now, diff)
        if size < 0:
            return self._twin(console, rows, prof, diff)
        payload = self.out[:size].tobytes()
        twin = np.flatnonzero(self.mode == TWIN).tolist()
        if twin:
            payload = self._mixed(console, rows, prof, payload, twin, diff)
        self.sent[:] = np.where(self.mode == TWIN, TWIN, SPANS)
        self.held, self.now, self.twin_rows = now, now ^ 1, None
        return payload

    def _kept_within(self, cs, h, w):
        """What the planes hold let go past its caps or with another colour system `cs`, and laid anew at another size."""
        if cs is not self.cs or len(self.looks) >= LOOKS_CAP:
            self.cs = cs
            self._looks_let_go()
        if len(self.valued) > LOOKS_CAP:
            self.valued.clear()
        if (h, w) != self.dims:
            self._lay(h, w)

    def _encoded(self, lib, h, w, now, diff):
        """The frame's bytes into `out`, its length: the buffer grown where the looks' SGR outgrew it."""
        from coaxial.model.blocks import numpy as np
        room = CELL_BYTES + self.longest
        need = len(_HOME) + h * (w * room + ROW_BYTES)
        if self.out.size < need:
            self.out = np.empty(need, np.uint8)
        was = self.held
        return lib.rs_tty_encode(w, h, self.glyph[now].ctypes.data, self.look[now].ctypes.data,
                                 None if was is None else self.glyph[was].ctypes.data,
                                 None if was is None else self.look[was].ctypes.data,
                                 self.mode.ctypes.data, int(not diff), self.blob.ctypes.data, self.at.ctypes.data,
                                 self.lens.ctypes.data, self.plain.ctypes.data, room, self.mark.ctypes.data,
                                 self.out.ctypes.data, self.out.size, self.ends.ctypes.data)

    def _lay(self, h, w):
        """The planes for `h` rows of `w` cells, two of each - the frame and the one before -, the vignette's bands
        and bounds at that size (`phosphor.grade_lines`'); the frame before let go: a window resized is sent whole."""
        from coaxial.model.blocks import numpy as np
        n = h * w
        self.dims, self.now, self.held = (h, w), 0, None
        self.glyph = (np.zeros(n, np.uint32), np.zeros(n, np.uint32))
        self.look = (np.zeros(n, np.int32), np.zeros(n, np.int32))
        self.key, self.mark = np.zeros(n, np.uint32), np.zeros(w, np.uint8)
        self.ok, self.mode, self.sent = np.zeros(h, np.uint8), np.zeros(h, np.uint8), np.full(h, TWIN, np.uint8)
        self.ends, self.strings = np.zeros(h, np.int64), [None] * h
        bands = phosphor.vignette_bands(h, w)
        self.bands = np.frombuffer(b''.join(bands), np.uint8).copy()
        self.bounds = np.array([(sp[0][1], sp[-1][0]) if len(sp) > 2 else (0, w)
                                for sp in crt_retro.vignette_spans(bands)], np.int32).ravel()

    def _graded(self, table, prof, look):
        """The table's looks for the keys the frame met that it had none for: each key's style graded in `prof`
        as `phosphor.grade_lines` grades it (None: as it is), its SGR interned - a style of a value met before
        takes that one's look -; a link's LINKED. A bare style on ink is a bare `Style()`, as the grade takes it."""
        from coaxial.model.blocks import numpy as np
        tbl = tty_out.style_table(self.cs)
        for key in np.unique(self.key[look == UNKNOWN]).tolist():
            sid, kind = divmod(key, KINDS)
            style = self.bare if sid == INKED else self.styles[sid]
            if style is None:
                table[key] = 0
                continue
            found = self.valued.get((prof, style, kind))
            if found is None:
                found = LINKED if style.link is not None else self._look(
                    style if prof is None else phosphor.grade_style(style, kind >> 1, prof, bool(kind & 1)), tbl)
                self.valued[(prof, style, kind)] = found
            table[key] = found

    def _look(self, style, tbl):
        """`style`'s look: its SGR and whether it sets a foreground alone (`tty_out.sgr_of`), interned by them - 0
        none, as no style -, laid where raster_tty.c reads it: its bytes in `blob`, their start, length, plain."""
        from coaxial.model.blocks import numpy as np
        opened, plain = tty_out.sgr_of(style, self.cs, tbl)
        if not opened:
            return 0
        sgr = opened.encode('utf-8')
        got = self.looks.get((sgr, plain))
        if got is not None:
            return got
        got = self.looks[(sgr, plain)] = len(self.looks) + 1
        if got == self.at.size:
            self.at, self.lens, self.plain = (np.concatenate((a, np.zeros_like(a))) for a in
                                              (self.at, self.lens, self.plain))
        start = int(self.at[got - 1]) + int(self.lens[got - 1])     # where the look before it ends
        if start + len(sgr) > self.blob.size:
            self.blob = np.concatenate((self.blob, np.zeros_like(self.blob)))
        self.blob[start:start + len(sgr)] = np.frombuffer(sgr, np.uint8)
        self.at[got], self.lens[got], self.plain[got] = start, len(sgr), plain
        self.longest = max(self.longest, len(sgr))
        return got

    def _mixed(self, console, rows, prof, payload, twin, diff):
        """The twin's rows `twin` with C's `payload`: in their places in a whole frame, after it else - each one's
        changed span, or whole where C sent it the frame before."""
        picked = set(twin)
        lines = [row.segments() if r in picked else [] for r, row in enumerate(rows)]
        if prof is not None:
            lines = phosphor.grade_lines(lines, len(rows), len(rows[0].text), prof,
                                         singles=[r in picked and chrome_row.single(row) for r, row in enumerate(rows)])
        tbl = tty_out.style_table(self.cs)
        made = {r: tty_out.encode_row(console, lines[r], self.cs, tbl) for r in twin}
        if not diff:
            parts, start = [], len(_HOME)
            for r in range(len(rows)):
                parts.append(made[r].encode('utf-8') if r in made else payload[start:int(self.ends[r])])
                start = int(self.ends[r]) + 1
            payload = _HOME + b'\n'.join(parts)
        else:
            payload += ''.join(self._span(r, made[r]) for r in twin).encode('utf-8')
        for r in twin:
            self.strings[r] = made[r]
        return payload

    def _span(self, r, row):
        """The twin's `row` r after C's: whole where C sent it the frame before, else what changed of it, '' where none."""
        if self.sent[r] != TWIN or self.strings[r] is None:
            return '\x1b[%d;1H%s' % (r + 1, row)
        return tty_out.span(r, self.strings[r], row) if self.strings[r] != row else ''

    def _twin(self, console, rows, prof, diff) -> bytes:
        """The frame by the Python twin: against the frame before where `diff` and the twin wrote that one."""
        prev = self.twin_rows if diff else None
        payload, self.twin_rows = tty_out.encode_rows(console, chrome.graded(rows, prof), prev_rows=prev,
                                                      diff=prev is not None)
        self.held = None
        return payload.encode('utf-8')
