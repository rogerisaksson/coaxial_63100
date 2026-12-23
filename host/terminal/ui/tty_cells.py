"""A frame's cells as its page means them, kept for a judge of the screen (tools/dev/xterm_read.py).

    tty_cells.told(prepared, console, plane.laid)   # a prepared frame with its cells beside, where TRACE names a file
    Trace(path).writing(prepared) ... .written()     # its record laid before the frame's bytes, marked after them

The cells are rich's own rendering of the frame's rows as the encoders take them (`chrome.graded`): each segment in
its style from none, as the page means it - none of the encoders' sparing of resets, nor their spans. Off unless TRACE
names a file: a frame then costs its grade a second time.
"""
import os

#: The environment variable naming the file a frame's cells are kept in as it is written (`Trace`).
TRACE = 'COAXIAL_TTY_CELLS'
#: A record's first byte: its frame's bytes being written, or written whole.
WRITING, WRITTEN = b'W', b'D'


def traced():
    """Whether TRACE names a file: each frame's rows kept for its cells (`tty_plane.Plane.laid`)."""
    return bool(os.environ.get(TRACE))


def model(color_system, lines):
    """`lines` (`chrome.graded`'s rows of Segments) as a whole frame from the cursor's home, each segment in its own
    style from none, rows apart by a carriage return and a newline: UTF-8."""
    rows = (''.join(text if style is None else style.render(text, color_system=color_system)
                    for text, style, control in line if not control) for line in lines)
    return ('\x1b[H' + '\r\n'.join(rows)).encode('utf-8')


class Told(tuple):
    """A prepared frame (`tty_out.prepare_write`), its cells beside: (`model`'s bytes, columns, rows)."""

    cells: tuple = ()


def told(prepared, console, laid):
    """`prepared` with the cells of the frame `laid` (its rows and profile, `tty_plane.Plane.laid`) beside it, where
    the rows were kept; `prepared` itself else."""
    if prepared is None or laid is None:
        return prepared
    from terminal.ui import chrome
    rows, prof = laid
    held = Told(prepared)
    held.cells = (model(console._color_system, chrome.graded(rows, prof)), len(rows[0].text) if rows else 0, len(rows))
    return held


class Trace:
    """The file at `path`, the record of the frame last written in it: WRITING or WRITTEN, the page's process, the
    frame's count, its columns and rows, its cells' length, a newline, its cells. Laid before the frame's bytes go out
    and marked written after them, each in one write: a process stopped anywhere leaves the record of the frame the
    screen was last given whole, or one marked writing."""

    def __init__(self, path):
        self.fd, self.count = os.open(path, os.O_RDWR | os.O_CREAT | getattr(os, 'O_BINARY', 0)), 0

    def writing(self, prepared):
        """The record of `prepared`'s frame laid, marked WRITING: whether it carries its cells (`told`)."""
        cells = getattr(prepared, 'cells', ())
        if not cells:
            return False
        data, cols, rows = cells
        self.count += 1
        record = b'%s %d %d %d %d %d\n' % (WRITING, os.getpid(), self.count, cols, rows, len(data)) + data
        os.lseek(self.fd, 0, os.SEEK_SET)
        os.write(self.fd, record)
        os.ftruncate(self.fd, len(record))
        return True

    def written(self):
        """The record's frame marked written whole."""
        os.lseek(self.fd, 0, os.SEEK_SET)
        os.write(self.fd, WRITTEN)

    def close(self):
        os.close(self.fd)
