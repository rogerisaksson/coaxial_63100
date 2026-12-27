"""A tube's frame on its way to the terminal: held for its beat, let out to the writer, written."""

#: Where a frame stands between the tube and its writer: drawn and held for its beat, let out and waiting for the writer.
HELD, OUT = 'held for a beat', 'let out'


class Frames:

    """One frame at the most between a tube and its writer (`tty_out.Writer`), each written after the one before it.
    `lost()` hears of a frame drawn and never written: the tube sends its next whole, not as its changes against a frame
    the terminal never had. Two fields said this before, and a frame drawn while one waited was written ahead of it, or
    took its place unsaid."""

    def __init__(self, writer, lost):
        #: None, or (HELD or OUT, the frame prepared, the beat it is written on).
        self.writer, self.lost, self._frame = writer, lost, None

    def settled(self):
        """The way clear for a frame about to be drawn: one waiting handed to the writer first, waited for; one drawn
        and never let out dropped, and said lost."""
        frame, self._frame = self._frame, None
        if frame is None:
            return
        if frame[0] == OUT:
            self.writer.put(frame[1], at=frame[2])
        else:
            self.lost()

    def drawn(self, prepared):
        """`prepared` held for its beat (`out`), the way clear before it (`settled`)."""
        self.settled()
        self._frame = (HELD, prepared, None)

    def dropped(self):
        """The hold let go: a frame drawn and not let out is dropped, and said lost."""
        if self._frame is not None and self._frame[0] == HELD:
            self.settled()

    def out(self, at=None):
        """The frame held let out, to be written on its beat `at`: whether no frame waits for the writer (`flushed`)."""
        if self._frame is not None and self._frame[0] == HELD:
            self._frame = (OUT, self._frame[1], at)
        return self.flushed()

    def flushed(self):
        """Whether no frame waits for the writer: one waiting handed over where the writer is free, never waited for."""
        frame = self._frame
        if frame is not None and frame[0] == OUT and self.writer.put(frame[1], wait=False, at=frame[2]):
            self._frame = None
        return self._frame is None or self._frame[0] == HELD
