"""The page's writer told a frame that will not be written: said at the next, whatever was raised."""

#: How long a frame's write is waited for, on any host, s.
PATIENCE_S = 20.0


def test_a_frame_that_will_not_be_written_is_said(report):
    """`tty_out.Writer`: whatever writing a frame raises is the next `put`'s, the frame off its thread's hands. An error
    other than the terminal's had ended that thread with its frame in flight, and the page waited for it for good."""
    from terminal.ui import tty_out
    writer, real = tty_out.Writer(object()), tty_out.emit_atomic
    said = {}
    try:
        for fell in (OSError('the terminal is gone'), ValueError('I/O operation on closed file')):
            tty_out.emit_atomic = _raises(fell)
            writer.put(('a frame',), wait=False)
            written = writer.drain(PATIENCE_S)
            try:
                writer.put(None if not written else ('the next',), wait=False)
            except (OSError, ValueError) as told:
                said[type(fell).__name__] = told is fell
    finally:
        tty_out.emit_atomic = real
    if writer.drain(0.0):
        writer.close()
    report.check('a frame that will not be written is told at the next, whatever it raised', said == {
        'OSError': True, 'ValueError': True}, said)


def _raises(fell):
    def emit(_console, _prepared):
        raise fell
    return emit


TESTS = (test_a_frame_that_will_not_be_written_is_said,)
