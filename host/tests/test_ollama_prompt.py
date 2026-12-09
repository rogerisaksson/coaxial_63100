#!/usr/bin/env python3
"""SYSTEM, the per-turn hints, and what the model is told."""
import io
import sys
import threading

from ollama_support import run_file
from ollama_intent_kit import test_intent
from ollama_prompt_kit import test_context_budget, test_identity, test_policy

def test_prompt(report):
    """\u00abrobot icon\u00bb Coaxial_63100> - the name written whole; the icon beside
    it turns while busy and repaints on state changes."""
    import time as clock
    from coaxial_ollama import spinner as spin

    # The robot ("\U0001F916") is absent from cp1252 - not wide, not
    # combining, just absent - so the fixture for the normal-case tests below
    # is UTF-8, as this bench's console must be to show it.
    class Tty(io.StringIO):
        encoding = 'utf-8'

        def isatty(self):
            return True

    text = 'Coaxial_63100'

    screen = Tty()
    face = spin.prompt(text, screen, tick=10)
    written = screen.getvalue()
    face.stop(True)

    report.check('the name is written whole - nothing turns inside it',
                 written == '%s%s%s%s%s%s%s>'
                 % (spin.OPEN, spin.ROBOT, spin.ICON_WAIT, spin.CLOSE,
                    spin.GREEN, text, spin.RESET),
                 ascii(written))
    report.check('and any name at all comes through unsplit',
                 text in written and 'Coaxial_63100' in written)

    # The bar once spun in place of the name's '1'.
    plain = spin.prompt('no-ones-here', Tty(), tick=10)
    report.check('a name with no digit is not a special case any more',
                 plain.out.real.getvalue().endswith(
                     '%s%s%sno-ones-here%s>'
                     % (spin.ICON_WAIT, spin.CLOSE, spin.GREEN, spin.RESET)),
                 ascii(plain.out.real.getvalue()))
    plain.stop(True)

    down = spin.prompt(text, Tty(), tick=10, ok=False)
    down_written = down.out.real.getvalue()
    report.check('a dead link starts with the error icon, red, not waiting',
                 down_written == '%s%s%s%s%s%s%s>'
                 % (spin.OPEN, spin.ROBOT, spin.ICON_ERROR, spin.CLOSE,
                    spin.RED, text, spin.RESET),
                 ascii(down_written))
    down.stop(False)

    # ---- every repaint rewrites the whole group from column 1, via CR ------
    live = Tty()
    face = spin.prompt(text, live, tick=10, ok=True)
    before = live.getvalue()
    report.check('still on this row while nothing has been submitted',
                 face.rows_up == 0)
    face.busy()
    after_busy = live.getvalue()
    report.check('busy() turns yellow, switches to the busy icon and '
                 'targets one row up',
                 face.color == spin.YELLOW and face.busy_now
                 and face.rows_up == 1)
    added_busy = after_busy[len(before):]
    report.check('busy() repaints the whole group at once, from column 1 - '
                 'not a jump to a computed column',
                 added_busy == spin.SAVE + (spin.UP % 1) + '\r'
                 + face._prefix() + spin.RESTORE,
                 ascii(added_busy))
    report.check('and the rewritten prefix turns the icon and goes yellow '
                 "- the glyph's own shape is the signal, not a colour on "
                 'top of it',
                 any(f in face._prefix() for f in spin.SPIN)
                 and spin.YELLOW in face._prefix()
                 and spin.ICON_WAIT not in face._prefix())

    face.stop(True)
    after_stop = live.getvalue()
    added_stop = after_stop[len(after_busy):]
    # tick=10 guarantees the background thread never fires in this test's
    # lifetime, so the bar's frame is still 0 throughout.
    report.check('stop() repaints the same way - one rewrite, back to '
                 'waiting and green',
                 added_stop == spin.SAVE + (spin.UP % 1) + '\r'
                 + face._prefix() + spin.RESTORE,
                 ascii(added_stop))
    report.check('and the rewritten prefix carries the waiting icon and '
                 'green again',
                 spin.ICON_WAIT in face._prefix()
                 and spin.GREEN in face._prefix())

    # A live session left the bar frozen on '/' or '-' in scrollback: stop()
    # reset the icon and colour but not the frame the ticker had drifted to
    # while the operator was still typing the question.
    drifted = Tty()
    mid_spin = spin.prompt(text, drifted, tick=10, ok=True)
    mid_spin.frame = 2       # as if the bar had ticked to '-' before stop()
    mid_spin.busy()
    mid_spin.stop(True)
    expected = '%s%s%s%s%s%s%s' % (spin.OPEN, spin.ROBOT, spin.ICON_WAIT,
                                   spin.CLOSE, spin.GREEN, text, spin.RESET)
    report.check('stop() puts a state icon back, not whatever frame the '
                 'ticker had drifted to',
                 mid_spin._prefix() == expected, ascii(mid_spin._prefix()))

    same_row = Tty()
    still_waiting = spin.prompt(text, same_row, tick=10, ok=True)
    before2 = same_row.getvalue()
    still_waiting.stop(False)          # never went busy() - still row 0
    added2 = same_row.getvalue()[len(before2):]
    report.check('stopping before busy() repaints this row, not one up - '
                 'no UP sequence at all',
                 added2 == spin.SAVE + '\r' + still_waiting._prefix()
                 + spin.RESTORE,
                 ascii(added2))

    # ---- "one row up" is recomputed as _trace() prints, not fixed at busy() -
    # A tick once landed inside a channel table mid-print.
    busy_screen = Tty()
    drifting = spin.prompt(text, busy_screen, tick=10, ok=True)
    drifting.busy()
    report.check('right after busy(), before anything else prints, up is '
                 'exactly one row',
                 drifting.rows_up + drifting.out.lines == 1)
    # Chat.out is repointed at face.out for exactly this reason - whatever
    # _trace() or the final answer prints goes through the same counter.
    drifting.out.write('0  PhaseU  diff    899.2  +0.0906V\n')
    drifting.out.write('1  PhaseV  diff  -8672.5  -0.8734V\n'
                       '2  PhaseW  diff    -65.3  -0.0066V\n')
    report.check('the tracked stream counts every newline written through '
                 'it, from any number of separate writes',
                 drifting.out.lines == 3)
    before3 = busy_screen.getvalue()
    drifting.stop(True)
    added3 = busy_screen.getvalue()[len(before3):]
    report.check("stop() climbs 1 (Enter) + 3 (what printed since) = 4 "
                 'rows, not the 1 it would have used before this fix',
                 added3 == spin.SAVE + (spin.UP % 4) + '\r'
                 + drifting._prefix() + spin.RESTORE,
                 ascii(added3))

    # ---- it actually ticks on a real thread when the stream is a terminal -
    ticking = Tty()
    live_face = spin.prompt(text, ticking, tick=0.01, ok=True)
    clock.sleep(0.08)
    live_face.stop(True)
    report.check('a real terminal gets more than the first frame - it ticks',
                 ticking.getvalue().count(spin.SAVE) >= 3,
                 '%d repaints' % ticking.getvalue().count(spin.SAVE))

    # ---- a shared lock keeps a tick and a trace print from interleaving ---
    # Chat._trace() output while the bar ticks for the busy phase is the race
    # this lock is for: proved by holding it and showing a tick cannot pass,
    # not by timing a race.
    shared = threading.RLock()
    locked = Tty()
    guarded = spin.prompt(text, locked, tick=0.01, ok=True, lock=shared)
    report.check('the caller-supplied lock is the one actually used',
                 guarded.lock is shared)

    before_lock = locked.getvalue()
    shared.acquire()
    try:
        clock.sleep(0.05)          # several tick intervals, all held off
        report.check('a tick blocks on the shared lock instead of racing '
                     'past it',
                     locked.getvalue() == before_lock)
    finally:
        shared.release()
    clock.sleep(0.05)
    guarded.stop(True)
    report.check('and ticking resumes once the lock is free again',
                 locked.getvalue() != before_lock)

    # ---- _Tracked's own lock protects a caller who never wraps their write
    # The prompt group once spliced into an answer mid-sentence:
    # print(answer, file=face.out) takes no lock, so nothing stopped a tick
    # writing at the same time.
    in_first = threading.Event()
    let_go = threading.Event()

    class SlowReal:
        def __init__(self):
            self.log = []

        def write(self, text):
            self.log.append(('start', text))
            if text == 'FIRST':
                in_first.set()
                let_go.wait(2.0)
            self.log.append(('end', text))

        def flush(self):
            pass

        def isatty(self):
            return True
        encoding = 'utf-8'

    slow_real = SlowReal()
    tracked = spin._Tracked(slow_real, threading.RLock())

    first = threading.Thread(target=lambda: tracked.write('FIRST'))
    first.start()
    in_first.wait(2.0)                 # first is now inside its write()

    second_done = []
    second = threading.Thread(
        target=lambda: (tracked.write('SECOND'), second_done.append(True)))
    second.start()
    clock.sleep(0.02)                  # FIRST is held until let_go is set

    report.check("a second write through _Tracked - unguarded by the "
                 "caller, exactly how print(answer, file=face.out) is - "
                 "waits for the first one's write() call to finish, not "
                 'just start',
                 not second_done and slow_real.log == [('start', 'FIRST')],
                 slow_real.log)
    let_go.set()
    first.join()
    second.join()
    report.check('and completes cleanly once the first is done, never '
                 'interleaved',
                 slow_real.log == [('start', 'FIRST'), ('end', 'FIRST'),
                                   ('start', 'SECOND'), ('end', 'SECOND')],
                 slow_real.log)

    report.check('the robot and the two resting icons are real emoji, not '
                 'look-alike runs of ASCII, and need no variation selector '
                 'to render in colour - unlike the pause mark and the '
                 'warning sign that each sat here before',
                 spin.ROBOT == '\U0001F916'
                 and spin.ICON_WAIT == '\U0001F4A4'
                 and spin.ICON_ERROR == '\u274c'
                 and len(spin.ICON_WAIT) == len(spin.ICON_ERROR) == 1)
    # No selector anywhere: a forced-colour glyph can sit at a different
    # advance width than a native one, which reads as uneven spacing beside the
    # others.
    report.check('no glyph here is forced into colour with a selector',
                 not any(chr(0xFE0F) in g for g in
                         (spin.ROBOT, spin.ICON_WAIT, spin.ICON_ERROR)
                         + spin.SPIN))
    report.check('none of that matters for positioning any more - every '
                 'repaint rewrites from column 1, not a computed one',
                 not hasattr(face, 'icon_column')
                 and not hasattr(face, 'bar_column'))
    report.check('every spin frame is one glyph, so the group keeps its '
                 'width while it turns',
                 all(len(f) == 1 for f in spin.SPIN)
                 and all(len(f) == 1 and ord(f) < 128
                         for f in spin.SPIN_FALLBACK))
    report.check('and the turning frames are the same kind of glyph as the '
                 'icon they replace - no width step mid-tick',
                 len(spin.SPIN[0]) == len(spin.ICON_WAIT))
    report.check('the guillemets are cp1252, not something else risking a '
                 'question mark of their own',
                 spin.OPEN.encode('cp1252') == b'\xab'
                 and spin.CLOSE.encode('cp1252') == b'\xbb')

    class Cp1252(io.StringIO):
        encoding = 'cp1252'

    report.check("this bench's own console cannot hold the robot/icons "
                 '- they get ASCII, not a question mark',
                 not spin._capable(Cp1252()))
    report.check('but it can hold the guillemets on their own - a real '
                 'frame around ASCII bookends, not pipes just because the '
                 'robot cannot render',
                 spin._brackets_capable(Cp1252()))

    class Ascii(Cp1252):
        encoding = 'ascii'

    report.check('and the same fallback covers a plain ASCII stream too',
                 not spin._capable(Ascii())
                 and not spin._brackets_capable(Ascii()))
    report.check('a genuinely Unicode-capable stream is the real thing',
                 spin._capable(Tty()) and spin._brackets_capable(Tty()))

    cp1252_face = spin.prompt(text, Cp1252(), tick=10)
    report.check('cp1252 gets real guillemets around ASCII bookends, not '
                 'plain pipes',
                 cp1252_face.open == spin.OPEN
                 and cp1252_face.close == spin.CLOSE
                 and cp1252_face.robot == spin.ROBOT_FALLBACK,
                 ascii(cp1252_face._prefix()))
    cp1252_face.stop(True)

    # A pipe has no cursor to save: one static prompt, no escapes, no thread -
    # busy()/stop() change state but paint nothing further.
    piped = io.StringIO()
    quiet = spin.prompt(text, piped, tick=10)
    before_pipe = piped.getvalue()
    quiet.busy()
    quiet.stop(False)
    report.check('a redirected prompt is static and escape-free',
                 before_pipe == '%s%s%s%s%s%s%s>'
                 % (spin.OPEN_FALLBACK, spin.ROBOT_FALLBACK,
                    spin.ICON_WAIT_FALLBACK, spin.CLOSE_FALLBACK,
                    spin.GREEN, text, spin.RESET),
                 repr(before_pipe))
    report.check('and busy()/stop() on a redirected stream paint nothing '
                 'further',
                 piped.getvalue() == before_pipe)
    report.check('no background thread was even started for it',
                 quiet.thread is None)

ROSTER = (
    (test_prompt, ('prompt', 'tools')),
    (test_policy, ('prompt', 'board')),
    (test_identity, ('prompt',)),
    (test_context_budget, ('prompt',)),
    (test_intent, ('prompt', 'tools')),
)


if __name__ == '__main__':
    sys.exit(run_file(ROSTER))
