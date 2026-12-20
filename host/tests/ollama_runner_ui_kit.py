"""Host capability pick, diff-subject picker and terminal mouse-mode checks."""
import json
import os

from ollama_support import TAGS, _test_capability


def test_capability(report):
    """Picked from cores, RAM and VRAM - not from whoever cloned the repo."""
    from coaxial_ollama import capability as cap

    # This bench itself runs with COAXIAL_VRAM_RESERVE_GB set - see MODELS.md's
    # own `-Reserve 8` example - so a test that leaves the real environment in
    # place fails every unoverridden assertion below on the exact host these
    # docs were measured on.
    had_override = cap.RESERVE_ENV in os.environ
    saved_override = os.environ.pop(cap.RESERVE_ENV, None)
    try:
        _test_capability(report, cap)
    finally:
        if had_override and saved_override is not None:
            os.environ[cap.RESERVE_ENV] = saved_override


def test_picker(r):
    """tools/dev/pick_tests.py - the model picks subjects, this checks the
    frame.
    """
    from tools.dev import pick_tests

    r.check('the catalogue the model is shown is the one the tests carry',
            pick_tests.TAGS is TAGS, repr(sorted(pick_tests.TAGS)))

    j = json.dumps
    # A suite name the picker will recognise.
    one = ['test_ollama_render.py']

    def reply(**kw):
        kw.setdefault('suites', one)
        return j(kw)

    for name, text, want, note in (
            ('two known tags', reply(tags=['render', 'reply'], why='x'),
             ['render', 'reply'], None),
            ('one unknown, kept and reported',
             reply(tags=['render', 'nosuch']), ['render'], 'dropped'),
            ('all unknown', reply(tags=['nosuch']), [], None),
            ('every subject is the same as none',
             reply(tags=sorted(TAGS)), [], None),
    ):
        plan, why = pick_tests.parse(text)
        r.check('parse: %s -> %s' % (name, want if want else 'no narrowing'),
                plan is not None and plan.tags == want
                and (note is None or note in why),
                'got %r' % (plan and plan.tags,))

    for name, text, note in (
            ('not JSON at all', 'sure, I would run the render tests',
             'not the JSON'),
            ('no suite named', j({'tags': ['render']}), 'no suite'),
            ('a suite this repository does not have',
             j({'suites': ['test_nope.py']}), 'no suite'),
    ):
        plan, why = pick_tests.parse(text)
        r.check('parse: %s -> run everything' % name,
                plan is None and note in why, 'got %r / %r' % (plan, why))

    # Case and whitespace: a model that answers "Render" has still answered.
    plan, _ = pick_tests.parse(reply(tags=[' Render ', 'REPLY']))
    r.check('parse: a tag is a tag whatever its case or padding',
            plan.tags == ['render', 'reply'], repr(plan.tags))
    r.check('and the suite list comes back as named files',
            plan.suites == one, repr(plan.suites))
    r.check('a live section outside the catalogue falls back to all',
            pick_tests.parse(reply(live='sideways'))[0].live == 'all')
    r.check('and "none" is a real answer, not a missing one',
            pick_tests.parse(reply(live='none'))[0].live == 'none')

    long = ('diff --git a/host/coaxial_ollama/replies.py b/x\n'
            + 'x' * 9000 + '\ndiff --git a/host/tests/test_ollama.py b/y\n')
    cut = pick_tests.clip(long, 200)
    r.check('clip keeps the head, where the file names are',
            cut.startswith('diff --git a/host/coaxial_ollama/replies.py')
            and 'more characters of diff' in cut and len(cut) < 300)
    r.check('a diff that fits is passed through untouched',
            pick_tests.clip('short', 200) == 'short')

    # No ollama, no answer, no narrowing.
    def explode(*a, **k):
        raise OSError('connection refused')
    real_client = pick_tests.clientmod.Ollama
    pick_tests.clientmod.Ollama = explode
    real_diff = pick_tests.diff_text
    pick_tests.diff_text = lambda against='HEAD': (
        'diff --git a/host/coaxial_ollama/replies.py b/x\n+edited\n')
    try:
        plan, why = pick_tests.pick(against='HEAD')
    finally:
        pick_tests.diff_text = real_diff
        pick_tests.clientmod.Ollama = real_client
    r.check('ollama unreachable runs everything, and says why',
            plan is None and 'connection refused' in why, repr(why))


def test_the_terminal_keeps_the_mouse(r):
    """A view does not report the mouse until it is asked to."""
    from terminal.ui.console import Keys, SELECT_KEYS

    keys = Keys(console=False, mouse=True)
    r.check('a view starts without the mouse', not keys.holding())
    r.check('and with no terminal it never takes it',
            keys.grab(True) is False and not keys.holding())

    keys.mouse = True                   # no terminal to drive, the state only
    r.check('asked, it takes it', keys.grab(True) and keys.holding())
    r.check('and asked again, gives it straight back',
            not keys.grab(False) and not keys.holding())

    # The key is swallowed, never handed to a view: no view binds it, and one
    # that did would fight the terminal for the same gesture.
    r.check('F is the key, and C is left to the views that bind it',
            'f' in SELECT_KEYS and 'F' in SELECT_KEYS
            and 'c' not in SELECT_KEYS)

    # The wheel is not the only way in.
    from terminal.ui import bindings
    from terminal.views import show_render
    view = {'zoom': 1.0, 'q': None, 'spin': False}
    bindings.act_on(show_render.PAD, ['+'], view)
    r.check('the render view zooms on a key', view['zoom'] > 1.0,
            '%.3f' % view['zoom'])
    bindings.act_on(show_render.PAD, ['-', '-'], view)
    r.check('and back out again', view['zoom'] < 1.0, '%.3f' % view['zoom'])


def test_mouse(r):
    """The wheel and the right-drag, out of a terminal's own reports."""
    from terminal.ui import console, console_mouse

    keys = console.Keys(console=True, mouse=True)

    # What the caller does with the number, not the sign of the number: it
    # scales zoom by 1 + this, and a bigger zoom stands closer.
    def after(report, zoom=1.0):
        keys._buffer = report
        return zoom * (1.0 + keys.poll()[1])

    r.check('a wheel notch up comes nearer',
            after(chr(27) + '[<64;10;10M') > 1.0,
            '%.3f' % after(chr(27) + '[<64;10;10M'))
    r.check('and down goes further',
            after(chr(27) + '[<65;10;10M') < 1.0,
            '%.3f' % after(chr(27) + '[<65;10;10M'))

    # One frame's worth of reports is one change: twenty drag reports applied
    # one at a time would move twenty frames behind the hand.
    keys._buffer = (chr(27) + '[<2;5;20M' + chr(27) + '[<34;5;23M'
                    + chr(27) + '[<34;5;26M')
    leave, zoom = keys.poll()
    r.check('a right-drag pulled down backs away, and adds up over the '
            'frame it arrived in',
            leave is None and abs(zoom + 6 * console_mouse.DRAG_STEP) < 1e-9,
            '%.3f over 6 rows' % zoom)

    keys._buffer = chr(27) + '[<2;5;26m' + chr(27) + '[<34;5;40M'
    r.check('and stops when the button is let go', keys.poll()[1] == 0.0)

    # A key arriving in the same read as a mouse report must survive it.
    keys._buffer = chr(27) + '[<64;1;1M' + 'q'
    r.check('a keystroke mixed in with mouse reports is not eaten',
            keys.poll()[0] == 'quit')

    # Held one poll on purpose: the same tail twice is a real lone ESC, once is
    # maybe the front of a split arrow or mouse report.
    keys._buffer = chr(27)
    held = keys.poll()[0]
    r.check('and a bare ESC is still the menu, one poll late, not a '
            'half-read report', held is None and keys.poll()[0] == 'menu')

    r.check('a view with no terminal reads no mouse at all',
            console.Keys(console=False, mouse=True).poll() == (None, 0.0))

    # A Windows console hands mouse movement over as MOUSE_EVENT records, which
    # msvcrt never shows the program.
    was = console.LINE_INPUT | console.ECHO_INPUT | console.QUICK_EDIT
    now = console.console_mode(was)
    r.check('a mouse view asks the console for VT input and takes the mouse',
            now & console.VT_INPUT and now & console.MOUSE_INPUT
            and now & console.EXTENDED_FLAGS, '0x%04X -> 0x%04X' % (was, now))
    r.check('and gives up quick-edit, line mode and echo to get it',
            not (now & (console.QUICK_EDIT | console.LINE_INPUT
                        | console.ECHO_INPUT)))
