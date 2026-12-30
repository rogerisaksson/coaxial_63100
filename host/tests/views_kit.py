"""The views suites' kit: the report, the pages under terminal/views/, a page run for two frames."""
import os
import subprocess
import sys

if os.environ.get('TERM', '').lower() in ('dumb', 'unknown'):
    os.environ['TERM'] = 'xterm-256color'


HERE = os.path.dirname(os.path.abspath(__file__))


HOST = os.path.dirname(HERE)


#: Every view, with the flags its two-frame run needs. Read off terminal/views/
#: rather than hardcoded where possible - a new show_*.py joins by existing.
EXTRA = {
    'show_session.py': [],
    'menu.py': [],
    'show_capture.py': [],
    'show_desk.py': [],
    'show_gate_drivers.py': [],
    'show_orientation.py': ['--width', '72', '--height', '14'],
    'show_angle.py': ['--scales'],
    'show_thermal_observer.py': [],
    'show_rotor_observer.py': [],
}


class Report:
    def __init__(self):
        self.passed = self.failed = self.skipped = 0

    def check(self, name, ok, detail=''):
        self.passed += bool(ok)
        self.failed += (not ok)
        print('  %s  %-58s %s' % ('PASS' if ok else 'FAIL', name, detail))

    def skip(self, name, why):
        self.skipped += 1
        print('  SKIP  %-58s %s' % (name, why))


def views():
    """The views under terminal/views/, plus the session and the front page."""
    got = sorted(name for name in os.listdir(os.path.join(HOST, 'terminal', 'views'))
                 if name.startswith('show_') and name.endswith('.py'))
    return ['show_session.py', 'menu.py'] + got


#: A view gets this long to draw its two frames and exit, by hand; in a relay's job what is left of the job's limit,
#: the host's measured pace's (`view_s`): on a loaded desk menu.py drew nothing in 120 s, its suite crashed.
VIEW_TIMEOUT = 120
#: What a view draws that a tree builds once and keeps (`.cache`), built before the view is timed, and how long that
#: may take, s: VIEW_TIMEOUT guards against a view that hangs, not against a fresh tree's first CAD build of the
#: robot's mechanism (`coaxial.graphics.mecha_coax.meshes`) - past 240 s on a cold tree, the view 11 s after it.
WARM, WARM_TIMEOUT = {'show_humanoid.py': 'from coaxial.graphics import mecha_coax; mecha_coax.meshes()',
                      'show_heliquad.py': 'from coaxial.graphics import heliquad; heliquad.warm_meshes()'}, 1800


#: A view out of time says this many of its last lines.
LAST_WORDS = 120


def run_view(name):
    """One view run against the stand-in for two frames; its whole process
    tree killed at the timeout - a view's crew workers held the captured
    pipe otherwise, and the suite sat on it -, its last words and its
    processes' stacks said first (`tools.dev.runner.run_captured`)."""
    from tools.dev.runner import run_captured
    if name in WARM:                                     # what it keeps, built first, out of its timeout
        subprocess.run([sys.executable, '-X', 'utf8', '-c', WARM[name]], cwd=HOST, capture_output=True,
                       timeout=view_s(WARM_TIMEOUT), check=False)
    where, limit = 'terminal' if name == 'menu.py' else os.path.join('terminal', 'views'), view_s()
    done = run_captured(
        [sys.executable, '-X', 'utf8', os.path.join(where, name),
         '--simulated', '--frames', '2'] + EXTRA.get(name, []),
        limit, cwd=HOST)
    if done.returncode is None:
        said = [line.rstrip() for line in ansi_plain(done.stdout + '\n' + done.stderr).splitlines() if line.strip()]
        print('\n'.join(['  %s out of time, its last words:' % name] + said[-LAST_WORDS:]))
        raise subprocess.TimeoutExpired(name, limit or 0.0)
    return done


def view_s(seconds=VIEW_TIMEOUT):
    """s a view's process may take: `seconds` by hand, what is left of the relay's limit in its job, None where the
    relay sets none (`job_limit.left`)."""
    from tools.dev.job_limit import left
    return left(seconds)


def rows_of(owner, width, height, kind):
    """Which rows of a rendered drawing carry `kind`."""
    return [row for row in range(height)
            if any(owner[row][col] == kind for col in range(width))]


def ansi_plain(text):
    """`text` without its colour escapes."""
    import re
    return re.sub(r'\x1b\[[0-9;]*m', '', text)


def looked_round(scanner, now):
    """`scanner` shown what the robot's eyes' view holds (`VisionScanner.seen`) turned a full turn where `now`
    has it."""
    import math
    from terminal.views.scanner import ACROSS
    for k in range(int(math.ceil(math.tau / ACROSS))):
        scanner.identified(dict(now, heading=k * ACROSS))


def typed(pad, keys, state, now=None):
    """`keys` typed on a page one a frame (`bindings.act_on`), each two `bindings.REPEAT_S` after
    the one before - a press, not its repeat, within `console_reads.HOLD_WINDOW_S` of it -, from `now`,
    else on from the page's last press: where the page leaves, the first of them, or None."""
    from terminal.ui import bindings
    step = 2 * bindings.REPEAT_S
    start = state.get('_last_action_key', (None, 0.0))[1] + step if now is None else now
    acted = [bindings.act_on(pad, [key], state, start + k * step)[0] for k, key in enumerate(keys)]
    return next((leaving for leaving in acted if leaving is not None), None)


#: The entry `front_cut` has the cursor on.
FRONT_PICK = 1


def front_cut(sizes):
    """What the front page leaves out of its list, the help down and up: (width, height, up, the words) each."""
    import io
    import time
    import types
    from unittest import mock

    from rich.console import Console
    from terminal import menu, menu_roster, stand
    from terminal.ui import taskbar
    from terminal.ui.theme import THEME

    def said(width, height, up):
        out = io.StringIO()
        page = Console(file=out, width=width, height=height, theme=THEME, legacy_windows=False)
        with mock.patch.object(taskbar, 'helped', lambda _now: up):
            page.print(menu.compose('sim', FRONT_PICK, stand.fresh(time.monotonic()), simulated=True,
                                    size=types.SimpleNamespace(width=width, height=height)), height=height)
        return out.getvalue()

    # the picked row's name is decoded letter by letter, so the others' are read
    words = [entry[1] for at, entry in enumerate(menu_roster.ENTRIES) if at != FRONT_PICK] + ['LEAVE THE TERMINAL']
    return [(width, height, up, word) for width, height in sizes for up in (False, True)
            for text in (said(width, height, up),) for word in words if word not in text]
