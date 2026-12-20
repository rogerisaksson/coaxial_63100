#!/usr/bin/env python3
"""The terminal's install page: a box in the front page's middle offers INSTALL; setup seen as it runs.

    ./system_terminal.sh   .\\system_terminal.ps1        # opens it on a machine with nothing laid
    ./setup.sh --page      .\\setup.ps1 -Page            # opens it

INSTALL runs this system's setup - setup.sh or setup.ps1, for what the terminal runs on: the packages, the compiler and
the C cores, the firmware's toolchain and its images, Renode - and the box opens into what it lays (tools/setup/
pictures.py): all that is laid now, side by side, each a row with its bar, its time and its program's last words; the
whole list under its heads; all of it kept in LOG. Setup whole, the terminal opens; else what is left is said, to be
tried again or passed by. Standard library alone, on the python the machine has or the one the shells fetched before
this, under a panel in the box's place (--go: the yes given there, the first frame drawn over it).
"""
import argparse
import json
import os
import queue
import subprocess
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
from tools import REPO  # noqa: E402 - the standard library's alone, as this runs before .venv
from tools.setup import pictures, ran, rolling, said, system  # noqa: E402
from tools.setup.console import WINDOWS, Screen, Sheet, interactive, size  # noqa: E402

#: The front page's entries, kept (tools/setup/front.py writes them); setup's words, all of them.
FRONT, LOG = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'front.json'), os.path.join(ran.KEPT, 'install.log')
#: This system's setup, for what the terminal runs on: not the language model, the gate in containers, ST's own tools.
SETUPS = {
    True: ('powershell', '-NoProfile', '-ExecutionPolicy', 'Bypass', '-File', os.path.join(REPO, 'setup.ps1'), '-Yes',
           '-NoPull', '-SkipOllama', '-SkipLinux', '-SkipCubeMX', '-SkipCubeIDE', '-SkipDriver'),
    False: ('bash', os.path.join(REPO, 'setup.sh'), '--yes', '--firmware'),
}
#: What keeps setup's programs from colours and their words from waiting.
PLAINLY = {'PYTHONUTF8': '1', 'PYTHONUNBUFFERED': '1', 'NO_COLOR': '1'}
#: What the page says by hand where no one is there.
BY_HAND = 'nothing laid here yet: run %s' % ('.\\setup.ps1' if WINDOWS else './setup.sh')
#: A frame while setup runs and while the page waits for a key, s; how long a finished setup is shown before the
#: terminal opens, s.
FRAME_S, IDLE_S, SHOWN_S = 0.05, 0.25, 2.5
#: The page's answers: the terminal may open, or it was left.
OPENED, QUIT = 0, 1
#: The band's words while setup runs; the foot's keys while it does, and where it left something.
SETTING_UP = 'SETTING UP'
LIST, AGAIN = ('UP DOWN', 'THE LIST'), (('R', 'AGAIN'), ('ENTER', 'THE TERMINAL AS IT IS'), ('UP DOWN', 'THE LIST'), ('Q', 'EXIT'))


def entries():
    """[[key, name, kana, what]] of the front page, kept."""
    with open(FRONT, encoding='utf-8') as f:
        return json.load(f)['entries']


class Setup:
    """This system's setup run beside the page: its words by the line as they come, all of them kept in LOG."""

    def __init__(self, argv):
        self.lines: queue.SimpleQueue = queue.SimpleQueue()
        self.code: int | None = None
        # on Windows a console of its own, unseen: a program of setup's that writes to the console writes past the page
        self.run = subprocess.Popen(argv, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                    cwd=REPO, env=dict(os.environ, **PLAINLY), text=True, encoding='utf-8', errors='replace',
                                    creationflags=subprocess.CREATE_NO_WINDOW if sys.platform == 'win32' else 0)
        os.makedirs(ran.KEPT, exist_ok=True)
        threading.Thread(target=self._read, name='setup-words', daemon=True).start()

    def _read(self):
        """Every line passed on and kept till the setup ends."""
        assert self.run.stdout is not None
        with open(LOG, 'w', encoding='utf-8') as log, self.run.stdout as words:
            for line in words:
                log.write(line)
                log.flush()
                self.lines.put((line, time.monotonic()))
        self.code = self.run.wait()

    def told(self, roll):
        """What was said since the last look told to the list `roll`; whether the setup still runs."""
        runs = self.code is None
        while not self.lines.empty():
            roll.told(*self.lines.get())
        return runs

    def close(self):
        """The setup and all it started ended."""
        ran.stopped(self.run)


def allowed(screen):
    """An administrator's yes asked on the plain terminal before the page covers it, where the system's packages want
    one: whether it was given, or is not needed."""
    if WINDOWS:
        return True
    system.on_path()
    needs = system.TERMINAL + system.FIRMWARE
    if system.granted(needs):
        return True
    with screen.aside():
        return system.allowed(needs)


def _sheet():
    """A clean sheet of the terminal's size, its last row left free."""
    cols, rows = size()
    return Sheet(cols, rows - 1)


def asked(screen, listed):
    """INSTALL or QUIT, asked in the box till one is chosen: whether to install."""
    picked = 0
    while True:
        sheet = _sheet()
        pictures.backdrop(sheet, listed, 'NOTHING LAID HERE YET', ('UP DOWN', 'NAVIGATE'), ('ENTER', 'SELECT'),
                          ('I', 'INSTALL'), ('Q', 'EXIT'))
        pictures.offered(sheet, picked)
        screen.draw(sheet)
        for key in screen.keys(IDLE_S):
            if key in ('up', 'down'):
                picked = 1 - picked
            elif key == 'i' or (key == 'enter' and picked == 0):
                return True
            elif key in ('q', 'escape', 'stop', 'enter'):
                return False


def _scrolled(back, key, step, most):
    """How far back the list is looked at after `key`: rows up from the one being laid, `step` of them a page."""
    return max(0, min(most, back + {'up': 1, 'down': -1, 'page up': step, 'page down': -step}.get(key, 0)))


def _watched(screen, listed, setup, roll, began):
    """`setup`'s list rolling to its end: whether it came there - not where Q was pressed twice."""
    back, leaving, runs = 0, False, True
    while runs:
        runs, now, sheet = setup.told(roll), time.monotonic(), _sheet()
        pictures.backdrop(sheet, listed, SETTING_UP, *([('Q AGAIN', 'STOP THE SETUP')] if leaving else [LIST, ('Q', 'STOP')]))
        pictures.watched(sheet, roll, began, now, back=back)
        screen.draw(sheet)
        for key in screen.keys(FRAME_S) if runs else ():
            ends = key in ('q', 'stop')
            if ends and leaving:
                return False
            leaving, back = ends, _scrolled(back, key, sheet.rows // 2, len(roll.listed()))
    return True


def installed(screen, listed):
    """The setup run, its list rolling: (its code, None where stopped; the list; when it began)."""
    roll, began = rolling.Rolling(), time.monotonic()
    setup = Setup(SETUPS[WINDOWS])
    try:
        whole = _watched(screen, listed, setup, roll, began)
    finally:
        setup.close()
    roll.ended()
    return setup.code if whole else None, roll, began


def _left(roll):
    """What setup left to do as rows at the list's end, and where all it said is."""
    for state, what in [*((said.MANUAL, what) for what in roll.left), (said.NOTE, 'all it said: ' + os.path.relpath(LOG, REPO))]:
        row = rolling.Row(what, 'to do')
        row.state = state
        roll.rows.append(row)


def told(screen, listed, code, roll, began):
    """The setup's end shown: 'open' where it left nothing - after SHOWN_S, or a key - or ENTER passes by what it left,
    'again' at R, 'quit' at Q."""
    whole, ended, back = code == 0, time.monotonic(), 0
    if not whole:
        _left(roll)
    while not whole or time.monotonic() - ended < SHOWN_S:
        sheet = _sheet()
        pictures.backdrop(sheet, listed, SETTING_UP, *([('READY', 'THE TERMINAL OPENS')] if whole else AGAIN))
        pictures.watched(sheet, roll, began, time.monotonic(), back=back, until=ended,
                         title='READY' if whole else 'NOT WHOLE', tint=pictures.GREEN if whole else pictures.RED)
        screen.draw(sheet)
        for key in screen.keys(IDLE_S):
            if key == 'enter':
                return 'open'
            if key in ('q', 'escape', 'stop'):
                return 'quit'
            if key == 'r' and not whole:
                return 'again'
            back = _scrolled(back, key, sheet.rows // 2, len(roll.listed()))
    return 'open'


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').split('\n', 1)[0])
    parser.add_argument('--go', action='store_true', help='INSTALL already chosen, on the picture setup showed')
    args = parser.parse_args(argv)
    if not interactive():
        print(BY_HAND, file=sys.stderr)
        return QUIT
    listed, go = entries(), args.go
    with Screen(cleared=not go) as screen:
        while go or asked(screen, listed):
            go = False
            if not allowed(screen):
                continue
            code, roll, began = installed(screen, listed)
            answer = 'quit' if code is None else told(screen, listed, code, roll, began)
            if answer == 'open':
                return OPENED
            if answer == 'quit':
                return QUIT
            go = True
    return QUIT


if __name__ == '__main__':
    sys.exit(main())
