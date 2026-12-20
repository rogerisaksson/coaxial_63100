#!/usr/bin/env python3
"""The terminal's install page: the front page greyed, INSTALL alone to choose, its list rolling.

    ./system_terminal.sh   .\\system_terminal.ps1        # opens it on a machine with nothing laid
    ./setup.sh --page      .\\setup.ps1 -Page            # opens it

The front page's own entries stand greyed behind (tools/setup/front.json). INSTALL runs this system's setup -
setup.sh or setup.ps1, for what the terminal runs on: the packages, the compiler and the C cores, the firmware's
toolchain and its images, Renode - and rolls its report down over them as it comes: what is there, what is being laid
and for how long, what failed and why, the running program's last words under it, all of them kept in LOG. Setup whole,
the terminal opens; else what is left is said, to be tried again or passed by. Standard library alone, on the python
the setup found or laid.
"""
import argparse
import json
import os
import queue
import shutil
import subprocess
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
from tools import REPO  # noqa: E402 - the standard library's alone, as this runs before .venv
from tools.setup import ran, rolling, said  # noqa: E402
from tools.setup.console import WINDOWS, Screen, Sheet, interactive, size  # noqa: E402

#: The front page's entries, kept (tools/setup/front.py writes them); setup's words, all of them.
FRONT, LOG = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'front.json'), os.path.join(ran.KEPT, 'install.log')
#: This system's setup, for what the terminal runs on: not the language model, the gate in containers, ST's own tools.
SETUPS = {
    True: ('powershell', '-NoProfile', '-ExecutionPolicy', 'Bypass', '-File', os.path.join(REPO, 'setup.ps1'), '-Yes',
           '-NoPull', '-SkipOllama', '-SkipLinux', '-SkipCubeMX', '-SkipCubeIDE', '-SkipDriver'),
    False: ('bash', os.path.join(REPO, 'setup.sh'), '--yes', '--firmware'),
}
#: The front page's colours (terminal/ui/theme.py): greyed, a label, a frame, a title, what is lit, what is lit behind.
GREY, LABEL, FRAME, TITLE, LIT, BAND = '38;5;239', '38;5;66', '38;5;66', '1;38;5;44', '1;38;5;214', '1;38;5;51;48;5;23'
#: What keeps setup's programs from colours and their words from waiting.
PLAINLY = {'PYTHONUTF8': '1', 'PYTHONUNBUFFERED': '1', 'NO_COLOR': '1'}
#: A row's mark and its colour, by its state; the running one's spins.
MARKS = {said.OK: ('✓', LABEL), said.DONE: ('✓', '1;38;5;42'), said.FAILED: ('✗', '1;38;5;196'),
         said.MANUAL: ('!', '38;5;214'), said.NOTE: ('·', LABEL), rolling.WAITS: ('○', '38;5;184'),
         rolling.RUNS: ('', '1;38;5;51'), rolling.LEFT: ('–', '38;5;184')}
SPIN, SPIN_HZ = '⠋⠙⠹⠸⠼⠴⠦⠧⠇⠏', 10.0
#: The page's widest, cells; the list's margin in the page; the cells a name takes in the front page's list, its kana,
#: a row's name in the rolling one, its time.
WIDEST, MARGIN, NAME_W, KANA_W, ROW_W, TIME_W = 150, 3, 24, 13, 28, 8
#: Where the masthead's words stand, cells; what the page says by hand where no one is there.
MAST_AT, BY_HAND = (1, 16, 25), 'nothing laid here yet: run %s' % ('.\\setup.ps1' if WINDOWS else './setup.sh')
#: How fast the list rolls out, rows a second; a frame while setup runs and while the page waits for a key, s; how long
#: a finished setup is shown before the terminal opens, s.
ROLLED_HZ, FRAME_S, IDLE_S, SHOWN_S = 60.0, 0.05, 0.25, 2.5
#: The rows over the list on the page: the masthead, the frame, INSTALL.
OVER = 3
#: The page's answers: the terminal may open, or it was left.
OPENED, QUIT = 0, 1
MINUTE_S = 60


def entries():
    """[[key, name, kana, what]] of the front page, kept."""
    with open(FRONT, encoding='utf-8') as f:
        return json.load(f)['entries']


def clock(seconds):
    """`seconds` as minutes and seconds."""
    return '%d:%02d' % divmod(int(seconds), MINUTE_S)


def _choice(sheet, x, y, row, picked):
    """A live choice's row, the cursor's bar on it where it is picked."""
    key, name, kana, what = row
    tint = LIT if picked else LABEL
    text = '%s  %s%s%s' % (key, name.ljust(NAME_W), kana.ljust(KANA_W), what)
    if picked:
        sheet.put(x, y, '⢸ ' + text.ljust(sheet.cols - 2 * x - 2), BAND)
        sheet.put(x + 2, y, text, BAND)
        return
    sheet.put(x + 2, y, text, tint)


INSTALL = ('I', 'INSTALL', 'ｲﾝｽﾄｰﾙ', 'WHAT THE TERMINAL RUNS ON')
LEAVE = ('Q', 'QUIT', 'ｼｭｳﾘｮｳ', 'LEAVE IT AS IT IS')


def backdrop(sheet, listed, picked, keys):
    """The front page as it stands behind: its entries greyed, INSTALL and QUIT alone lit, the `keys` at its foot."""
    mast = (('COAXIAL 63100', TITLE), ('ｺｱｷｼｬﾙ', LABEL),
            ('NOTHING LAID HERE YET' if picked is not None else 'SETTING UP', '38;5;184'))
    for x, (text, tint) in zip(MAST_AT, mast):
        sheet.put(x, 0, text, tint)
    sheet.box(0, 1, sheet.cols, sheet.rows - 2, title='MAIN TERMINAL ACCESS', tint=FRAME, lit=TITLE)
    _choice(sheet, MARGIN, 2, INSTALL, picked == 0)
    room = sheet.rows - OVER - 4
    for k, (key, name, kana, what) in enumerate(listed[:room]):
        sheet.put(MARGIN + 2, OVER + k, '%s  %s%s%s' % (key, name.ljust(NAME_W), kana.ljust(KANA_W), what), GREY)
        sheet.put(sheet.cols - 1, OVER + k, '┃', FRAME)
    _choice(sheet, MARGIN, sheet.rows - 3, LEAVE, picked == 1)
    for y in (2, sheet.rows - 3):
        sheet.put(sheet.cols - 1, y, '┃', FRAME)
    sheet.put(2, sheet.rows - 1, keys, LABEL)


def _line(sheet, x, y, wide, *, row, now):
    """A row of the rolling list: its mark, its name, what is said of it, how long it took or has run."""
    mark, tint = MARKS[row.state]
    if row.state == rolling.RUNS:
        mark = SPIN[int(now * SPIN_HZ) % len(SPIN)]
    quiet = row.state in (said.OK, said.NOTE)
    took = row.took if row.took is not None else now - row.began if row.state == rolling.RUNS else None
    sheet.put(x, y, mark, tint)
    sheet.put(x + 2, y, row.name[:ROW_W - 1], LABEL if quiet else tint)
    detail = row.detail[:max(0, wide - ROW_W - TIME_W - 2)]
    sheet.put(x + ROW_W + 2, y, detail, GREY if quiet else LABEL)
    if took is not None:
        sheet.put(x + wide - TIME_W, y, clock(took).rjust(TIME_W), tint)


def unrolled(sheet, roll, began, now, *, back=0, title='INSTALLING'):
    """The list over the page, rolled out from under INSTALL since `began`: the row being laid in sight, or `back` rows
    further up, the running program's last words at its foot."""
    x, wide = MARGIN, sheet.cols - 2 * MARGIN
    full = sheet.rows - OVER - 3
    tall = min(full, 2 + int((now - began) * ROLLED_HZ))
    done, wanted = roll.counted()
    sheet.box(x, OVER, wide, tall, title='%s  %d/%d  %s' % (title, done, wanted, clock(now - began)), tint=FRAME, lit=LIT)
    room = tall - 3
    if room <= 0:
        return
    lines = roll.listed()
    at = next((k for k, (_head, row) in enumerate(lines) if row is not None and row is roll.now), len(lines) - 1)
    first = max(0, min(max(0, len(lines) - room), at - room + 2 if roll.now else len(lines) - room) - back)
    for k, (head, row) in enumerate(lines[first:first + room]):
        if head is not None:
            sheet.put(x + 2, OVER + 1 + k, head.upper(), TITLE)
        else:
            _line(sheet, x + 3, OVER + 1 + k, wide - 5, row=row, now=now)
    sheet.put(x + 2, OVER + tall - 2, roll.words[:wide - 4], GREY)


def still(cols, rows, listed):
    """The page as it opens, its rows as a terminal takes them."""
    sheet = Sheet(cols, rows - 1)                       # the last row left free: its end would scroll the page
    backdrop(sheet, listed, 0, 'ENTER: INSTALL  |  Q: EXIT')
    return sheet.lines()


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
        """The setup and what it started ended."""
        if self.run.poll() is None:
            ends = ['taskkill', '/F', '/T', '/PID'] if WINDOWS else ['pkill', '-TERM', '-P']
            subprocess.run([*ends, str(self.run.pid)], capture_output=True, check=False)
            self.run.terminate()
        self.run.wait()


def allowed(screen):
    """An administrator's yes asked on the plain terminal before the page covers it, where the system's packages want
    one (sudo): whether it was given, or is not needed."""
    from tools.setup import system
    by = None if WINDOWS or not system.root() else system.manager()
    lacks = [need for need in system.TERMINAL + system.FIRMWARE if not system.stands(need)] if by else []
    named = [system.packages(need, by) for need in lacks]
    asks = by and any(names and (system.MANAGERS[by][2] or names[0].startswith('-')) for names in named)
    if not asks or shutil.which('sudo') is None or ran.asked(['sudo', '-n', 'true'])[0] == 0:
        return True
    with screen.aside():
        print('INSTALL lays system packages by %s: ' % by + ', '.join(lacks))
        return subprocess.call(['sudo', '-v']) == 0


def kept_allowed(ended):
    """An administrator's yes kept fresh while setup runs: sudo forgets it after minutes."""
    while not ended.wait(MINUTE_S):
        subprocess.run(['sudo', '-n', '-v'], capture_output=True, check=False)


def asked(screen, listed):
    """INSTALL or QUIT, asked till one is chosen: whether to install."""
    picked = 0
    while True:
        sheet = _sheet()
        backdrop(sheet, listed, picked, 'UP DOWN: NAVIGATE  |  ENTER: SELECT  |  I: INSTALL  |  Q: EXIT')
        screen.draw(sheet)
        for key in screen.keys(IDLE_S):
            if key in ('up', 'down'):
                picked = 1 - picked
            elif key == 'i' or (key == 'enter' and picked == 0):
                return True
            elif key in ('q', 'escape', 'stop', 'enter'):
                return False


def _sheet():
    """A clean sheet of the terminal's size, its last row left free."""
    cols, rows = size()
    return Sheet(min(WIDEST, cols), rows - 1)


def _scrolled(back, key, step, most):
    """How far back the list is looked at after `key`: rows up from the one being laid, `step` of them a page."""
    return max(0, min(most, back + {'up': 1, 'down': -1, 'page up': step, 'page down': -step}.get(key, 0)))


def _watched(screen, listed, setup, roll, began):
    """`setup`'s list rolling to its end: whether it came there - not where Q was pressed twice."""
    back, leaving, runs = 0, False, True
    while runs:
        runs, now, sheet = setup.told(roll), time.monotonic(), _sheet()
        backdrop(sheet, listed, None, 'Q AGAIN: STOP THE SETUP' if leaving else 'UP DOWN: THE LIST  |  Q: STOP')
        unrolled(sheet, roll, began, now, back=back)
        screen.draw(sheet)
        for key in screen.keys(FRAME_S) if runs else ():
            ends = key in ('q', 'stop')
            if ends and leaving:
                return False
            leaving, back = ends, _scrolled(back, key, sheet.rows // 2, len(roll.listed()))
    return True


def installed(screen, listed):
    """The setup run, its list rolling: (its code, None where stopped; the list; when it began)."""
    roll, began, ended = rolling.Rolling(), time.monotonic(), threading.Event()
    if not WINDOWS and shutil.which('sudo'):
        threading.Thread(target=kept_allowed, args=(ended,), name='sudo-fresh', daemon=True).start()
    setup = Setup(SETUPS[WINDOWS])
    try:
        whole = _watched(screen, listed, setup, roll, began)
    finally:
        ended.set()
        setup.close()
    roll.ended()
    return setup.code if whole else None, roll, began


def told(screen, listed, code, roll, began):
    """The setup's end shown: 'open' where it left nothing - after SHOWN_S, or a key - or ENTER passes by what it left,
    'again' at R, 'quit' at Q."""
    whole, ended, back = code == 0, time.monotonic(), 0
    if not whole:
        roll.words = 'all it said: ' + LOG
        for what in roll.left:
            row = rolling.Row('to do', said.PLAN)
            row.state, row.detail = said.MANUAL, what
            roll.rows.append(row)
    while not whole or time.monotonic() - ended < SHOWN_S:
        sheet = _sheet()
        backdrop(sheet, listed, None, 'READY - THE TERMINAL OPENS' if whole else
                 'R: AGAIN  |  ENTER: THE TERMINAL AS IT IS  |  UP DOWN: THE LIST  |  Q: EXIT')
        unrolled(sheet, roll, began, ended, back=back, title='READY' if whole else 'NOT WHOLE')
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
    with Screen() as screen:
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
