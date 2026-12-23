"""The install page on terminals of its own: its list, its pictures, on a setup and a look of words."""
import json
import os
import re
import subprocess
import sys
import time

from tools import HOST, REPO
from tools.dev.job_limit import bounded
from tools.dev.typed_at import Typed
from tools.setup import front, page, pictures, ran, rolling, said
from tools.setup.console import SIZE, Sheet

#: A report as a setup writes it: looked at, then laid after its plan, two at once, their programs' own words between.
SCRIPT = '''
-- machine -----------------------------------------------------
  ok      python                     3.14.5
  missing host gcc                   a compiler
-- python packages ---------------------------------------------
  missing requirements               numpy,rich
  missing a name longer than its own cells and more
  missing requirements-3d            optional - meshes
-- plan --------------------------------------------------------
  1. what is missing
-- machine -----------------------------------------------------
  doing   host gcc                   a compiler
-- python packages ---------------------------------------------
  doing   requirements               numpy,rich
\x1b[32m  said    host gcc                   fetched\x1b[0m 10 MB
  said    host gcc                     ███▒▒▒  1.5 MB / 6.0 MB
  said    requirements               Collecting numpy
-- machine -----------------------------------------------------
  done    host gcc                   gcc.exe
-- next --------------------------------------------------------
  1. lay it by hand
'''.strip('\n').splitlines()
#: The page's window in the pseudo-terminal; how long each of its answers may take by hand, s - in a relay's job what is
#: left of its limit (`job_limit.bounded`): seven answers of 60 s ran past the relay's 300.
WINDOW, ANSWER_S = (100, 30), 60
#: A program that takes too long (`ran.heard`), itself and what it begins 60 s long: the expiry it is given first, s,
#: twice that again where it was ended before its first word - a loaded host's start and Popen past 2 s lost its "on" -
#: up to WITHIN_MOST_S; how long past its expiry it may take to end with what it began, s, never its 60: held open by
#: what it began, the program's words would end at its child's end.
WITHIN_S, WITHIN_MOST_S, ENDED_S = 2.0, 16.0, 28.0
#: The page run on a setup of words: three rows begun at once, and after a while all laid or the first failed; what
#: setup's interpreter says is laid (`page.looked`) the words of the third argument.
PLAYED = r'''
import json, sys
sys.path.insert(0, %r)
from tools.setup import page
code, lasts, looked = int(sys.argv[1]), float(sys.argv[2]), json.loads(sys.argv[3])
page.looked = lambda: tuple(looked)
rows = ("widget", "gadget", "gizmo")
words = "-- machine ---\n" + "".join("  missing %%-26s to be laid\n" %% row for row in rows) + "-- plan ---\n-- machine ---\n"
words += "".join("  doing   %%-26s laid now\n" %% row for row in rows) + "  said    gadget                     5 MB / 10 MB\n"
ends = "".join("  %%-8s%%-26s %%s\n" %% (("failed", row, "it broke") if code and row == "widget" else ("done", row, "laid")) for row in rows)
played = ("import sys,time; sys.stdout.write(%%r); sys.stdout.flush(); time.sleep(%%r); sys.stdout.write(%%r); sys.exit(%%r)"
          %% (words, lasts, ends, code))
page.SETUPS = {w: (sys.executable, "-c", played) for w in (True, False)}
page.allowed = lambda screen: True
page.LOG = page.LOG + ".test"
sys.exit(page.main([]))
'''


def _told(lines):
    """The list a setup's `lines` make, a second apart."""
    roll = rolling.Rolling()
    for k, line in enumerate(lines):
        roll.told(line, float(k))
    return roll


def test_the_list_rolls_as_setup_says_it(report):
    """`rolling.Rolling`: what is missing waits, what is said as being laid runs, however many at once, till its end."""
    plan = next(k for k, line in enumerate(SCRIPT) if line.startswith('-- plan'))
    before, at = _told(SCRIPT[:plan]), _told(SCRIPT[:-3])
    report.check('before the plan what is not there waits, what is optional does not', [row.state for row in before.rows] == [
        said.OK, rolling.WAITS, rolling.WAITS, rolling.WAITS, rolling.APART], [row.state for row in before.rows])
    report.check('two laid at once, the first begun first', [row.name for row in at.running()] == ['host gcc', 'requirements'])
    gcc, requirements = at.running()
    report.check('the words of each its own, and how far its program says it is',
                 (gcc.words, gcc.share, requirements.words, requirements.share) == ('fetched 10 MB', 0.25, 'Collecting numpy', None),
                 (gcc.words, gcc.share, requirements.words, requirements.share))
    roll = _told(SCRIPT)
    report.check('laid: done, its time kept, the other still running', (roll.rows[1].state, roll.rows[1].took) == (said.DONE, 7.0)
                 and [row.name for row in roll.running()] == ['requirements'], roll.rows[1].took)
    report.check('what is left at its end is kept to be shown', roll.left == ['lay it by hand'], roll.left)
    heads = [head for head, _row in roll.listed() if head]
    report.check('each head once, though setup comes back to it', heads == ['machine', 'python packages'], heads)
    report.check('one of three wanted laid, what is optional not among them', roll.counted() == (1, 3), roll.counted())
    roll.ended()
    report.check('ended: what was being laid and what waited are left, and still wanted', roll.counted() == (1, 3) and {
        row.state for row in roll.rows} == {said.OK, said.DONE, rolling.LEFT, rolling.APART})


def test_programs_say_how_far_they_are(report):
    """`rolling.measured`: each program's own way of saying it, and nothing where it says nothing of the whole."""
    told = {'pmstatus:gcc:45.5:Unpacking gcc': (0.455, 'Unpacking gcc'), '[3/12] quick': (0.25, '[3/12] quick'),
            'x.bundle: 512 KiB / 1024 KiB 50% @ 9 KiB/s': (0.5, 'x.bundle: 512 KiB / 1024 KiB 50% @ 9 KiB/s'),
            '  ███▒▒▒  1024 KB / 4.096 MB': (0.25, ''), 'Collecting numpy==2.4.1': (None, 'Collecting numpy==2.4.1'),
            '   ------- 6.8/6.8 MB 147.1 MB/s': (None, '   ------- 6.8/6.8 MB 147.1 MB/s')}
    read = {text: rolling.measured(text) for text in told}
    report.check('apt, ninja, cube, winget; pip says it of one file alone, so not of the row', read == told, read)


def test_the_page_s_own_pictures(report):
    """The front page's entries kept for the install page, and its still pictures, are what tools/setup/front.py writes."""
    for path, text in front.texts().items():
        with open(path, encoding='utf-8') as f:
            report.check('%s is its tool\'s output' % os.path.relpath(path, REPO).replace(os.sep, '/'), f.read() == text,
                         'python -X utf8 host/tools/setup/front.py --write')
    panel = pictures.fetching().lines()
    report.check("the panel of a python's fetch: the box's size, its bar dark, the words' row left to the shells",
                 len(panel) == pictures.BOX_H and pictures.LIT not in ''.join(panel)
                 and not re.sub('\x1b\\[[0-9;]*m|┃', '', panel[pictures.WORD_Y]).strip())


def _cells(sheet, tint):
    """The characters of `sheet` in the colour `tint`, a row each, those with none left out."""
    rows = [''.join(char for char, worn in row if worn == tint) for row in sheet.cells]
    return [row for row in rows if row.strip()]


def test_the_box_stands_in_the_middle(report):
    """The box at several sizes: as far from the left as from the right, from the top as from the foot; every entry of
    the front page greyed behind, one choice lit."""
    listed = page.entries()
    for cols, rows in (SIZE, (100, 30), (150, 44), (211, 60)):
        sheet = pictures.still(cols, rows, listed)
        corners = [(x, y) for y, row in enumerate(sheet.cells) for x, (char, _tint) in enumerate(row) if char in '┏┛']
        (left, top), (right, foot) = corners[1], corners[-2]
        report.check('%d by %d: in the middle, to a cell' % (cols, rows), abs(left - (cols - 1 - right)) <= 1 and abs(
            top - (sheet.rows - 1 - foot)) <= 1 and (right - left + 1, foot - top + 1) == (pictures.BOX_W, pictures.BOX_H), corners)
        lit = ''.join(_cells(sheet, pictures.LIT)).replace(' ', '')
        grey = len(_cells(sheet, pictures.GREY))
        report.check('%d by %d: INSTALL alone lit, every entry greyed' % (cols, rows), (lit, grey) == ('>IINSTALL', len(listed)), (lit, grey))
    other = Sheet(*SIZE)
    pictures.offered(other, 1)
    report.check('QUIT picked, QUIT lit', ''.join(_cells(other, pictures.LIT)).replace(' ', '') == '>QQUIT')


def test_the_box_names_what_is_behind(report):
    """The UPDATE box at two sizes: in the middle, what is behind a row each - a long one wrapped, past the most
    counted -, UPDATE alone lit, the terminal as it is beside it, or QUIT where the terminal does not open so."""
    lines = ['rich 15.0.0 is installed, the lock pins 99.0.0', 'numpy fails to import: ' + 'a why told at length ' * 8]
    for cols, rows in (SIZE, (150, 44)):
        sheet = Sheet(cols, rows - 1)
        pictures.offered(sheet, 0, lines)
        corners = [(x, y) for y, row in enumerate(sheet.cells) for x, (char, _tint) in enumerate(row) if char in '┏┛']
        (left, top), (right, foot) = corners[0], corners[-1]
        text = '\n'.join(''.join(char for char, _tint in row) for row in sheet.cells)
        report.check('%d by %d: in the middle, to a cell' % (cols, rows), abs(left - (cols - 1 - right)) <= 1
                     and abs(top - (sheet.rows - 1 - foot)) <= 1, corners)
        lit = ''.join(_cells(sheet, pictures.LIT)).replace(' ', '')
        report.check('%d by %d: what is behind named, the long one wrapped; UPDATE alone lit, LATER beside it'
                     % (cols, rows), lit == '>UUPDATE' and 'rich 15.0.0 is installed' in text and 'LATER' in text
                     and text.count('length') == 8 and pictures.BEHIND in text, text)
    many = Sheet(*SIZE)
    pictures.offered(many, 0, ['row %d' % k for k in range(20)])
    told = '\n'.join(''.join(char for char, _tint in row) for row in many.cells)
    report.check('past the most, the rest counted', 'row %d' % (pictures.BEHIND_MOST - 2) in told and
                 'and %d rows more' % (20 - pictures.BEHIND_MOST + 1) in told, told)
    alone = Sheet(*SIZE)
    pictures.offered(alone, 1, lines[:1], runs=False)
    shown = '\n'.join(''.join(char for char, _tint in row) for row in alone.cells)
    report.check('no terminal as it is: QUIT in its place, and lit where picked', 'LATER' not in shown and
                 ''.join(_cells(alone, pictures.LIT)).replace(' ', '') == '>QQUIT', shown)


def test_what_runs_at_once_is_seen_at_once(report):
    """The running list at the smallest size and a large one: every row being laid there with its bar - as far as its
    program says, else a light to and fro -, its time and its words; then what failed, with why."""
    named = ('thing 1', 'thing 20', 'thing 39')
    lines = ['-- a head ---'] + ['  missing thing %-20d to be laid' % k for k in range(40)]
    lines += ['  doing   %-26s laid now' % name for name in named]
    lines += ['  said    thing 1                    30 MB / 60 MB', '  said    thing 39                   Unpacking it']
    for cols, rows in (SIZE, (150, 44)):
        size = '%d by %d: ' % (cols, rows)
        roll, sheet, later = _told(lines), Sheet(cols, rows - 1), Sheet(cols, rows - 1)
        pictures.watched(sheet, roll, 0.0, 100.0)
        pictures.watched(later, roll, 0.0, 100.3)
        text = [''.join(char for char, _tint in row) for row in sheet.cells]
        there = {name: next((line for line in text if name + ' ' in line and '⠤' in line), '') for name in named}
        report.check(size + 'the three rows being laid, a bar each, from all over a long list', all(there.values()), text)
        half = there['thing 1']
        report.check(size + 'half lit where it says half, and for how long it has run', ' 50%' in half and '%' not in there['thing 20']
                     and half.count('⠶') in (pictures.GAUGE_W // 2, pictures.GAUGE_WIDE // 2) and '0:' in half, there)
        report.check(size + 'where none says how far, the light moves', sheet.lines() != later.lines())
    roll.told('  failed  thing 20                   exit 1', 101.0)
    roll.ended()
    sheet = Sheet(*SIZE)
    pictures.watched(sheet, roll, 0.0, 102.0, title='NOT WHOLE', tint=pictures.RED, until=101.0)
    report.check('ended: what failed stands first, in red', any('thing 20' in row for row in _cells(sheet, pictures.RED)))


#: What setup's interpreter says of a machine it never laid: the page offers INSTALL.
NOTHING = (False, False, [])


def _played(code, lasts=1.0, looked=NOTHING):
    """The install page on a terminal of its own, a setup of words that lasts `lasts` s and ends with `code`, setup's
    interpreter saying `looked` of what is laid."""
    return Typed((sys.executable, '-X', 'utf8', '-c', PLAYED % HOST, str(code), str(lasts), json.dumps(looked)), HOST,
                 WINDOW)


def _alone(looked):
    """(exit code, stdout, stderr) of the page with no one there, setup's interpreter saying `looked`."""
    run = subprocess.run([sys.executable, '-X', 'utf8', '-c', PLAYED % HOST, '0', '0', json.dumps(looked)],
                         capture_output=True, text=True, stdin=subprocess.DEVNULL, check=False)
    return run.returncode, run.stdout, run.stderr


def _answer(run, words, since=0):
    """The first of `words` the page `run` writes from the byte `since` on, waited for ANSWER_S by hand (`bounded`);
    where none came, what was waited for and how long."""
    bound = bounded(ANSWER_S)
    return run.until(words, bound, since) or 'no %s in the %.0f s waited' % (' or '.join(words), bound)


def _ended(run):
    """The page `run`'s exit code, waited for ANSWER_S by hand (`bounded`); where it runs on, how long it was waited."""
    bound = bounded(ANSWER_S)
    code = run.ended(bound)
    return 'running past the %.0f s waited' % bound if code is None else code


def test_the_page_answers_as_a_person_types(report):
    """INSTALL on a terminal: three rows laid at once and the terminal opened; a setup not whole said and tried again; Q."""
    run = _played(0)
    try:
        came = _answer(run, ('INSTALL',))
        began = len(run.wrote)
        run.type('\r')
        rolled = [_answer(run, (name,), began) for name in ('widget', 'gadget', 'gizmo', '50%')]
        whole, code = _answer(run, ('READY',), began), _ended(run)
    finally:
        run.close()
    report.check('Enter on INSTALL: the three rows, one with how far it is, READY, and the page leaves for the terminal',
                 (came, rolled, whole, code) == ('INSTALL', ['widget', 'gadget', 'gizmo', '50%'], 'READY', page.OPENED),
                 (came, rolled, whole, code))
    run = _played(1)
    try:
        _answer(run, ('INSTALL',))
        run.type('i')
        first = _answer(run, ('NOT WHOLE',))
        broke, began = _answer(run, ('it broke',)), len(run.wrote)
        run.type('r')
        again = _answer(run, ('INSTALLING',), began)
        _answer(run, ('NOT WHOLE',), began)
        run.type('q')
        code = _ended(run)
    finally:
        run.close()
    report.check('not whole: said with why, R tries again, Q leaves', (first, broke, again, code) ==
                 ('NOT WHOLE', 'it broke', 'INSTALLING', page.QUIT), (first, broke, again, code))
    run = _played(0, 600)
    try:
        _answer(run, ('INSTALL',))
        run.type('i')
        _answer(run, ('widget',))
        began, since = time.monotonic(), len(run.wrote)
        run.type('q')
        warned = _answer(run, ('Q AGAIN',))
        run.type('q')
        code = _ended(run)
    finally:
        run.close()
    # under way: its 600 s setup never told ended - READY or NOT WHOLE -, where an answer of the page's waited for less
    told = [word for word in ('READY', 'NOT WHOLE') if word in run.shown(since)]
    report.check('Q twice stops a setup under way, the first time told so', (warned, code) == ('Q AGAIN', page.QUIT)
                 and not told, (warned, code, told, 'left %.1f s after its first Q' % (time.monotonic() - began)))


def test_the_page_asks_to_update_as_a_person_types(report):
    """UPDATE on a terminal where setup laid the machine before: what is behind named, Enter lays it and the terminal
    opens; L opens the terminal as it is, setup not run; where the terminal does not open so, QUIT in LATER's place."""
    behind = (True, True, ['rich 15.0.0 is installed, the lock pins 99.0.0'])
    run = _played(0, looked=behind)
    try:
        came, named = run.until(('UPDATE',), ANSWER_S), run.until(('rich 15.0.0 is installed',), ANSWER_S)
        began = len(run.wrote)
        run.type('\r')
        rolled = run.until(('gizmo',), ANSWER_S, began)
        whole, code = run.until(('READY',), ANSWER_S, began), run.ended(ANSWER_S)
    finally:
        run.close()
    report.check('Enter on UPDATE: what is behind named, setup run to its end, the terminal opened',
                 (came, named, rolled, whole, code) == ('UPDATE', 'rich 15.0.0 is installed', 'gizmo', 'READY', page.OPENED),
                 (came, named, rolled, whole, code))
    run = _played(0, looked=behind)
    try:
        offered, began = run.until(('LATER',), ANSWER_S), len(run.wrote)
        run.type('l')
        code, after = run.ended(ANSWER_S), run.shown(began)
    finally:
        run.close()
    report.check('L: the terminal opened as it is, setup not run', (offered, code) == ('LATER', page.OPENED)
                 and 'widget' not in after, (offered, code, after[-300:]))
    run = _played(0, looked=(True, False, ['the module numpy is not installed']))
    try:
        offered = run.until(('DOES NOT OPEN AS LAID',), ANSWER_S)
        run.type('l')
        stood = run.ended(1.0)
        run.type('q')
        code = run.ended(ANSWER_S)
    finally:
        run.close()
    report.check('the terminal not opening as it is: QUIT offered, L passed by, Q leaves',
                 (offered, stood, code) == ('DOES NOT OPEN AS LAID', None, page.QUIT), (offered, stood, code))


def test_no_one_there_is_told_what_to_run(report):
    """With no terminal - a pipe, a job - the page draws nothing and asks nothing: what to run said in a line, and the
    terminal let open where it opens as it is."""
    code, out, err = _alone(NOTHING)
    report.check('nothing laid: one line of what to run, no page, the terminal not opened', code == page.QUIT
                 and not out and 'setup.' in err and len(err.splitlines()) == 1, err)
    behind = ['rich 15.0.0 is installed, the lock pins 99.0.0', 'gnu-tools-for-stm32 99.0.0+st.1 is not here']
    code, out, err = _alone((True, True, behind))
    report.check('behind: one line of all that is behind and what to run, the terminal opened as it is',
                 code == page.OPENED and not out and len(err.splitlines()) == 1 and all(b in err for b in behind)
                 and page.RUN in err, err)
    code, _out, err = _alone((True, False, ['the module numpy is not installed']))
    report.check('behind and the terminal does not open so: the line, and not opened', code == page.QUIT
                 and 'the module numpy is not installed' in err, err)
    code, out, err = _alone((True, True, []))
    report.check('nothing behind: nothing said, the terminal opened', (code, out, err) == (page.OPENED, '', ''),
                 (code, out, err))
    code, words = ran.asked([sys.executable, '-c', 'print("a"); print("b"); raise SystemExit(3)'])
    report.check("a program's exit and its last word", (code, ran.last(words)) == (3, 'b'), (code, words))
    begets = ('import subprocess, sys, time; subprocess.Popen([sys.executable, "-c", "import time; time.sleep(60)"]); '
              'print("on", flush=True); time.sleep(60)')
    tried, within = [], WITHIN_S
    while True:
        began = time.monotonic()
        code, words = ran.heard([sys.executable, '-c', begets], said=False, within=within)
        tried.append((within, code, words, round(time.monotonic() - began, 1)))
        if 'on' in words or within >= WITHIN_MOST_S:
            break
        within *= 2.0
    report.check('a program that takes too long is ended with what it began', code != 0 and 'on' in words
                 and tried[-1][3] < within + ENDED_S, tried)
