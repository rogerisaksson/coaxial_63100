"""What the front page says is built is built: no part its page calls is left to Python or built anew."""
import contextlib
import importlib
import json
import os
import re
import subprocess
import sys
import tempfile
import threading
from concurrent.futures import ThreadPoolExecutor
from unittest import mock

from tools.dev.focus import chosen
from structure_kit import Report

#: The folders whose sources may lay a compiled part of a page's own, past those a stamp tells.
DRAWN_IN = ('coaxial', 'terminal', 'tools')
#: A compiled part as its source lays it: its name.
LAID = re.compile(r"bodied\.on_(?:args|body|shapes)\([\w.]+, '(\w+)'")
#: Tells the kept file's sources of the part of module argv[1], the modules after it loaded first.
NAMES = """
import importlib, sys
for name in reversed(sys.argv[1:]):
    importlib.import_module(name)
from tools.cores import beside, kept
print(beside.of(sys.argv[1], kept.SOURCES))
"""
#: Builds what the drawings of the machines argv[1:] move by, and tells each part's name and whether its C is held.
DRAWS = """
import json, sys
from tools.cores import bodied
from tools.sim import warmed
for machine in sys.argv[1:]:
    for module in warmed.drawings(machine):
        module.ahead()
print(json.dumps({part.name: part.c is not None for part in bodied.parts()}))
"""
#: Draws the robot's stick figure, its body taken off the folder argv[1], else laid and kept there; tells the picture's digest.
STICK = """
import hashlib, sys
from coaxial.graphics import gynoid, gynoid_cache, head_coax
from machine.body import figure
key = gynoid_cache.page_body('actuators')
head_coax.CACHE_DIR = sys.argv[1]
who = gynoid_cache.load_body(gynoid.Body, key)
print('taken' if who else 'laid', end=' ')
if who is None:
    who = gynoid.Body(*key)
    gynoid_cache.save_body(who, key)
gynoid.body = lambda *_asked, **_more: who
drawn = gynoid.render(figure.stand(), 60, 24, root=figure.rest(), dressed=False, see='actuators', own_head=True, built=True, clock=0.1, hosed=0.1)
print(hashlib.sha1('\\n'.join(map(str, drawn)).encode()).hexdigest())
"""
#: Flies craft argv[1] for argv[2] s of its card, then into the ground; tells the parts that ran in Python, how often.
FLIES = """
import collections, sys
from tools.cores import bodied
from tools.sim import pace
ran, met, numpys = collections.Counter(), set(), bodied.Compiled._numpys
def counted(self, args):
    met.add(self)
    ran[self.name] += self.c is not None
    return numpys(self, args)
bodied.Compiled._numpys = counted
r = pace.Flown(sys.argv[1], blind=True)
r.go(float(sys.argv[2]))
r.data.qvel[:6] = 0.0, -12.0, 0.0, 6.0, 0.5, 5.0
r.go(6.0)
print('in Python', sorted(+ran), 'never loaded', sorted(p.name for p in met if p.c is None), 'built', sorted(p.name for p in met if p.job), 'wrecked' * bool(r.flight.flight['crashes']))
r.close()
"""
#: Each craft's card flown, s; a cold build's most, s.
FLOWN_S, BUILDS_S = 12.0, 900.0


def test_a_craft_said_done_flies_on_its_c(report):
    """Each craft of the front page, once its entry is let go, flies and crashes on its C alone."""
    from terminal import menu_roster
    from tools.sim import warmed
    kinds = [machine for machine in menu_roster.MACHINES if machine not in (None, warmed.ROBOT)]
    built = subprocess.run((sys.executable, '-X', 'utf8', '-m', 'tools.sim.warmed', *kinds), capture_output=True, text=True, timeout=BUILDS_S, check=False)
    report.check('every craft of the front page is built', warmed.behind(kinds) == [] and built.returncode == 0, (warmed.behind(kinds), (built.stdout + built.stderr)[-300:]))

    def flown(kind):
        """What a flight of `kind` in a process of its own says."""
        return subprocess.run((sys.executable, '-X', 'utf8', '-c', FLIES, kind, str(FLOWN_S)), stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=BUILDS_S, check=False).stdout.strip()
    with ThreadPoolExecutor(len(kinds)) as pool:
        told = list(pool.map(flown, kinds))
    for kind, said in zip(kinds, told):
        report.check('%s: none of its parts is left to Python, goes back to it or is built as it flies' % kind, 'in Python [] never loaded [] built []' in said, said[-200:])


def _told(program, *args):
    """The last line the `program` prints in a process of its own, told `args`."""
    ran = subprocess.run((sys.executable, '-X', 'utf8', '-c', program, *args), capture_output=True, text=True, timeout=BUILDS_S, check=False)
    return (ran.stdout.strip().splitlines() or [ran.stderr[-300:]])[-1]


def test_a_part_is_found_by_every_process(report):
    """A part's kept file goes by its module's sources, whatever else the process has loaded."""
    drawn = 'coaxial.graphics.heliquad_moved'
    with ThreadPoolExecutor(2) as pool:
        alone, among = pool.map(lambda more: _told(NAMES, drawn, *more), ((), ('tools.render.heliquad_solid', 'tools.sim.pace')))
    report.check('a part is kept and looked for under one name', alone == among and 'heliquad_moved.py' in alone, (alone, among))


def test_every_part_of_a_drawing_is_built_ahead(report):
    """Every compiled part laid outside the machines' own folders is built by a warm-up's drawings."""
    from terminal import menu_roster
    from tools import HOST
    from tools.cores import kept
    laid = set()
    for top in DRAWN_IN:
        for folder, _folders, names in os.walk(os.path.join(HOST, top)):
            if not any(os.path.join(folder, '').startswith(os.path.join(root, '')) for root in kept.SOURCES):
                for name in (name for name in names if name.endswith('.py')):
                    with open(os.path.join(folder, name), encoding='utf-8') as f:
                        laid |= set(LAID.findall(f.read()))
    told = _told(DRAWS, *(machine for machine in menu_roster.MACHINES if machine is not None))
    held = json.loads(told) if told.startswith('{') else {}
    report.check("every drawing's part is built with its machine's", len(laid) > 3 and all(held.get(name) for name in laid), (sorted(laid), told[-300:]))


def test_the_robot_is_undressed_to_bodies_laid_ahead(report):
    """Every body U undresses the robot to is one its warm-up lays and keeps."""
    from coaxial.graphics import gynoid, gynoid_cache, likeness
    from terminal.views import humanoid_keys
    asked, body = [], gynoid.body

    def told(*args, **more):
        asked.append((args, more))
        raise LookupError
    gynoid.body = told
    try:
        for skin in humanoid_keys.SKINS:
            with contextlib.suppress(LookupError):
                gynoid.render({}, 8, 4, dressed=skin in ('dressed', 'sheer'), sheer=skin == 'sheer', like=likeness.FOUND, own_head=True, built=True,
                              see=skin if skin in ('mechanism', 'actuators') else None)
    finally:
        gynoid.body = body
    laid = [(gynoid_cache.page_body(layer), {}) for layer in gynoid_cache.LAYERS]
    report.check('U asks for bodies that are laid ahead', len(asked) == len(humanoid_keys.SKINS) and all(one in laid for one in asked), (asked, laid))


def test_a_body_off_the_disk_is_drawn_as_the_one_laid(report):
    """The stick figure is drawn alike of a body laid in its process and of one another process kept."""
    with tempfile.TemporaryDirectory() as folder:
        (laid, _, first), (taken, _, second) = (_told(STICK, folder).partition(' ') for _ in range(2))
    report.check('a body off the disk is drawn as the one laid', (laid, taken) == ('laid', 'taken') and first == second, (laid, first, taken, second))


def test_a_part_met_once_is_held(report):
    """A warm-up holds a part it met a single time, on what that was called with."""
    from coaxial.model.blocks import numpy as np
    from tools.cores import bodied
    part = bodied.on_args(_bent, 'bent_once', (0,))
    try:
        bodied.KEEPS[0] = True
        said = part(np.linspace(0.0, 1.0, 7))
        bodied.hold_met()
    finally:
        bodied.KEEPS[0] = False
    report.check('a part met once is on its C', part.c is not None and part.asked is None and np.array_equal(said, part(np.linspace(0.0, 1.0, 7))), part.why)


def test_a_part_whose_c_has_loaded_is_python_no_more(report):
    """A part called but once, as its kept library loaded, is told in Python till that has loaded, and not till its next call."""
    from coaxial.model.blocks import numpy as np
    from tools.cores import bodied, held, kept
    part, job, told = bodied.on_args(_bent, 'bent_loading', (0,)), {'done': threading.Event(), 'cached': True}, []
    key = kept.part_key(part)
    with mock.patch.dict(kept.HELD, {key: [(None, None, None, job)]}), mock.patch.object(held.under_way, 'tell', lambda _many, python=0: told.append(python)):
        held.in_python(bodied._in_python)      # pyright: ignore[reportPrivateUsage]
        part(np.linspace(0.0, 1.0, 7))
        job['done'].set()
        held._told()                            # pyright: ignore[reportPrivateUsage]
    report.check('a part is told in Python while its C loads and no longer', len(told) >= 3 and told[1] == told[0] + 1 and told[-1] == told[0], told)


def test_a_terminal_whose_code_moved_is_begun_again(report):
    """Loaded code that is no longer the tree's is told of, a touched file is not, and the terminal runs anew till it stays."""
    from terminal import code_loaded
    with tempfile.TemporaryDirectory() as top:
        name = 'told_moved'
        source, counted = os.path.join(top, name + '.py'), os.path.join(top, 'runs')
        _write(source, 'A = 1\n')
        os.utime(source, (1.0, 1.0))
        sys.path.insert(0, top)
        was = dict(code_loaded._LOADED)      # pyright: ignore[reportPrivateUsage]
        code_loaded._LOADED.clear()          # pyright: ignore[reportPrivateUsage]
        try:
            importlib.import_module(name)
            still = code_loaded.moved(top)
            os.utime(source)
            touched = code_loaded.moved(top)
            _write(source, 'A = 20\n')
            moved = list(code_loaded.moved(top))
        finally:
            sys.path.remove(top)
            sys.modules.pop(name, None)
            code_loaded._LOADED.clear()          # pyright: ignore[reportPrivateUsage]
            code_loaded._LOADED.update(was)      # pyright: ignore[reportPrivateUsage]
        answers = "import sys; f = open(sys.argv[1], 'a+'); f.write('x'); f.seek(0); sys.exit(%d if len(f.read()) < 3 else 7)" % code_loaded.AGAIN
        ended = code_loaded.again([counted], [sys.executable, '-c', answers])
        runs = os.path.getsize(counted)
    report.check('code that moved under its process is told of, a touch is not', (still, touched, moved) == ({}, {}, [name]), (still, touched, moved))
    report.check('the terminal is run anew each time it asks for that', (ended, runs) == (7, 3), (ended, runs))


def _write(path, text):
    """`text` in the file at `path`."""
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text)


def _bent(x):
    """What `test_a_part_met_once_is_held` compiles."""
    return x * x + 0.5 * x


ROSTER = (test_a_part_is_found_by_every_process, test_every_part_of_a_drawing_is_built_ahead, test_a_part_met_once_is_held, test_a_part_whose_c_has_loaded_is_python_no_more,
          test_the_robot_is_undressed_to_bodies_laid_ahead, test_a_body_off_the_disk_is_drawn_as_the_one_laid,
          test_a_terminal_whose_code_moved_is_begun_again, test_a_craft_said_done_flies_on_its_c)


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped' % (report.passed, report.failed, report.skipped))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
