"""A machine's C as the front page tells of it: an entry is let go once all of it is built."""
import os
import queue
import subprocess
import sys
import tempfile
import types
from concurrent.futures import ThreadPoolExecutor


class Run:

    """A compile's process as `compiling` reads it: the lines laid in `told`, ended by None or by its closing."""

    def __init__(self, machines):
        self.machines, self.told, self.pid = tuple(machines), queue.Queue(), 0
        self.stdout = self

    def __iter__(self):
        return iter(self.told.get, None)

    def close(self):
        self.told.put(None)

    def poll(self):
        return 0

    def wait(self, timeout=None):
        return timeout


def test_a_mark_stands_on_all_a_machines_parts(report):
    """`marks.laid`: a machine's parts said compiled stand while the stamp does, each part's library and each source beside the stamp's as it was; one library gone or one source
    changed, and the machine is behind. Those left to numpy are named."""
    from coaxial.graphics import heliquad_moved
    from tools.cores import beside, kept, marks
    was = kept.KEPT, beside.of
    with tempfile.TemporaryDirectory() as top:
        lib, source = os.path.join(top, 'part.dll'), os.path.join(top, 'drawn.py')
        for path in (lib, source):
            with open(path, 'w', encoding='utf-8') as f:
                f.write('A = 1\n')
        part = types.SimpleNamespace(c=types.SimpleNamespace(lib=types.SimpleNamespace(_name=lib)), fn=heliquad_moved.placed)
        try:
            kept.KEPT, beside.of = os.path.join(top, 'kept'), lambda _name, _stamped: (source,)
            before = marks.stands('quad')
            marks.laid('quad', [part], [types.SimpleNamespace(name='slow')])
            stood, left = marks.stands('quad'), marks.numpys('quad')
            os.rename(lib, lib + '.gone')
            gone = marks.stands('quad')
            os.rename(lib + '.gone', lib)
            with open(source, 'w', encoding='utf-8') as f:
                f.write('A = 20\n')
            changed = marks.stands('quad')
        finally:
            kept.KEPT, beside.of = was
    report.check('a mark stands on the libraries and the sources its parts do', (before, stood, gone, changed) == (False, True, False, False), (before, stood, gone, changed))
    report.check('and names what is left to numpy', left == ('slow',), left)
    drawn = [os.path.basename(path) for path in beside.of('coaxial.graphics.heliquad_moved', kept.SOURCES)]
    report.check("a drawing's sources are its own and those it imports, a law's are the stamp's", {'heliquad_moved.py', 'eyes_moved.py'} <= set(drawn) and beside.of('tools.cores.kept', kept.SOURCES) == (), drawn)


def test_no_machine_is_chosen_before_its_c_is_here(report):
    """The front page asks of each machine whether all its page asks for is here, and compiles those behind, the crafts ahead of the robot: till then an entry is greyed and not chosen,
    queued or compiled. The one that is asked for is compiled next, none let go meanwhile; done, it is chosen. Sources that move under the open page have all of them asked again."""
    from terminal import compiling, menu, menu_roster
    from tools.cores import marks
    from tools.sim import warmed
    was = warmed.started, warmed.behind, warmed.moved, marks.numpys, dict(compiling.SLOW), compiling._SEEN[0]     # pyright: ignore[reportPrivateUsage]
    runs, late, at = [], {'robot', 'ornithopter', 'heliquad'}, {name: menu_roster.MACHINES.index(name) for name in ('robot', 'ornithopter', 'heliquad', 'aerobat')}

    def chosen(name):
        return menu.chosen({'picked': 0, 'who': None}, at[name])

    def asked(machines=('robot', 'ornithopter', 'heliquad', 'aerobat')):
        asking = compiling.start(list(machines))
        if asking is not None:
            asking.join()
    try:
        warmed.started, warmed.moved, marks.numpys = (lambda machines: runs.append(Run(machines)) or runs[-1]), (lambda: 'one'), (lambda machine: ('slow',) if machine == 'ornithopter' else ())
        warmed.behind = lambda machines=(): [machine for machine in machines if machine in late]
        asked()
        first = runs[0].machines
        none = [chosen(name) for name in ('robot', 'ornithopter')]
        ready = chosen('aerobat')
        report.check('those behind are compiled, the crafts ahead of the robot, and none of them is chosen', first == ('ornithopter', 'heliquad', 'robot') and none == [None, None], (first, none))
        report.check('one that is whole is chosen at once', ready is not None or menu_roster.ENTRIES[at['aerobat']][0] in menu.SUB, ready)
        held = chosen('heliquad'), [compiling.busy(name) for name in ('ornithopter', 'heliquad', 'robot')]
        report.check('the one asked for is compiled next, none let go meanwhile', runs[-1].machines == ('heliquad', 'ornithopter', 'robot') and held == (None, [True] * 3), (runs[-1].machines, held))
        late.clear()
        runs[-1].told.put('done heliquad 6 0 0 1.0\n')
        runs[-1].told.put(None)
        for _ in range(500):
            if not compiling.STATE:
                break
            compiling.threading.Event().wait(0.01)
        row = menu_roster._row(at['ornithopter'], None, menu_roster.menu_nodes.plan_of('ornithopter', 'native://', True), 20, {}, 0.0, 9.0).plain      # pyright: ignore[reportPrivateUsage]
        report.check('its compile over each is let go, and one that keeps a part in Python says so', not compiling.STATE and '1 OF THE PARTS IN PYTHON' in row, (dict(compiling.STATE), row))
        late.add('ornithopter')
        compiling.look(['ornithopter'])
        still = len(runs)
        warmed.moved = lambda: 'another'
        compiling.look(['ornithopter'])
        for _ in range(500):
            if len(runs) > still:
                break
            compiling.threading.Event().wait(0.01)
        report.check('sources that move under the open page have its machines asked again', len(runs) == still + 1 and chosen('ornithopter') is None, (still, len(runs)))
    finally:
        compiling.stop()
        for run in runs:
            run.close()
        warmed.started, warmed.behind, warmed.moved, marks.numpys = was[:4]
        compiling.SLOW.clear()
        compiling.SLOW.update(was[4])
        compiling._SEEN[0] = was[5]     # pyright: ignore[reportPrivateUsage]
        with compiling.LOCK:
            compiling.STATE.clear()


#: A process that flies a craft as its page does, so many seconds of its card and then into the ground, and says which of its parts ran in Python, and how often.
FLIES = """
import collections, sys
from tools.cores import bodied
from tools.sim import pace
ran, numpys = collections.Counter(), bodied.Compiled._numpys
def counted(self, args):
    ran[self.name] += 1
    return numpys(self, args)
bodied.Compiled._numpys = counted
r = pace.Flown(sys.argv[1], blind=True)
r.go(float(sys.argv[2]))
r.data.qvel[:6] = 0.0, -12.0, 0.0, 6.0, 0.5, 5.0
r.go(6.0)
print('in Python', dict(ran), 'wrecked' * bool(r.flight.flight['crashes']))
r.close()
"""
#: How long of each craft's card is flown, s, how often a part may run in Python while what is kept of it loads, and how long it all may take where every part is built anew, s.
FLOWN_S, LOADS, BUILDS_S = 12.0, 40, 900.0


def test_a_craft_said_done_flies_on_its_c(report):
    """Each craft of the front page flown by its page's own flight once its entry is let go (`warmed.behind`): up, through its first figures and into the ground, none of its parts runs in
    Python but while it loads. One that was said done and was not flew at x0.2 of real time for its first seconds."""
    from terminal import menu_roster
    from tools.sim import warmed
    kinds = [machine for machine in menu_roster.MACHINES if machine not in (None, warmed.ROBOT)]
    built = subprocess.run((sys.executable, '-X', 'utf8', '-m', 'tools.sim.warmed', *kinds), capture_output=True, text=True, timeout=BUILDS_S, check=False)
    report.check('every craft of the front page is built', warmed.behind(kinds) == [] and built.returncode == 0, (warmed.behind(kinds), (built.stdout + built.stderr)[-300:]))

    def flown(kind):
        """What a flight of a craft of that `kind` in a process of its own says."""
        return subprocess.run((sys.executable, '-X', 'utf8', '-c', FLIES, kind, str(FLOWN_S)), stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=BUILDS_S, check=False).stdout.strip()
    with ThreadPoolExecutor(len(kinds)) as pool:
        told = list(pool.map(flown, kinds))
    for kind, said in zip(kinds, told):
        ran = [int(word.strip('{},')) for word in said.partition('in Python')[2].replace(':', ' ').split() if word.strip('{},').isdigit()]
        report.check('%s: none of its parts is left to Python' % kind, 'in Python' in said and sum(ran) <= LOADS, said[-200:])
