"""The Python packages a new machine takes, as the lock pins them; host itself; the kernel.

Asked of this interpreter's own metadata (tools/dev/depends.py) and laid by the recipe CI's environment is laid by
(tools/dev/environment.py), on the python that runs this: .venv's on Linux and macOS, the user's on Windows. Each
distribution the lock pins is held to its own record of its files too: one whose files went from under its metadata
stands to pip's look - a module of it gone, `import rich` whole and `rich.console` not -, and is laid anew.
"""
import csv
import fnmatch
import glob
import importlib
import importlib.metadata as metadata
import importlib.util
import os
import shutil
import tomllib

from tools import HOST
from tools.dev import depends
from tools.dev.environment import LOCK, PYPROJECT, REQUIREMENTS, lock
from tools.render.sourced import COMPILED
from tools.setup import opengl, physics, ran, said

#: The recipe both setups lay by; host/ as its distribution is named.
LAID, OWN = os.path.join('tools', 'dev', 'environment.py'), 'coaxial63100'
#: The requirements beside the host's own - leaks' C analyzer `cppcheck` comes with WinLibs' MinGW beside gcc, hangs'
#: sampler `py-spy` with its own file -: the file, the word that asks for it (None: never laid unasked), what for.
SETS = (
    ('requirements-gpu.txt', None, "the robot's eyes on the CUDA card here"),
    ('requirements-3d.txt', 'mesh3d', '3D mesh export and visual diff/delta toolchain'),
    ('requirements-leaks.txt', 'leaks', 'memory and resource leak analysis toolchain'),
    ('requirements-hangs.txt', 'hangs', 'deadlock and infinite-loop analysis toolchain'),
    ('requirements-face.txt', None, 'the face rounds against robot_face_1'),
)
#: The words that ask for a set.
WORDS = tuple(word for _file, word, _what in SETS if word)
#: The set a card's driver alone makes of use, and the driver's program.
CARD, DRIVER = 'requirements-gpu.txt', 'nvidia-smi'
#: The CuPy of each CUDA that setup lays by itself where a card takes it, the newest first: the least of a card's architecture - its compute capability, CUDA 13 takes none before
#: Turing's 7.5 -, the least of its driver's release, and the requirements.
CARDS = ((7.5, 580, 'requirements-cuda13.txt'), (5.0, 527, 'requirements-cuda12.txt'))
#: What is asked of the driver's program: a line a card, its compute capability and its driver's release.
ASKS = ('--query-gpu=compute_cap,driver_version', '--format=csv,noheader')
#: The notebooks' kernel, registered on this python (host/tools/notebooks/make_notebooks.py).
KERNEL = ('-m', 'tools.notebooks.make_notebooks', '--kernel')
#: What a distribution's record names that Python lays again by itself: compiled bytecode, by its suffix - and all in
#: COMPILED, the folder of the modules' compiled copies.
BYTECODE = '.pyc'


def _pip(file):
    """The command that lays a requirements file by hand, as a report says it."""
    return 'python -m pip install -r host/%s -c host/%s' % (file, LOCK)


def taken(told):
    """The requirements of CARDS that the card the driver's words `told` tell of takes, the first of several; '' where they tell of none, or of one too old for all."""
    for line in told.splitlines():
        cap, _comma, release = line.partition(',')
        try:
            able, driver = float(cap), int(release.strip().split('.')[0])
        except ValueError:
            continue
        return next((file for least, since, file in CARDS if able >= least and driver >= since), '')
    return ''


def card():
    """The requirements of the CuPy this machine's card takes (`taken`); '' where no driver's program is, CI's machines' among them."""
    return '' if shutil.which(DRIVER) is None else taken(ran.asked((DRIVER, *ASKS))[1])


def _lacks(file, pinned=False):
    """What host/`file` asks that is not here - at the lock's versions where `pinned` -, '' where nothing."""
    path = os.path.join(HOST, file)
    importlib.invalidate_caches()
    return ','.join(depends.unpinned(path, lock()) if pinned else depends.absent(path))


def _recorded(found):
    """[(path, size or None)] of each file the distribution `found` records it laid (pip's RECORD), as written: importlib
    leaves those that are gone out of `files`, and a gone one is what is asked of here."""
    text = found.read_text('RECORD') or ''
    return [(row[0], int(row[2]) if len(row) > 2 and row[2].isdigit() else None) for row in csv.reader(text.splitlines())
            if row]


def _off(found, path, size):
    """What is wrong of the file `path` that the distribution `found` records at `size`: 'gone', 'another size', or ''
    where it is as recorded - compiled bytecode always, Python lays it again."""
    if path.endswith(BYTECODE) or COMPILED in path.split('/'):
        return ''
    try:
        held = os.stat(found.locate_file(path)).st_size
    except OSError:
        return 'gone'
    return 'another size' if size is not None and held != size else ''


def broken(constraints=None):
    """{distribution: why} of each distribution the lock `constraints` pins (this machine's, unsaid) that is installed
    here and whose files are not as its record says (pip's RECORD): a file of it gone or of another size - its metadata
    stands, pip's look is satisfied, and a module of it does not import."""
    told = {}
    for dist, _extras, _spec in depends.asked(constraints or lock()):
        try:
            found = metadata.distribution(dist)
        except metadata.PackageNotFoundError:
            continue
        off = next(((path, why) for path, size in _recorded(found) for why in [_off(found, path, size)] if why), None)
        if off is not None:
            told[dist] = '%s: %s %s' % (dist, *off)
    return told


def _again(names):
    """The command that lays the distributions `names` anew by hand, as a report says it."""
    return 'python -m pip install --force-reinstall --no-deps -c host/%s %s' % (LOCK, ' '.join(names))


def requirements(report):
    """host/requirements.txt at the lock's versions, each distribution as its record says (`broken`): whether all of it
    is here, laid where it was not - a distribution whose files went from under its metadata laid anew."""
    lacks, broke = _lacks(REQUIREMENTS, pinned=True), broken()
    if not lacks and not broke:
        report.row(said.OK, 'requirements', 'all present')
        return True
    report.row(said.MISSING, 'requirements', ', '.join([lacks] * bool(lacks) + list(broke.values())))
    asked = [_pip(REQUIREMENTS)] * bool(lacks) + [_again(broke)] * bool(broke)
    if report.check:
        for what in asked:
            report.left(what)
        return False
    code = (ran.shown(LAID, 'install') if lacks else 0) or (ran.shown(LAID, 'again', *broke) if broke else 0)
    if code:
        report.row(said.FAILED, 'requirements', 'pip exit %d' % code)
        report.left('%s failed - read the output above' % ' and '.join(asked))
        return False
    report.row(said.DONE, 'requirements', 'installed')
    return True


def carded(report):
    """The card's CuPy laid where it was not, on a machine whose card takes one (`card`): without it the robot's stereo is the processor's, three times as long. Any other machine is told nothing of it."""
    file = card()
    lacks = _lacks(file) if file else ''
    if not file:
        return
    if not lacks:
        report.row(said.OK, 'CUDA card', 'its CuPy present')
        return
    report.row(said.MISSING, 'CUDA card', lacks)
    if report.check:
        report.left(_pip(file))
        return
    code = ran.shown(LAID, 'install', os.path.join(HOST, file))
    report.row(said.FAILED if code else said.DONE, 'CUDA card', 'pip exit %d' % code if code else 'installed')
    if code:
        report.left('%s failed - the robot\'s stereo stays the processor\'s' % _pip(file), later=True)


def beside(report, asked):
    """The sets of SETS: those the words `asked` name laid, the rest told where they are not here; what is for the newest cards alone, to those."""
    newest = card()
    for file, word, what in SETS:
        if file == CARD and newest != CARDS[0][-1]:
            continue
        name, lacks = file.rsplit('.', 1)[0], _lacks(file)
        if not lacks:
            report.row(said.OK, name, 'all present')
            continue
        if word not in asked:
            report.row(said.MISSING, name, 'optional - %s: %s' % (what, lacks))
            report.left('%s   (%s)' % (_pip(file), what), later=True)
            continue
        if report.check:
            report.row(said.MISSING, name, lacks)
            report.left(_pip(file))
            continue
        report.row(said.MISSING, name, lacks)
        code = ran.shown(LAID, 'install', os.path.join(HOST, file))
        report.row(said.FAILED if code else said.DONE, name, 'pip exit %d' % code if code else 'installed')
        if code:
            report.left('%s failed - read the output above' % _pip(file))


def stale():
    """host/'s packages an editable install made before they were does not map: pyproject's, named where not found."""
    with open(os.path.join(HOST, PYPROJECT), 'rb') as f:
        include = tomllib.load(f)['tool']['setuptools']['packages']['find']['include']
    importlib.invalidate_caches()
    missing, roots = [], [os.path.join(c, os.path.basename(HOST)) for c in ran.checkouts()]
    for folder in sorted(glob.glob(os.path.join(HOST, '*', ''))):
        name = os.path.basename(os.path.dirname(folder))
        if not any(fnmatch.fnmatch(name, p) for p in include) or not glob.glob(os.path.join(folder, '*.py')):
            continue
        spec = importlib.util.find_spec(name)
        places = spec.submodule_search_locations if spec else None
        if not {os.path.realpath(p) for p in places or ()} & {os.path.join(r, name) for r in roots}:
            missing.append(name)
    return missing


def editable(report):
    """host itself installed editable, the checkout its source: whether it is, laid where it was not."""
    name = 'pip install -e host/'
    try:
        held = metadata.version(OWN)
    except metadata.PackageNotFoundError:
        held = None
    gone = stale()
    if held and not gone:
        report.row(said.OK, name, '%s %s' % (OWN, held))
        return True
    report.row(said.MISSING, name, 'stale: %s not on the path' % ','.join(gone) if held else
               'required: scripts, tests and views import it')
    if report.check:
        report.left('python -m pip install -e host/')
        return False
    code = ran.shown(LAID, 'editable')
    report.row(said.FAILED if code else said.DONE, name, 'pip exit %d' % code if code else 'installed')
    if code:
        report.left('pip install -e host/ failed - read the output above')
    return code == 0


def kernel(report):
    """The notebooks' kernel on this python, so an editor holding two of one version opens them on the packages'."""
    name = 'notebook kernel'
    code, word = ran.host(*KERNEL, 'status')
    if code == 0:
        report.row(said.OK, name, word)
        return
    report.row(said.MISSING, name, word)
    if report.check:
        report.left('python -m tools.notebooks.make_notebooks --kernel install   (in host/)')
        return
    code, word = ran.host(*KERNEL, 'install')
    report.row(said.FAILED if code else said.DONE, name, word)
    if code:
        report.left('python -m tools.notebooks.make_notebooks --kernel install failed - run it in host/')


def whole():
    """Whether the host's own packages all stand, host itself among them: what imports them may run."""
    try:
        metadata.version(OWN)
    except metadata.PackageNotFoundError:
        return False
    return not depends.absent(os.path.join(HOST, REQUIREMENTS))


def laid(report, asked=()):
    """Every package step in its order: whether the host's own packages all stand."""
    report.head('python packages')
    stand = requirements(report)
    if stand:
        stand = physics.laid(report)
        carded(report)
        beside(report, asked)
    stand = editable(report) and stand
    if stand:
        kernel(report)
        opengl.laid(report)
    return stand
