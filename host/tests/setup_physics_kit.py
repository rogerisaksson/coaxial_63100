"""MuJoCo's library as setup leaves it: nothing contracted, counted, as its record says (test_setup)."""
import base64
import csv
import hashlib
import importlib
import os
import platform
import shutil
import subprocess
import sys
import tempfile

from setup_current_kit import METADATA
from tools import HOST, REPO

#: A product and the sum after it, which a compiler may fuse; what lets it - on an x86-64 the set that has the
#: instruction too.
SOURCE = 'double fused(double a, double b, double c) { return a * b + c; }\n'
HAS_ONE = ('-mfma',) if platform.machine().lower() in ('x86_64', 'amd64') else ()
#: The same with 64 KiB more to hold: a library of another size than the one it is laid in the place of.
LARGER = SOURCE + 'const char more[65536] = {1};\n'
#: Where the library is laid: setup's recipe, a runner's inputs, the desk's runner images.
LAID_BY = {'setup': os.path.join(HOST, 'tools', 'dev', 'environment.py'),
           "a runner's inputs": os.path.join(REPO, '.github', 'actions', 'inputs', 'action.yml'),
           "the desk's runner images": os.path.join(REPO, '.github', 'runner.Dockerfile')}


def _compiled(top, name, told, source=SOURCE):
    """The library `name` in the folder `top`, compiled of `source` as the words `told` say: its path."""
    from tools.cores import build
    written, library = (os.path.join(top, name + end) for end in ('.c', '.dll' if os.name == 'nt' else '.so'))
    with open(written, 'w', encoding='utf-8') as f:
        f.write(source)
    subprocess.run([build.find_cc() or 'cc', '-shared', '-O2', *HAS_ONE, *told, '-o', library, written], check=True,
                   capture_output=True)
    return library


def test_mujocos_library_contracts_nothing(report):
    """`tools.setup.physics`: a fused multiply-add is counted in a library's own instructions - one where the compiler
    may contract, none where it is told UNCONTRACTED, the instruction there to be had -; this python's MuJoCo's
    library asks the rule nothing more: its wheel's with none in it, the build - counted as a wheel's is, a key's word
    of a file no count -, or a system whose build is not laid yet; each that lays it (LAID_BY) does so by the one
    entry, and where the release has no wheel for a Python (an arm64 Windows) the runner's inputs build MuJoCo's own
    by one entry before the requirements and lay it with them, kept by its key; and setup's own tier brings CMake
    wherever a library may be built (`physics.builds`), the count unread till the wheel is laid."""
    from tools.setup import physics, system
    counts, again = {}, {}
    with tempfile.TemporaryDirectory() as top:
        for name, told in (('may contract', ('-ffp-contract=fast',)), ('told not to', physics.UNCONTRACTED)):
            library = _compiled(top, 'fused_%d' % len(counts), told)
            counts[name] = physics.fused(library)
            physics._marked(library, physics.WAS_BUILT, physics.key())       # laid as built, by the key's word alone
            again[name] = physics.asked(library, keep=False)[0]
    report.check("a fused multiply-add is read in a library's own instructions: one where the compiler may contract, "
                 'none where it is told nothing is contracted', counts == {'may contract': 1, 'told not to': 0}, counts)
    report.check('a file laid as built is counted before it is trusted, whatever its key says: one that fuses is '
                 'built again', again == {'may contract': True, 'told not to': False}, again)
    library = physics.wheel()
    replace, why = physics.asked(library) if library else (False, 'no MuJoCo here')
    report.check("this python's MuJoCo's library asks the rule nothing more: the wheel's with no fused multiply-add in "
                 'it, the build, or a system whose build is not laid yet', not replace, (library, why))
    laid = {}
    for name, path in LAID_BY.items():
        with open(path, encoding='utf-8') as f:
            laid[name] = 'physics.uncontracted()' in f.read()
    report.check('each that lays it - %s - does so by the one entry' % ', '.join(LAID_BY), all(laid.values()), laid)
    with open(LAID_BY["a runner's inputs"], encoding='utf-8') as f:
        inputs = f.read()
    wheeled = {entry: entry in inputs for entry in ('physics.sourced()', 'physics.wheeled()', '--find-links')}
    report.check("where the release has no wheel for a Python, the runner's inputs build MuJoCo's own by one entry, "
                 'kept by its key, and lay it with the requirements', all(wheeled.values())
                 and inputs.index('physics.wheeled()') < inputs.index('--find-links'), wheeled)
    report.check("setup's own tier brings CMake wherever a library may be built, before its wheel is counted",
                 ('cmake' in system.TERMINAL) == physics.builds()
                 and physics.builds() == (physics.here() or platform.system() in physics.REPLACED),
                 (physics.builds(), platform.system()))
    report.check('a build is kept by its source, its flags and its compiler: sixteen digits of them hashed',
                 len(physics.key()) == 16 and physics.kept('x').endswith(os.path.join(physics.FOLDER % physics.key(), 'x'))
                 and physics.RELEASE in physics.SOURCE and len(physics.SOURCE_DIGEST) == 64, physics.key())


def _record(path):
    """The line of pip's record of its files for the file `path` of a package: its name there, its digest, its size."""
    with open(path, 'rb') as f:
        data = f.read()
    digest = base64.urlsafe_b64encode(hashlib.sha256(data).digest()).decode('ascii').rstrip('=')
    return ['%s/%s' % (os.path.basename(os.path.dirname(path)), os.path.basename(path)), 'sha256=' + digest, str(len(data))]


def _as_pip_lays(site, library):
    """A distribution laid in the folder `site` as pip lays one, named otherwise than its package, a copy of `library`
    the package's own: (that copy, the record of its files, a lock that pins it)."""
    package, info = os.path.join(site, 'fakepkg'), os.path.join(site, 'fake_dist-1.0.dist-info')
    os.makedirs(package)
    os.makedirs(info)
    held, record, lock = shutil.copy2(library, package), os.path.join(info, 'RECORD'), os.path.join(site, 'lock.txt')
    for path, text in ((os.path.join(package, '__init__.py'), ''), (os.path.join(info, 'METADATA'), METADATA),
                       (lock, 'fake-dist==1.0\n')):
        with open(path, 'w', encoding='utf-8', newline='\n') as f:
            f.write(text)
    with open(record, 'w', encoding='utf-8', newline='') as f:
        csv.writer(f).writerows([_record(os.path.join(package, '__init__.py')), _record(held),
                                 [os.path.basename(info) + '/RECORD', '', '']])
    return held, record, lock


def _lines(record):
    """The lines of a record of files, each with its own end."""
    with open(record, encoding='utf-8', newline='') as f:
        return f.read().splitlines(keepends=True)


def test_a_library_laid_is_as_its_record_says(report):
    """`replaced.laid`: the build laid in the place of a library as pip lays one is told in the record of the
    distribution that names the file, each other line as it stood, so setup's look at the record (`packages.broken`)
    finds it whole and still names it cut short; and this python's own MuJoCo is as its record says, whoever laid its
    library: read as a broken file, the build is laid over by pip and laid again by the rule at every setup."""
    from tools.setup import packages, physics, replaced
    with tempfile.TemporaryDirectory() as top:
        site, own = os.path.join(top, 'site'), os.path.join(top, 'own.txt')
        library, record, lock = _as_pip_lays(site, _compiled(top, 'wheels', ()))
        built, was = _compiled(top, 'built', physics.UNCONTRACTED, LARGER), _lines(record)
        with open(own, 'w', encoding='utf-8') as f:
            f.write('mujoco==%s\n' % physics.RELEASE)
        sys.path.insert(0, site)
        importlib.invalidate_caches()
        try:
            whole = packages.broken(lock)
            replaced.laid(built, library)
            laid, now, said = packages.broken(lock), _lines(record), ','.join(_record(library)) + '\r\n'
            with open(library, 'r+b') as f:
                f.truncate(1024)
            cut = packages.broken(lock)
        finally:
            sys.path.remove(site)
            importlib.invalidate_caches()
        held = packages.broken(own)
    report.check("a library as pip lays it is whole, and as whole with the build in its place", (whole, laid) == ({}, {}),
                 (whole, laid))
    report.check("the build's digest and size stand in its record, each other line as it stood", now == [
        was[0], said, was[2]] and said != was[1], (was, now))
    report.check('the build cut short is named', cut == {'fake-dist': 'fake-dist: fakepkg/%s another size' % os.path.basename(
        library)}, cut)
    report.check("this python's own MuJoCo is as its record says, whoever laid its library", held == {}, held)
