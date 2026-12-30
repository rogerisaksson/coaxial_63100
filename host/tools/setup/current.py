#!/usr/bin/env python3
"""What setup laid, held to what the checkout asks: a record of the inputs, looked at where one moved.

    python -X utf8 host/tools/setup/current.py           # the look as JSON; the record kept where nothing is behind
    python -X utf8 host/tools/setup/current.py --keep    # the record kept as the inputs stand: a whole setup's end

A shell says COAXIAL_LAID (tools/dev/shell.py) where all the terminal runs on is here (`lacks`) and the record holds
setup's inputs as they stand (`held`): a few small files summed, a millisecond. Where one moved - a pull of the lock or
its recipe, the firmware toolchain's pins, MuJoCo's build rule, another Python - the install page asks `looked`:
setup's own looks at the lock's pins of what is installed (tools/dev/depends.py), host's own install and the bundles at
the versions .settings pins, and MuJoCo's library as setup's own row counts it (tools/setup/physics.py `asked`): one
its rule would lay anew is behind. Nothing behind keeps the record anew and nothing is asked. The host's C cores are no
input: each library is kept by its sources', headers' and flags' bytes (tools/cores/build.py), and the terminal's boot
screen builds one that is not current. Linux' Arm compiler and Renode are none either: setup lays them only where none
stands, a moved release or not. Standard library alone.
"""
import glob
import importlib.util
import json
import os
import re
import shutil
import sys
import zlib

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
from tools import HOST, REPO  # noqa: E402 - the standard library's alone, as a shell's python runs this
from tools.dev import pythons  # noqa: E402
from tools.setup.ran import KEPT  # noqa: E402

#: The modules the terminal imports, each by the name of its package: one not found, and the terminal does not open.
NEEDS = ('numpy', 'rich', 'mujoco', 'scipy', 'yaml', 'serial', 'PIL', 'psutil', 'matplotlib', 'wgpu')
#: The compilers the host's C cores are built by, the first found taken (tools/cores/build.py): where none is here and
#: no core is built, no core is.
COMPILERS = ('gcc', 'clang', 'cc')
#: The bundles' pins, the platforms of them a Windows build takes, and where ST's bundle manager lays them - as
#: setup/toolchain.ps1's Install-ProjectBundles reads them; the editor's program that builds with them.
PINS, PLATFORMS = '.settings/bundles-lock.store.json', ('x86_64-windows', 'all')
BUNDLES, BUILDS_BY = os.path.join(os.environ.get('LOCALAPPDATA', ''), 'stm32cube', 'bundles'), 'cube-cmake'
#: What setup lays by, each input its files from the checkout's top: the lock and the recipe of the packages, the
#: firmware toolchain's pins, MuJoCo's own build where no wheel serves (tools/setup/physics.py).
INPUTS = {'packages': ('host/constraints.txt', 'host/requirements.txt', 'host/pyproject.toml',
                       'host/tools/dev/environment.py'),
          'toolchain': (PINS,),
          'physics': ('host/tools/setup/physics.py',)}
#: The record, in setup's own folder out of git.
RECORD = os.path.join(KEPT, 'laid.json')
#: What `depends.unpinned` says of one installed at another version than the lock pins.
LOCKED = re.compile(r'(\S+) (\S+) \(locked (.+)\)$')


def _path(name, root=REPO):
    """`name`, a path from the top of the checkout `root` written with '/', or one of its own."""
    return name if os.path.isabs(name) else os.path.join(root, *name.split('/'))


def summed(names, root=REPO):
    """The files `names` of the checkout `root`, one after another, as one CRC-32 and their bytes' count - a change's
    look, not a guard against one made to pass, and no OpenSSL loaded (hashlib's 9 ms) -: a file that is not there
    adds none. Another checkout's - a host laid from git (tools/target/hosts.py) - is summed alike."""
    crc, size = 0, 0
    for name in names:
        try:
            with open(_path(name, root), 'rb') as f:
                data = f.read()
        except OSError:
            data = b''
        data += b'\0'                                   # a file's end: bytes moved between two files move the sum
        crc, size = zlib.crc32(data, crc), size + len(data)
    return '%08x %d' % (crc, size)


def _processor():
    """The processor this python is built for: Windows' interpreter says it in its version, uname elsewhere - never
    `platform.machine`, which asks Windows' management service and takes 0.2 s."""
    import sysconfig
    return sysconfig.get_platform() if sys.platform == 'win32' else os.uname().machine


def digests():
    """{input: what it is now}: the python this runs on - its bytecode's tag, its system and processor -, then each of
    INPUTS by its files' bytes (`summed`)."""
    return {'python': '%s %s %s' % (sys.implementation.cache_tag, sys.platform, _processor()),
            **{part: summed(names) for part, names in INPUTS.items()}}


def kept():
    """The record a whole setup or a look with nothing behind kept: {input: what it was}, {} where there is none."""
    try:
        with open(RECORD, encoding='utf-8') as f:
            told = json.load(f)
    except (OSError, ValueError):
        return {}
    return told if isinstance(told, dict) else {}


def held():
    """Whether the record holds every input as it stands now."""
    return kept() == digests()


def moved():
    """The inputs the record does not hold as they stand, in their order."""
    was = kept()
    return [part for part, now in digests().items() if was.get(part) != now]


def keep():
    """The record written whole as the inputs stand: its path."""
    os.makedirs(os.path.dirname(RECORD), exist_ok=True)
    part = RECORD + '.part'
    with open(part, 'w', encoding='utf-8', newline='\n') as f:
        json.dump(digests(), f, indent=1)
        f.write('\n')
    os.replace(part, RECORD)
    return RECORD


def lacks():
    """What the terminal runs on that is not here, a line each: a python CI runs, the modules the terminal imports, the
    host's C cores built once or a compiler to build them by. None: the terminal opens."""
    runs, told = pythons.gate(), []
    if not runs or not runs[0] <= sys.version_info[:2] <= runs[-1]:
        told.append('python %d.%d.%d is not one CI runs: %s' % (*sys.version_info[:3], ' to '.join(
            dict.fromkeys('%d.%d' % v for v in runs[:1] + runs[-1:])) or 'the gate names none'))
    told += ['the module %s is not installed' % name for name in NEEDS if importlib.util.find_spec(name) is None]
    if not glob.glob(os.path.join(REPO, 'build', 'hosttest', 'stand_*')) and not any(map(shutil.which, COMPILERS)):
        told.append('no C compiler here, and no host core built')
    return told


def _unpinned(item, asked):
    """A line of what `depends.unpinned` says, `item`; `asked` {distribution: what host/requirements.txt asks}."""
    import importlib.metadata as metadata
    off = LOCKED.match(item)
    if off:
        return '%s %s is installed, the lock pins %s' % off.groups()
    dist = item.split('[')[0]
    try:
        have = metadata.version(dist)
    except metadata.PackageNotFoundError:
        return '%s is not installed' % item
    return '%s %s is installed, host/requirements.txt asks %s' % (item, have, asked.get(dist, 'another'))


def unbundled(pins=PINS, root=BUNDLES, builds=None):
    """The firmware toolchain's bundles the `pins` file pins and `root` holds no folder of, a line each - where a build
    takes them (`builds`; unsaid: on Windows, with cube-cmake on PATH or a bundle laid - cmake builds with them on an
    arm64 one, where the editor has no cube-cmake; winget's toolchain lays none), as setup.ps1 looks at them."""
    builds = os.name == 'nt' and (shutil.which(BUILDS_BY) is not None or os.path.isdir(root)) if builds is None else builds
    if not builds:
        return []
    try:
        with open(_path(pins), encoding='utf-8') as f:
            resolved = json.load(f).get('resolved', [])
    except (OSError, ValueError, AttributeError):
        return []
    return ['%s %s is not here, the version %s pins' % (pin['name'], pin['version'], PINS) for pin in resolved
            if pin.get('platform') in PLATFORMS and not os.path.isdir(os.path.join(root, pin['name'], pin['version']))]


def set_up():
    """Whether setup laid this python before: host itself installed in it."""
    import importlib.metadata as metadata
    from tools.setup.packages import OWN
    try:
        metadata.version(OWN)
    except metadata.PackageNotFoundError:
        return False
    return True


def behind(lock=None):
    """What setup laid that the checkout asks otherwise now, a line each: each distribution off what
    host/requirements.txt asks or the lock pins (the lock's file `lock`: this machine's, unsaid), host's own packages
    its install does not map, MuJoCo's library where its rule would lay it anew (`physics.asked`, nothing kept of it),
    the bundles off their pins (`unbundled`)."""
    from tools.dev import depends
    from tools.dev.environment import REQUIREMENTS, lock as locked
    from tools.setup import packages, physics
    requirements = os.path.join(HOST, REQUIREMENTS)
    asked = {dist: spec for dist, _extras, spec in depends.asked(requirements)}
    told = [_unpinned(item, asked) for item in depends.unpinned(requirements, lock or locked())]
    stale = packages.stale()
    told += ['the install of host/ maps none of %s' % ', '.join(stale)] if stale else []
    library = physics.wheel()
    anew, why = physics.asked(library, keep=False) if library else (False, '')
    told += ['%s: %s' % (physics.NAME, why)] if anew else []
    return told + unbundled()


def _norm(path):
    """`path` as the file system tells paths apart."""
    return os.path.normcase(os.path.realpath(path))


def _under(path, roots):
    """Whether `path`, made `_norm`, is one of `roots` or in one."""
    return any(path == root or path.startswith(root + os.sep) for root in roots)


def _counted(installed):
    """Whether a module's file counts as installed here, its path made `_norm`: under `installed` where told, else
    under neither the checkout nor Python's own library - a site-packages folder in that library counts."""
    import site
    import sysconfig
    if installed is not None:
        roots = [_norm(p) for p in installed]
        return lambda path: _under(path, roots)
    own, std = [_norm(REPO)], [_norm(sysconfig.get_paths()[k]) for k in ('stdlib', 'platstdlib')]
    sites = [_norm(p) for p in [*site.getsitepackages(), site.getusersitepackages()]]
    return lambda path: not _under(path, own) and (_under(path, sites) or not _under(path, std))


def _ran(fault, counts):
    """The modules being run where `fault` was raised, the outermost first: those whose file `counts`."""
    names, step = [], fault.__traceback__
    while step is not None:
        code = step.tb_frame.f_code
        if code.co_name == '<module>' and not code.co_filename.startswith('<') and counts(_norm(code.co_filename)):
            names.append(str(step.tb_frame.f_globals.get('__name__', '')))
        step = step.tb_next
    return names


def failing(fault, installed=None):
    """'<module> fails to import: <why>' of `fault`, raised as the terminal imported its modules, where a module
    installed here raised it - the innermost one being run that the checkout did not write (`_counted`) - or an
    ImportError names one; None where the checkout's own code raised it, or a module of the checkout's own names."""
    import importlib.metadata as metadata
    names = _ran(fault, _counted(installed))
    named = fault.name if isinstance(fault, ImportError) else None
    top = (names[-1] if names else named or '').split('.')[0]
    if not top or any(os.path.exists(os.path.join(HOST, top + end)) for end in ('', '.py')):
        return None
    made = sorted(set(metadata.packages_distributions().get(top, [])))     # one a folder that holds it
    shown = ' (%s)' % ', '.join(made) if made and made != [top] else ''
    return '%s%s fails to import: %s' % (top, shown, str(fault) or type(fault).__name__)


def looked():
    """{'set_up', 'runs', 'behind'} of this python: whether setup laid it before, whether the terminal opens on it as it
    is, what is behind (`lacks`' and `behind`'s lines); the record kept where setup laid it and nothing is behind."""
    lacked = lacks()
    told = {'set_up': set_up(), 'runs': not lacked, 'behind': lacked}
    if not told['set_up']:
        return told
    told['behind'] = lacked + behind()
    if not told['behind']:
        keep()
    return told


def main(argv=None):
    import argparse
    parser = argparse.ArgumentParser(description=(__doc__ or '').split('\n', 1)[0])
    parser.add_argument('--keep', action='store_true', help='the record kept as the inputs stand, nothing looked at')
    args = parser.parse_args(argv)
    print(keep() if args.keep else json.dumps(looked()))
    return 0


if __name__ == '__main__':
    sys.exit(main())
