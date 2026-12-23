#!/usr/bin/env python3
"""What setup lays, as tasks: each what it waits for, what it must have to itself, who runs it.

    python -X utf8 host/tools/setup/tasks.py compiler packages cores -- -SkipDriver     # setup.ps1's way in

TASKS is the whole of it on every system: a run takes those it needs by name, and one a run has not is passed over in
what the others wait for. A task is run by setup.ps1 as an area of its own (-Area), by unix.py as a step of its own
(--step), or by shared.py, on the python setup lays into; the two in EARLY need none of its packages and are run by the
python that runs this - on a machine with none of its own, the one setup fetched (setup/python.txt). One package manager
at a time: each holds a lock, and on Windows its installers write the user's PATH. ST's `cube` is one program with one
store, which nothing says may be filled by two at once. Told side by side by tools/setup/abreast.py. Standard library
alone.
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
from tools import HOST, REPO  # noqa: E402 - the standard library's alone, as this runs before what it installs
from tools.setup import abreast, ran, said, shells, system, toolchain  # noqa: E402
from tools.setup.abreast import Task  # noqa: E402

#: What one task at a time may have: the system's package manager, ST's bundle manager.
MANAGER, CUBE = 'package manager', 'cube'
#: Every task, the first that may begin first: a python before all, as most of the rest is laid into it. The packages
#: wait for the compiler: their last steps ask the robot's own machine - whether its eyes make a renderer -, whose C is
#: built as it is imported, and a new Windows lays its compiler by a manager it lays first. The images wait for the
#: packages too: their build reads the board's own modules (`coaxial`), which load numpy.
TASKS = (
    Task('python', holds=(MANAGER,)),
    Task('arm'),
    Task('emulator', shows=('emulator', 'Renode')),
    Task('policy'),
    Task('environment', ('system',)),
    Task('path', ('python', 'environment', 'manager'), (MANAGER,), ('shells', shells.FOUND)),
    Task('packages', ('python', 'environment', 'compiler'), shows=('python packages', 'requirements', 'pip install -e host/')),
    Task('manager', holds=(MANAGER,)),
    Task('system', ('manager',), (MANAGER,)),
    Task('git', ('manager',), (MANAGER,)),
    Task('hooks', ('git', 'system')),
    Task('editor', ('manager',), (MANAGER,)),
    Task('compiler', ('manager',), (MANAGER,)),
    Task('cross', ('manager',), (MANAGER,)),
    Task('toolchain', ('manager',), (MANAGER,)),
    Task('bundles', ('editor',), (CUBE,)),
    Task('extensions', ('editor',)),
    Task('driver', ('bundles',), (CUBE,)),
    Task('cores', ('packages', 'compiler'), shows=('host cores', 'host cores')),
    Task('meshes', ('packages', 'compiler'), shows=('drawings', 'robot meshes')),
    Task('firmware', ('python', 'environment', 'packages', 'cross', 'arm', 'toolchain', 'bundles', 'driver'),
         shows=('firmware', 'image Debug', 'image Release')),
    Task('emulated', ('packages', 'cores', 'firmware', 'emulator'), shows=('emulated board', 'image on Renode')),
    Task('notebooks', ('packages', 'cores'), shows=('notebooks', 'notebooks')),
    Task('suite', ('packages', 'cores'), shows=('checks', 'host test suite')),
)
#: Who runs what: setup.ps1's areas, unix.py's steps, the steps both systems share that need no package of the host's.
AREAS = ('python', 'policy', 'manager', 'git', 'editor', 'compiler', 'toolchain', 'bundles', 'extensions', 'driver')
STEPS = ('manager', 'system', 'cross', 'arm', 'environment')
EARLY = ('hooks', 'emulator')
#: What follows whatever was laid: built of it, and asked.
BUILT = ('cores', 'meshes', 'firmware', 'emulated', 'notebooks', 'suite')
#: The environment on Linux and macOS, beside setup.sh, and its python; the steps' own files.
VENV = os.path.join(REPO, '.venv')
PYTHON = os.path.join(VENV, 'bin', 'python')
SHARED, UNIX, SETUP = (os.path.join(HOST, 'tools', 'setup', 'shared.py'), os.path.join(HOST, 'tools', 'setup', 'unix.py'),
                       os.path.join(REPO, 'setup.ps1'))


def interpreter():
    """The python setup lays into: .venv's on Linux and macOS; on Windows this one, or the one laid while the page's own
    runs this, as setup.ps1 kept it."""
    if not shells.WINDOWS:
        return PYTHON
    if os.path.realpath(sys.executable).startswith(os.path.realpath(ran.KEPT)) and os.path.exists(shells.LAID_INTO):
        with open(shells.LAID_INTO, encoding='utf-8') as f:
            return f.read().strip()
    return sys.executable


def command(name, words=(), shared=()):
    """The program that runs the task `name`: an area or a step of this system's setup with its own `words`, or a step
    both share with `shared`'s. What is there already is unsaid but by what is built, which is asked each time."""
    if shells.WINDOWS and name in AREAS:
        return ['powershell', '-NoProfile', '-ExecutionPolicy', 'Bypass', '-File', SETUP, '-Area', name, *words]
    if not shells.WINDOWS and name in STEPS:
        return [sys.executable, '-X', 'utf8', UNIX, '--step', name, *words]
    runs = sys.executable if name in EARLY else interpreter()
    return [runs, '-X', 'utf8', SHARED, name, *([] if name in BUILT else ['--changes']),
            *(shared if name == 'packages' else ())]


def environment():
    """What a task begins with: host/ where python finds its modules before it is installed, and on its PATH what a task
    before it laid - Homebrew's folder, Arm's compiler, on Windows what an installer put on the registry's PATH."""
    system.on_path()
    toolchain.on_path()
    env = dict(os.environ, PYTHONPATH=HOST, PYTHONUTF8='1', PYTHONUNBUFFERED='1')
    if shells.WINDOWS:
        held = {os.path.normcase(folder) for folder in env['PATH'].split(os.pathsep)}
        new = [folder for folder in shells.folders() if os.path.normcase(folder) not in held]
        env['PATH'] = os.pathsep.join([env['PATH'], *new])
    return env


def laid(names, report, words=(), shared=()):
    """The tasks `names` run side by side, told on `report`: whether all ended whole."""
    ended = abreast.run([task for task in TASKS if task.name in names], lambda name: command(name, words, shared),
                        report, environment)
    return all(ended.values())


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    own, words = (argv[:argv.index('--')], argv[argv.index('--') + 1:]) if '--' in argv else (argv, [])
    parser = argparse.ArgumentParser(description=(__doc__ or '').split('\n', 1)[0])
    parser.add_argument('tasks', nargs='+', choices=[task.name for task in TASKS], help='the tasks; those of no run passed over')
    parser.add_argument('--with', dest='sets', action='append', default=[], help='an optional set of packages too')
    args = parser.parse_args(own)
    laid(args.tasks, said.Report(changes=True, child=True), words, [w for name in args.sets for w in ('--with', name)])
    return 0


if __name__ == '__main__':
    sys.exit(main())
