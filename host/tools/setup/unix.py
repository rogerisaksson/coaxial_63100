#!/usr/bin/env python3
"""Linux and macOS from a clone to the terminal: system packages, .venv, the shared steps.

    ./setup.sh --check        every dependency, nothing installed: the plan (exit 0: nothing outstanding)
    ./setup.sh [--yes]        the plan installed after one yes (--yes: none), then the C cores built
    ./setup.sh --firmware     with the firmware's toolchain and Renode: its images built, run on the emulator
    ./setup.sh --containers   with the gate in containers: the engine, the runner's images, the other architecture's
    ./setup.sh --ollama       with ollama, the server of the robot's language model, and the model this machine carries
    ./setup.sh --warm         the machines' control systems compiled too (tools.sim.warmed)
    ./setup.sh --all          with all of these

setup.sh makes sure of a Python CI runs and hands this its words; setup.ps1 is Windows'. A system's packages are
tools/setup/system.py's: apt, dnf, zypper or pacman (sudo where not root), Homebrew on macOS. The environment is
.venv beside setup.sh, held to host/constraints.txt; what is laid into it is tools/setup/shared.py's, run by its own
python, the same steps setup.ps1 runs. Every shell after: source ./env.sh. Standard library alone: it runs on the
system's Python before .venv is.
"""
import argparse
import os
import platform
import shutil
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
from tools import HOST, REPO  # noqa: E402 - the standard library's alone, as this file runs before .venv
from tools.dev.depends import SETUP_SH  # noqa: E402
from tools.setup import ran, said, system, toolchain  # noqa: E402

MAC = platform.system() == 'Darwin'
VENV = os.path.join(REPO, '.venv')
PYTHON = os.path.join(VENV, 'bin', 'python')
SHARED = os.path.join(HOST, 'tools', 'setup', 'shared.py')
#: The optional areas, each an option; and the optional package sets shared.py lays (tools/setup/packages.py).
AREAS = {'firmware': "the firmware's toolchain and Renode, its images built and run on the emulator",
         'containers': "the gate in containers: the engine, the runner's images, the other architecture emulated",
         'ollama': "ollama, the robot's language model's server, and its model",
         'warm': "the machines' control systems compiled too"}
SETS = {'mesh3d': '3D mesh export and visual diff/delta toolchain', 'leaks': 'memory and resource leak analysis',
        'hangs': 'deadlock and infinite-loop analysis'}
#: Where ollama's own installer and its downloads are.
OLLAMA = ('https://ollama.com/install.sh', 'https://ollama.com/download')


def _arms(need):
    """Whether `need` is the firmware's compiler, and Arm makes one for this machine."""
    return need == toolchain.NEED and toolchain.makes()


def _looked_at(report, args, by):
    """{need: its packages' names} of what the areas of `args` ask of the system that is not here, each need said."""
    needs = system.TERMINAL + (system.FIRMWARE if args.firmware else ()) + (system.GATE if args.containers else ())
    lacks = {need: ' '.join(system.packages(need, by)) for need in needs if not system.stands(need)}
    for need in needs:
        if need in lacks:
            report.row(said.MISSING, need, lacks[need] or (
                "Arm's own, %s" % toolchain.RELEASE if _arms(need) else 'no package of it known here'))
        else:
            report.row(said.OK, need)
    return lacks


def _machine(report):
    """The machine told, and its package manager, None where it has none known here."""
    report.head('machine')
    report.row(said.OK, 'system', '%s %s' % (platform.system(), platform.machine()))
    report.row(said.OK, 'python', '%s  %s' % (platform.python_version(), sys.executable))
    by = system.manager()
    report.row(said.OK if by else said.MISSING, 'package manager', by or 'none of ' + ', '.join(system.MANAGERS))
    return by


def _system(report, args):
    """The system's packages: each need looked at, what is not here installed in one go; False where that failed."""
    by = _machine(report)
    lacks = _looked_at(report, args, by)
    own = {need: names for need, names in lacks.items() if names}
    arms = [need for need in lacks if need not in own and _arms(need)]
    if report.check:
        _planned(report, own, arms)
    _by_hand(report, [need for need in lacks if need not in own and need not in arms])
    return report.check or ((not own or _installed(report, own, by)) and (not arms or toolchain.laid(report)))


def _by_hand(report, needs):
    """What of `needs` no package here lays, left to the person."""
    if needs:
        report.left('xcode-select --install   (the command line tools)' if MAC and needs == ['tools'] else
                    'install by hand: ' + ', '.join(needs))


def _planned(report, own, arms):
    """What would be installed told: the packages {need: their names} `own`, and Arm's compiler for `arms`."""
    if own:
        report.left('system packages: ' + ' '.join(own.values()))
    if arms:
        report.left("%s: Arm's own, %s" % (toolchain.NEED, toolchain.RELEASE))


def _installed(report, own, by):
    """The packages {need: their names} `own` installed by the manager `by`, each need looked at again: whether all are."""
    code = system.installed(own, by)
    for need in own:
        there = code == 0 and system.stands(need)
        report.row(said.DONE if there else said.FAILED, need, 'installed' if there else '%s exit %d' % (by, code))
        if not there:
            report.left('%s: %s failed - read the output above' % (by, own[need]))
    return code == 0


def _environment(report):
    """.venv on this python, its pip current: whether it is there."""
    report.head('environment')
    if os.access(PYTHON, os.X_OK) and ran.asked([PYTHON, '-m', 'pip', '--version'])[0] == 0:
        report.row(said.OK, '.venv', PYTHON)
        return True
    report.row(said.MISSING, '.venv', VENV)
    if report.check:
        report.left("the environment %s: host/requirements.txt held to host/constraints.txt, host itself editable" % VENV)
        return False
    code = subprocess.call([sys.executable, '-m', 'venv', '--clear', VENV]) or subprocess.call(
        [PYTHON, '-m', 'pip', 'install', '-q', '--disable-pip-version-check', '--upgrade', 'pip'])
    report.row(said.FAILED if code else said.DONE, '.venv', 'exit %d' % code if code else PYTHON)
    if code:
        report.left('%s -m venv %s failed - read the output above' % (sys.executable, VENV))
    return code == 0


def _shared(report, steps, args):
    """The steps all systems share, run by .venv's own python, their rows taken in."""
    words = [w for name in SETS if getattr(args, name) for w in ('--with', name)]
    words += ['--check'] if report.check else ['--changes'] if report.changes else []
    report.took([PYTHON, '-X', 'utf8', SHARED, *steps, *words])


def _ollama(report, args):
    """ollama's server by its own installer (brew's on macOS) and the model this machine carries, pulled."""
    report.head('ollama')
    if shutil.which('ollama') is None:
        report.row(said.MISSING, 'ollama', OLLAMA[1])
        if report.check:
            report.left('ollama   (%s)' % OLLAMA[1])
            return
        run = (['brew', 'install', 'ollama'] if MAC else
               ['sh', '-c', 'curl -fsSL %s | sh' % OLLAMA[0]])
        code = subprocess.call(run, stdin=subprocess.DEVNULL)
        report.row(said.FAILED if code else said.DONE, 'ollama', 'exit %d' % code if code else 'installed')
        if code:
            report.left('ollama   (%s)' % OLLAMA[1])
            return
    else:
        report.row(said.OK, 'ollama', shutil.which('ollama'))
    if os.access(PYTHON, os.X_OK):
        _shared(report, ['model'], args)


def _engine(report):
    """The container engine started, this user in its group, before what it carries is asked of it."""
    if platform.system() != 'Linux' or report.check or ran.asked(['docker', 'info'])[0] == 0:
        return
    for run in (['systemctl', 'enable', '--now', 'docker'], ['usermod', '-aG', 'docker', os.environ.get('USER', '')]):
        subprocess.call([*system.root(), *run], stdin=subprocess.DEVNULL)
    if ran.asked(['docker', 'info'])[0]:
        report.row(said.NOTE, 'container engine', "this login is not in the engine's group yet")
        report.left('sign out and in once: the docker group reaches a login as it signs in', later=True)


def _looked(report, args):
    """Every dependency in its order, each after what it needs: looked at where the report checks, else laid."""
    if not _system(report, args):
        return
    if not _environment(report):
        return
    _shared(report, ['hooks', 'path', 'packages', *(['emulator'] if args.firmware else [])], args)
    if args.ollama:
        _ollama(report, args)
    if args.containers:
        _engine(report)
        _shared(report, ['containers'], args)


def _built(report, args):
    """What was laid built and asked: the cores, the images, the control systems, a suite."""
    steps = ['cores'] + (['firmware', 'emulated'] if args.firmware else []) + ['notebooks', 'suite']
    _shared(report, steps, args)
    if args.warm:
        report.head('control systems')
        report.row(said.DOING, 'control systems', 'compiled')
        code = subprocess.call([PYTHON, '-X', 'utf8', '-m', 'tools.sim.warmed'], cwd=HOST)
        report.row(said.FAILED if code else said.DONE, 'control systems', 'exit %d' % code if code else 'compiled')
        if code:
            report.left('python -m tools.sim.warmed failed - run it in host/')


def _approved(report, yes):
    """The plan said, and one question for all of it; `yes` answers it."""
    report.head('plan')
    for n, what in enumerate(report.todo, 1):
        print('  %d. %s' % (n, what))
    if yes:
        return True
    try:
        return input('  install all of it?  [y/N] ').strip().lower() in ('y', 'yes')
    except EOFError:
        print('  (no console to ask on - taking that as no)')
        return False


def _summary(report):
    """What is left, and what comes after."""
    report.changes = False
    report.head('next')
    if not report.todo:
        print('  nothing outstanding.')
    for n, what in enumerate(report.todo, 1):
        print('  %d. %s' % (n, what))
    if report.later:
        print('\n  optional, nothing here needs them:\n' + '\n'.join('    - ' + what for what in report.later))
    print('\n  every shell: source ./env.sh      the terminal: ./system_terminal.sh')


def _parsed(argv):
    """The words of setup.sh: --all names every area."""
    parser = argparse.ArgumentParser(prog=SETUP_SH, description=(__doc__ or '').split('\n', 1)[0])
    parser.add_argument('--check', action='store_true', help='every dependency, nothing installed: the plan')
    parser.add_argument('--yes', action='store_true', help='the plan installed without asking')
    parser.add_argument('--all', action='store_true', help='with every area: ' + ', '.join(AREAS))
    for name, what in (AREAS | SETS).items():
        parser.add_argument('--' + name, action='store_true', help=what)
    args = parser.parse_args(argv)
    if args.all:
        for name in AREAS:
            setattr(args, name, True)
    return args


def main(argv=None):
    if platform.system() not in ('Linux', 'Darwin'):
        raise SystemExit('setup.sh: %s is neither Linux nor macOS - on Windows: setup.ps1' % platform.system())
    args = _parsed(argv)
    toolchain.on_path()
    report = said.Report(check=True)
    _looked(report, args)
    if report.todo and not args.check and _approved(report, args.yes):
        report = said.Report(changes=True)
        _looked(report, args)
    if not args.check and not report.todo:
        _built(report, args)
    _summary(report)
    return 1 if report.todo else 0


if __name__ == '__main__':
    sys.exit(main())
