#!/usr/bin/env python3
"""Linux, macOS and FreeBSD from a clone to the terminal: system packages, .venv, the shared steps.

    ./setup.sh --check        every dependency, nothing installed: the plan (exit 0: nothing outstanding)
    ./setup.sh [--yes]        the plan installed after one yes (--yes: none), then the C cores built
    ./setup.sh --firmware     with the firmware's toolchain and Renode: its images built, run on the emulator
    ./setup.sh --containers   with the gate in containers: the engine, the runner's images, the other architecture's
    ./setup.sh --ollama       with ollama, the server of the robot's language model, and the model this machine carries
    ./setup.sh --warm         the machines' control systems compiled too (tools.sim.warmed)
    ./setup.sh --all          with all of these

setup.sh makes sure of a Python CI runs and hands this its words; setup.ps1 is Windows'. A system's packages are
tools/setup/system.py's: apt, dnf, zypper or pacman (sudo where not root), pkg on FreeBSD, Homebrew on macOS, itself laid
where it is not. The environment is .venv beside setup.sh, held to host/constraints.txt; what is laid into it is tools/setup/
shared.py's, run by its own python, the same steps setup.ps1 runs. What does not wait for another is laid beside it
(tools/setup/tasks.py): each step here is a task's, run by --step. Every shell after: source ./env.sh. Standard library
alone: it runs on the system's Python, or the one setup.sh fetched, before .venv is.
"""
import argparse
import os
import platform
import shutil
import subprocess
import sys
import threading

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
from tools import HOST  # noqa: E402 - the standard library's alone, as this file runs before .venv
from tools.dev.depends import SETUP_SH  # noqa: E402
from tools.setup import ran, said, system, tasks, toolchain  # noqa: E402
from tools.setup.tasks import PYTHON, SHARED, VENV  # noqa: E402

MAC = platform.system() == 'Darwin'
#: The systems this sets up, as a python names them.
SYSTEMS = ('Linux', 'Darwin', 'FreeBSD')
#: The optional areas, each an option; and the optional package sets shared.py lays (tools/setup/packages.py).
AREAS = {'firmware': "the firmware's toolchain and Renode, its images built and run on the emulator",
         'containers': "the gate in containers: the engine, the runner's images, the other architecture emulated",
         'ollama': "ollama, the robot's language model's server, and its model",
         'warm': "the machines' control systems compiled too"}
SETS = {'mesh3d': '3D mesh export and visual diff/delta toolchain', 'leaks': 'memory and resource leak analysis',
        'hangs': 'deadlock and infinite-loop analysis'}
#: Where ollama's own installer and its downloads are.
OLLAMA = ('https://ollama.com/install.sh', 'https://ollama.com/download')


#: How often sudo is told again that an administrator said yes, s: it forgets after minutes.
FRESH_S = 60


def _arms(need):
    """Whether `need` is the firmware's compiler, and Arm makes one for this machine."""
    return need == toolchain.NEED and toolchain.makes()


def _needs(args):
    """What the areas of `args` ask of the system."""
    return system.TERMINAL + (system.FIRMWARE if args.firmware else ()) + (system.GATE if args.containers else ())


def _looked_at(report, needs, by):
    """{need: its packages' names} of `needs` not here, each said."""
    lacks = {need: ' '.join(system.packages(need, by)) for need in needs if not system.stands(need)}
    for need in needs:
        if need in lacks:
            report.row(said.MISSING, need, lacks[need] or (
                "Arm's own, %s" % toolchain.RELEASE if _arms(need) else 'no package of it known here'))
        else:
            report.row(said.OK, need)
    return lacks


def _machine(report):
    """The machine told, and the package manager its packages come by: Homebrew on a Mac, there yet or not, None where
    a Linux has none known here."""
    report.head('machine')
    report.row(said.OK, 'system', '%s %s' % (platform.system(), platform.machine()))
    report.row(said.OK, 'python', '%s  %s' % (platform.python_version(), sys.executable))
    by = system.manager()
    if MAC and by is None:
        report.row(said.MISSING, system.BREW, 'lays the rest, the command line tools with itself')
        report.left('%s   (%s)' % (system.BREW, system.BREW_AT))
        return 'brew'
    report.row(said.OK if by else said.MISSING, 'package manager', by or 'none of ' + ', '.join(system.MANAGERS))
    return by


def _system(report, args):
    """What the system lacks told, the plan's own lines; the tasks that lay it."""
    by = _machine(report)
    lacks = _looked_at(report, _needs(args), by)
    own = {need: names for need, names in lacks.items() if names}
    arms = [need for need in lacks if need not in own and _arms(need)]
    _planned(report, own, arms)
    brews = MAC and system.manager() is None            # the command line tools come with it
    _by_hand(report, [need for need in lacks if need not in (*own, *arms) and not (brews and need == 'tools')])
    return _tasked(own, by, brews) + ['arm'] * bool(arms)


def _tasked(own, by, brews):
    """The tasks that lay the packages `own` by the manager `by`, itself first where it `brews` or keeps lists."""
    apart = [need in system.TERMINAL for need in own]
    laid = ['system'] * any(apart) + ['cross'] * (not all(apart))
    return ['manager'] * bool(brews or laid and system.MANAGERS[by or ''][0]) + laid


def _by_hand(report, needs):
    """What of `needs` no package here lays, left to the person."""
    if needs:
        report.left('xcode-select --install   (the command line tools)' if needs == ['tools'] else
                    'install by hand: ' + ', '.join(needs))


def _planned(report, own, arms):
    """What would be installed told: the packages {need: their names} `own`, and Arm's compiler for `arms`."""
    if own:
        report.left('system packages: ' + ' '.join(own.values()))
    if arms:
        report.left("%s: Arm's own, %s" % (toolchain.NEED, toolchain.RELEASE))


def _manager(report, _args):
    """The package manager made ready: Homebrew laid on a Mac without it, another's lists brought up to date."""
    report.head('machine')
    by = system.manager()
    if by is not None:
        _listed(report, by)
        return
    report.row(said.DOING, system.BREW, 'the command line tools with it: minutes')
    code = system.brewed()
    there = code == 0 and system.manager() is not None
    report.row(said.DONE if there else said.FAILED, system.BREW, system.manager() if there else 'exit %d' % code)
    if not there:
        report.left('%s failed - read the output above' % system.BREW)


def _listed(report, by):
    """The lists of the manager `by` brought up to date. One source that does not answer is told and no fault: what is
    laid by the lists that came is looked at once it is."""
    report.row(said.DOING, 'package lists', by)
    code = system.listed(by)
    report.row(said.NOTE if code else said.DONE, 'package lists',
               '%s exit %d: not all came, on by those that did' % (by, code) if code else by)


def _packages(report, needs):
    """The packages of `needs` that are not here installed in one go, each need looked at again."""
    by = system.manager()
    own = [need for need in needs if not system.stands(need) and system.packages(need, by)]
    if not own:
        return
    report.head('machine')
    for need in own:
        report.row(said.DOING, need, ' '.join(system.packages(need, by)))
    code = system.installed(own, by)
    toolchain.on_path()                                 # a port's compiler is in a folder of its own
    for need in own:
        there = code == 0 and system.stands(need)
        report.row(said.DONE if there else said.FAILED, need, 'installed' if there else '%s exit %d' % (by, code))
        if not there:
            report.left('%s: %s failed - read the output above' % (by, ' '.join(system.packages(need, by))))


def _environment(report, _args=None):
    """.venv on this python, its pip current."""
    report.head('environment')
    if os.access(PYTHON, os.X_OK) and ran.asked([PYTHON, '-m', 'pip', '--version'])[0] == 0:
        report.row(said.OK, '.venv', PYTHON)
        return
    report.row(said.MISSING, '.venv', VENV)
    if report.check:
        report.left("the environment %s: host/requirements.txt held to host/constraints.txt, host itself editable" % VENV)
        return
    code = subprocess.call([sys.executable, '-m', 'venv', '--clear', VENV]) or subprocess.call(
        [PYTHON, '-m', 'pip', 'install', '-q', '--disable-pip-version-check', '--upgrade', 'pip'])
    report.row(said.FAILED if code else said.DONE, '.venv', 'exit %d' % code if code else PYTHON)
    if code:
        report.left('%s -m venv %s failed - read the output above' % (sys.executable, VENV))


#: The tasks this lays (tasks.STEPS), each run by itself: --step.
STEP = {'manager': _manager, 'environment': _environment, 'arm': lambda report, _args: toolchain.laid(report),
        'system': lambda report, _args: _packages(report, system.TERMINAL),
        'cross': lambda report, args: _packages(report, [need for need in _needs(args) if need not in system.TERMINAL])}


def _shared(report, steps, args):
    """The steps all systems share, run by .venv's own python, their rows taken in."""
    words = [w for name in SETS if getattr(args, name) for w in ('--with', name)]
    words += ['--check'] if report.check else ['--changes'] if report.changes else []
    report.took([PYTHON, '-X', 'utf8', SHARED, *steps, *words])


def _ollama_laid(report):
    """Whether ollama is here, laid where it was not."""
    found = shutil.which('ollama')
    if found is not None:
        report.row(said.OK, 'ollama', found)
        return True
    report.row(said.MISSING, 'ollama', OLLAMA[1])
    if report.check:
        report.left('ollama   (%s)' % OLLAMA[1])
        return False
    run = (['brew', 'install', 'ollama'] if MAC else
           ['sh', '-c', 'curl -fsSL %s | sh' % OLLAMA[0]])
    code = subprocess.call(run, stdin=subprocess.DEVNULL)
    report.row(said.FAILED if code else said.DONE, 'ollama', 'exit %d' % code if code else 'installed')
    if code:
        report.left('ollama   (%s)' % OLLAMA[1])
    return not code


def _ollama(report, args):
    """ollama's server by its own installer (brew's on macOS) and the model this machine carries, pulled."""
    report.head('ollama')
    if not _ollama_laid(report):
        return
    if os.access(PYTHON, os.X_OK):
        _shared(report, ['model'], args)


def _engine(report):
    """The container engine started, this user in its group, before what it carries is asked of it: a command that
    fails told as it said, and the group named as the cause only where both held and the engine still does not
    answer this login - the group reaches a login as it signs in."""
    if platform.system() != 'Linux' or report.check or ran.asked(['docker', 'info'])[0] == 0:
        return
    held = True
    for run in (['systemctl', 'enable', '--now', 'docker'], ['usermod', '-aG', 'docker', os.environ.get('USER', '')]):
        code, words = ran.asked([*system.root(), *run])
        if code:
            held = False
            last = words.strip().splitlines()[-1:] or ['no word']
            report.row(said.FAILED, 'container engine', '%s: exit %d, %s' % (' '.join(run), code, last[0]))
            report.left(' '.join([*system.root(), *run]))
    if held and ran.asked(['docker', 'info'])[0]:
        report.row(said.NOTE, 'container engine', "this login is not in the engine's group yet")
        report.left('sign out and in once: the docker group reaches a login as it signs in', later=True)


def _looked(report, args):
    """Every dependency looked at: the tasks that lay what is not here, none where nothing is outstanding."""
    tasked = _system(report, args)
    _environment(report)
    if os.access(PYTHON, os.X_OK):
        _shared(report, ['hooks', 'path', 'packages', *(['emulator'] if args.firmware else [])], args)
        _beside(report, args)
    return (*tasked, 'environment', 'hooks', 'path', 'packages', 'emulator') if report.todo else ()


def _beside(report, args):
    """The areas no terminal waits for, one after another: the language model's server, the gate in containers."""
    if args.ollama:
        _ollama(report, args)
    if args.containers:
        _engine(report)
        _shared(report, ['containers'], args)


def _laid(report, args, names):
    """The tasks `names` and those built of them, side by side, then what no terminal waits for."""
    names = {*names, *tasks.BUILT} - (set() if args.firmware else {'cross', 'arm', 'emulator', 'firmware', 'emulated'})
    if args.containers:
        names.add('cross')
    if not system.allowed(_needs(args)):
        report.left("an administrator's yes, for the system's packages")
        return
    ended = threading.Event()
    threading.Thread(target=_kept_allowed, args=(ended,), name='sudo-fresh', daemon=True).start()
    try:
        tasks.laid(names, report, ['--' + name for name in (*AREAS, *SETS) if getattr(args, name)],
                   [w for name in SETS if getattr(args, name) for w in ('--with', name)])
    finally:
        ended.set()
    if names & {'environment'}:
        _beside(report, args)
    if args.warm:
        _warmed(report)


def _kept_allowed(ended):
    """An administrator's yes kept fresh till `ended`, where one was asked."""
    while system.root() and not ended.wait(FRESH_S):
        ran.asked(['sudo', '-n', '-v'])


def _warmed(report):
    """The machines' control systems compiled."""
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
    parser.add_argument('--step', choices=sorted(STEP), help=argparse.SUPPRESS)      # a task, run by tasks.py
    parser.add_argument('--all', action='store_true', help='with every area: ' + ', '.join(AREAS))
    for name, what in (AREAS | SETS).items():
        parser.add_argument('--' + name, action='store_true', help=what)
    args = parser.parse_args(argv)
    if args.all:
        for name in AREAS:
            setattr(args, name, True)
    return args


def main(argv=None):
    if platform.system() not in SYSTEMS:
        raise SystemExit('setup.sh: %s is none of Linux, macOS and FreeBSD - on Windows: setup.ps1' % platform.system())
    args = _parsed(argv)
    toolchain.on_path()
    system.on_path()
    if args.step:
        STEP[args.step](said.Report(changes=True, child=True), args)
        return 0
    report = said.Report(check=True)
    names = _looked(report, args)
    lays = not args.check and (not names or _approved(report, args.yes))
    if lays:
        report = said.Report(changes=True)
        _laid(report, args, names)
    if lays and not report.todo:                        # whole: the launcher asks nothing till an input moves
        _shared(report, ['kept'], args)
    _summary(report)
    return 1 if report.todo else 0


if __name__ == '__main__':
    sys.exit(main())
