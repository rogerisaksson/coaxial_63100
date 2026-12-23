"""How a guest is driven once its ssh answers: a Unix as its root, a Windows as its Administrator.

    ways = guest_ways.WAYS[row.system]              # its commands: a tar read, a tar written, a last line, a shutdown
    steps = guest_ways.steps(name, row, args)       # the new machine's run there, a command and what tells of it each
    files = guest_ways.laid(name, row)              # what a person's machine has before the clone, fetched and sent in

Each system's run is what a new machine of it is tried by (RUNS). FreeBSD: what a person's has before the clone, by
pkg, then tools/dev/fresh.py from the install page to the front page. What holds there, measured: setup from nothing
to the front page (fresh.py's six steps), the firmware's images, the twelve host cores unwarned, the host's own suite
and the libm suite, MuJoCo stepping. What does not yet, each by its measured reason, so the relay's parts are not run
there: the robot's law in C asks numpy's own OpenBLAS beside it, and a numpy built of its source there carries none;
no CAD kernel is made for the system, so nothing of the robot is drawn; MuJoCo's Python takes a renderer by EGL on
Linux alone; Renode has no build there. Windows Server: git by its installer and a python to drive, sent in; the tree
made a repository as a relay's container makes one; fresh.py; then one part of the gate's Windows rows on what setup
laid, a command a sign-in, as each finds what the one before put on the machine's PATH. Windows on Arm, emulated: the
arm64 Python and the gate's own compiler for it laid, and both asked who they are. Standard library alone.
"""
import os
from typing import Callable, NamedTuple

from tools import REPO
from tools.cores.compiler import ISA_VAR
from tools.dev.fresh import SAID
from tools.dev.guest_rows import LAID
from tools.dev.linux_fresh import WORK


class Ways(NamedTuple):
    """How one system is asked once it answers. `work`: where the tree is unpacked. `run`: a command as the one with
    the machine's whole say takes it. `there`: a command that does nothing. The system's commands: `unpacks` a folder
    made and a tar read into it, `packs` names under a folder written as a tar, `tails` a file's last line, `stops` the
    machine shut down with its disk whole, `enters` a command run in a folder. `built`: what a run builds that the
    next need not build again, each by the name a kept folder holds it under. `licence`: a command that tells when
    the system's licence ends, '' where it has none."""
    work: str
    run: Callable[[str], str]
    there: str
    unpacks: str
    packs: str
    tails: str
    stops: str
    enters: str
    built: dict[str, str]
    licence: str = ''


def rooted(command):
    """`command` as a Unix guest's root runs it, in a shell of its own: the image's root has no password, and who
    signs in may ask."""
    return "su -l root -c '%s'" % command.replace("'", "'\\''")


def plain(command):
    """`command` as a Windows guest's Administrator runs it: who signs in has the machine's whole say."""
    return command


#: The new login's folder in a FreeBSD guest: under it pip's own cache, the wheels it made of the requirements'
#: sources among them - PyPI has no wheel for FreeBSD, and a cold run compiles 43 minutes of them -, and MuJoCo's
#: library. In a Windows guest pip's cache alone: its wheels are fetched, not made.
NEW = '/root/new'
#: Where what is sent into a Windows guest before its run is put, and the folders made of it there: the python that
#: drives a new machine's run, and the gate's compiler.
PUT = 'C:\\laid'
DRIVER, COMPILER = PUT + '\\python', PUT + '\\gcc'
WAYS = {
    'freebsd': Ways(WORK, rooted, 'true', 'mkdir -p {to} && tar -xof - -C {to}', 'tar -cf - -C {under} {names}',
                    'tail -n 1 {path}', 'shutdown -p now', 'cd {to} && {command}',
                    {'pip': NEW + '/.cache/pip', 'mujoco': NEW + '/.local/share/mujoco'}),
    'windows': Ways('C:\\work', plain, 'exit 0', '(if not exist {to} mkdir {to}) && tar -xf - -C {to}',
                    'tar -cf - -C {under} {names}',
                    'powershell -NoProfile -Command "Get-Content -Tail 1 -Encoding utf8 -ErrorAction SilentlyContinue {path}"',
                    'shutdown /s /t 0', 'cd /d {to} && {command}',
                    {'pip': 'C:\\Users\\Administrator\\AppData\\Local\\pip\\Cache'},
                    'cscript //nologo %SystemRoot%\\System32\\slmgr.vbs /xpr'),
}
#: What a person's FreeBSD has before the clone, by its own manager: git, the shell the tree's scripts are in, a python
#: CI runs.
PACKAGES = 'env ASSUME_ALWAYS_YES=yes pkg install -y git bash python314'
#: The robot's C built for the reference's target, stated: a guest has the machine's own processor, AVX-512 on one
#: runner and none on the next, and what its compiler would find is no target of the tree's.
ISA = 'avx2'
#: What setup says as it goes, from the tree's top: its last line tells how far a new machine's run is.
SAID_IN = os.path.relpath(SAID, REPO).replace(os.sep, '/')
#: The logs' folder of a new machine's run, under the tree.
LOGS = 'fresh'
#: An installer of Windows' own kind run with no window and waited for: git's, python.org's.
SILENT = 'start /wait "" {0}\\{1} {2}'
GIT, PYTHON = '/VERYSILENT /NORESTART /NOCANCEL /SP- /SUPPRESSMSGBOXES', '/quiet InstallAllUsers=0 PrependPath=1 Include_test=0'
#: An archive unpacked into a folder of its own, by Windows' own tar.
UNPACKED = '(if not exist {1} mkdir {1}) && tar -xf {0}\\{2} -C {1}'
#: The tree made a repository where it came without one - a worktree's link leads nowhere in a guest -, as a relay's
#: container makes one (tools/dev/linux.py SETUP): a submodule a link in its index, as the variable LINKS tells
#: them to a run, 'commit path' a line.
REPOSITORY = ('if not exist .git\\HEAD (del /q /a .git 2>nul & git -c init.defaultBranch=main init -q && '
              'git -c core.autocrlf=false add -A{links} && git -c user.name=guest -c user.email=guest@localhost commit -qm tree)')
LINKED, LINKS = ' && git update-index --add --cacheinfo 160000,{0},{1}', 'GITLINKS'
#: The gate's part in a Windows guest, on what setup laid: the shell setup's own way in, the cores' target stated.
PART = ('powershell -NoProfile -ExecutionPolicy Bypass -Command ". .\\env.ps1; Set-Location host; '
        "$env:%s = '%s'; python -X utf8 tools\\dev\\run_tests.py {0}; exit $LASTEXITCODE\"" % (ISA_VAR, ISA))
#: The relay's words of that part: one half of the Windows rows' turn at a seed.
SUITES = '--offline --on windows --seed %d --part 1/2'
#: The gate's own pin of the compiler an arm64 Windows builds by: a tool, its sha256, its program, its source a row.
#: And setup's of the python it fetches where a machine has none: a system, a processor, its bytes, its sha256,
#: where it is.
INPUTS = os.path.join(REPO, '.github', 'inputs_windows_arm64.txt')
PYTHONS = os.path.join(REPO, 'setup', 'python.txt')


def _table(path):
    """The rows of the table at `path`, in their fields: [] where the tree has none - comments and blank lines left out."""
    if not os.path.exists(path):
        return []
    with open(path, encoding='utf-8') as f:
        return [line.split() for line in f if line.strip() and not line.startswith('#')]


def laid(name, row):
    """[(where it is, its sha256)] of what is sent into the guest `name` before its run: what its row names, the
    python that drives a new Windows machine's run (setup/python.txt's own row) and the gate's compiler for an arm64 one."""
    files = [(one.url, one.sha256) for one in row.beside if one.kind == LAID]
    if name == 'windows':
        files += [(url, digest) for system, _machine, _size, digest, url in _table(PYTHONS) if system == 'Windows']
    if name == 'windows-arm64':
        files += [(source, digest) for _tool, digest, _program, source in _table(INPUTS)]
    return files


def _named(files, end):
    """The file's name, of `files`, that ends in `end`: '' where none does."""
    return next((os.path.basename(url) for url, _digest in files if url.endswith(end)), '')


def _freebsd(_name, _row, _args):
    work = WAYS['freebsd'].work
    return [('%s && env %s=%s python3.14 -X utf8 host/tools/dev/fresh.py --home %s --logs %s/%s'
             % (PACKAGES, ISA_VAR, ISA, NEW, work, LOGS), '%s/%s' % (work, SAID_IN))]


def _windows(name, row, args):
    work, files = WAYS['windows'].work, laid(name, row)
    links = ''.join(LINKED.format(*line.split(None, 1)) for line in args.links.splitlines() if line.strip())
    return [(SILENT.format(PUT, _named(files, '.exe'), GIT), None),
            (UNPACKED.format(PUT, DRIVER, _named(files, '.zip')), None),
            (REPOSITORY.format(links=links), None),
            ('set %s=%s&& %s\\python.exe -X utf8 host\\tools\\dev\\fresh.py --logs %s\\%s' % (ISA_VAR, ISA, DRIVER, work, LOGS),
             '%s\\%s' % (work, SAID_IN.replace('/', '\\'))),
            (PART.format(args.suites or SUITES % args.seed), None)]


def _windows_arm(name, row, _args):
    files = laid(name, row)
    packed = _named(files, '.zip')
    return [(SILENT.format(PUT, _named(files, '.exe'), PYTHON), None)] + [
        (UNPACKED.format(PUT, COMPILER, packed), None)] * bool(packed) + [
        ('python --version' + (' && %s\\bin\\gcc.exe --version' % COMPILER) * bool(packed), None)]


#: Each guest's new machine's run.
RUNS = {'freebsd': _freebsd, 'windows': _windows, 'windows-arm64': _windows_arm}


def steps(name, row, args):
    """The new machine's run in the guest `name`, its row `row`: [(a command run in its tree, the file there whose
    last line tells how far the command is - None where it says none)], each a sign-in of its own, run while they hold."""
    return RUNS[name](name, row, args)
