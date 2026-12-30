#!/usr/bin/env python3
"""This project's tools on a shell's PATH and its commands, as env.ps1 and env.sh take them in.

    . .\\env.ps1                                     # PowerShell: what `shell.py --pwsh` says, run
    source ./env.sh                                 # bash or zsh: what `shell.py --sh` says, run
    python -X utf8 host/tools/dev/shell.py cbuild   # what a shell's cbuild runs; each of COMMANDS alike

What a shell needs that python finds: the newest STM32 bundle of each tool (stm32cube/bundles, a vendor's '+st.1'
dropped before versions compare), the STM32 VS Code extension's cube and cube-cmake, this interpreter's scripts,
ollama's and claude's per-user folders - each put before PATH where found and not on it, the tools absent said.
Then one function for each of COMMANDS, the same names in both shells, each this file's own command; a build's
presets CMakePresets.json's own.
"""
import argparse
import glob
import json
import os
import re
import shutil
import subprocess
import sys

HERE = os.path.abspath(__file__)
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(HERE))))   # run by its path, host/ unknown
from tools import REPO as ROOT  # noqa: E402
from tools.dev import jobs  # noqa: E402
from tools.setup import current  # noqa: E402
WINDOWS = os.name == 'nt'
#: The script that installs what is missing here.
SETUP = 'setup.ps1' if WINDOWS else './setup.sh'
LOCAL = os.environ.get('LOCALAPPDATA', os.path.expanduser(os.path.join('~', '.local', 'share')))
EXTENSIONS = os.path.expanduser(os.path.join('~', '.vscode', 'extensions'))
#: The bundles a firmware build, a flash and a debug take, each by the program that says it is there.
CROSS = 'arm-none-eabi-gcc'
BUNDLES = {'gnu-tools-for-stm32': CROSS, 'cmake': 'cmake', 'ninja': 'ninja',
           'programmer': 'STM32_Programmer_CLI', 'gnu-gdb-for-stm32': 'arm-none-eabi-gdb'}
#: Where Homebrew puts its programs on macOS, an ARM Mac's and an Intel one's: on a new one's PATH by its own line alone.
HOMEBREW = ('/opt/homebrew/bin', '/usr/local/bin')
#: Where setup lays Arm's own compiler (tools/setup/toolchain.py): no bundle of ST's, so none of its pins' (`pinned`).
ARMS = os.path.join(LOCAL, 'arm-none-eabi')
#: Where a compiler of the firmware's stands on no shell's PATH, a folder a release: FreeBSD's port's, Arm's own.
PORTED = ('/usr/local/gcc-arm-embedded-*/bin', os.path.join(ARMS, '*', 'bin'))
#: The build helpers a cube-cmake leaves running, and the java a headless CubeMX parks.
HELPERS, PARKED = ('cube', 'cube-cmsis-scanner'), ('java',)
#: Said where all the terminal runs on is here as setup laid it last (`laid`), else unsaid: system_terminal.* opens
#: setup's page then, which installs on a machine with nothing laid and asks to update one behind its checkout.
LAID = 'COAXIAL_LAID'
#: The firmware's: its presets, what a configured build holds, CubeMX's project and the image, named as it.
PRESETS, CONFIGURED = 'CMakePresets.json', 'CMakeCache.txt'
#: The bundles' versions cube-cmake builds with, the STM32 extension's store: the ones laid on PATH, not the newest.
PINS = os.path.join(ROOT, '.settings', 'bundles.store.json')
IOC = 'coaxial_63100.ioc'
ELF = os.path.splitext(IOC)[0] + '.elf'


def newest(folder):
    """The newest version under a bundle's `folder` as its bin (the folder where it has none); None where none."""
    def version(path):
        stem = os.path.basename(path).split('+', 1)[0]
        return tuple(int(n) for n in re.findall(r'\d+', stem))
    found = sorted((p for p in glob.glob(os.path.join(folder, '*')) if os.path.isdir(p)), key=version)
    if not found:
        return None
    return os.path.join(found[-1], 'bin') if os.path.isdir(os.path.join(found[-1], 'bin')) else found[-1]


def pinned(name):
    """The version the bundles' store (PINS) pins bundle `name` to; None where it pins none or there is no store."""
    try:
        with open(PINS, encoding='utf-8') as handle:
            rows = json.load(handle).get('bundles', [])
    except (OSError, ValueError):
        return None
    return next((row.get('version') for row in rows if row.get('name') == name), None)


def chosen(folder, name):
    """Bundle `name`'s bin under its `folder`: the pinned version's (`pinned`), as cube-cmake takes it - another GCC
    builds other bytes -, the newest where none is pinned; None where the pinned one is not there."""
    version = pinned(name)
    if version is None:
        return newest(folder)
    path = os.path.join(folder, version)
    if not os.path.isdir(path):
        return None
    return os.path.join(path, 'bin') if os.path.isdir(os.path.join(path, 'bin')) else path


def extension(prefix, *inner):
    """`inner` of the newest VS Code extension named `prefix`-*, None where there is none or it holds none."""
    found = sorted(glob.glob(os.path.join(EXTENSIONS, prefix + '-*')))
    path = os.path.join(found[-1], *inner) if found else None
    return path if path and os.path.isdir(path) else None


def ported():
    """The folder of a compiler of the firmware's off every PATH (PORTED), the newest release's; None where none is."""
    return max((folder for places in PORTED for folder in glob.glob(places)), default=None)


def holding(program, folders):
    """The first of `folders` that holds `program`, None where none does."""
    exe = program + ('.exe' if WINDOWS else '')
    return next((f for f in folders if f and os.path.isfile(os.path.join(f, exe))), None)


def _bundled():
    """([(folder, what it is)], [what is absent]) of the toolchain's BUNDLES."""
    bundles, adds, absent = os.path.join(LOCAL, 'stm32cube', 'bundles'), [], []
    for name, program in BUNDLES.items():
        bin_ = chosen(os.path.join(bundles, name), name) or (ported() if program == CROSS else None)
        if bin_ is None and shutil.which(program) is None:
            absent.append(name)
        elif bin_ is not None:
            adds.append((bin_, name + ' ' + os.path.basename(os.path.dirname(bin_))))
    return adds, absent


def _assistants():
    """([(folder, what it is)], [what is absent]) of ollama and claude, where neither is on PATH already."""
    adds, absent = [], []
    for program, folders in (('ollama', [os.path.join(LOCAL, 'Programs', 'Ollama'),
                                         os.path.join(LOCAL, 'Microsoft', 'WinGet', 'Links')]),
                             ('claude', [os.path.expanduser(os.path.join('~', '.local', 'bin'))]
                              + [os.path.join(p, 'resources', 'native-binary') for p in sorted(
                                  glob.glob(os.path.join(EXTENSIONS, 'anthropic.claude-code-*')), reverse=True)])):
        if shutil.which(program) is not None:
            continue
        folder = holding(program, folders)
        if folder is not None:
            adds.append((folder, program))
        elif program == 'ollama':
            absent.append(program)
    return adds, absent


def wanted():
    """([(folder, what it is)], [what is absent]): the folders a shell's PATH takes, in order."""
    adds, absent = _bundled()
    platform = 'win32' if WINDOWS else 'linux'
    cube = extension('stmicroelectronics.stm32cube-ide-core', 'resources', 'binaries', platform, 'x86_64')
    cube_cmake = extension('stmicroelectronics.stm32cube-ide-build-cmake', 'resources', 'cube-cmake', platform,
                           'x86_64')
    adds += [(cube, 'cube')] if cube else []
    adds += [(folder, 'Homebrew') for folder in HOMEBREW if os.path.exists(os.path.join(folder, 'brew'))]
    if cube_cmake:
        adds.append((cube_cmake, 'cube-cmake'))
    elif WINDOWS:
        absent.append('cube-cmake (VS Code extension)')
    import sysconfig
    adds.append((sysconfig.get_path('scripts'), 'python scripts'))
    added, lacked = _assistants()
    path = os.environ.get('PATH', '').split(os.pathsep)
    return [(f, what) for f, what in adds + added if f and os.path.isdir(f) and f not in path], absent + lacked


def laid():
    """Whether all the terminal runs on is here (`current.lacks`: a python CI runs, the modules the terminal imports,
    the host's C cores built once or a compiler to build them by) as setup laid it last (`current.held`)."""
    return not current.lacks() and current.held()


def said(dialect, quiet):
    """What a shell of `dialect` (pwsh or sh) runs to take the environment in: its PATH, a function a command."""
    adds, absent = wanted()
    folders = [f for f, _what in adds]
    lines = []
    if dialect == 'pwsh':
        quote = lambda text: "'" + text.replace("'", "''") + "'"
        lines += ["$env:%s = '%s'" % (LAID, 'yes' if laid() else '')]
        lines += ["$env:PYTHONUTF8 = '1'"]
        lines += ['$env:Path = %s + $env:Path' % quote(''.join(f + ';' for f in folders))] if folders else []
        lines += ['function global:%s { & python -X utf8 %s %s @args }' % (name, quote(HERE), name)
                  for name in COMMANDS]
        say = lambda text, colour: 'Write-Host %s -ForegroundColor %s' % (quote(text), colour)
    else:
        quote = lambda text: "'" + text.replace("'", "'\\''") + "'"
        lines += ['export %s=%s' % (LAID, 'yes')] if laid() else ['unset ' + LAID]
        lines += ['export PYTHONUTF8=1']
        lines += ['export PATH=%s"$PATH"' % quote(''.join(f + ':' for f in folders))] if folders else []
        lines += ['%s() { python -X utf8 %s %s "$@"; }' % (name, quote(HERE), name) for name in COMMANDS]
        say = lambda text, _colour: 'printf "%%s\\n" %s >&2' % quote(text)
    if quiet:
        return '\n'.join(lines)
    lines.append(say('PATH  + ' + (', '.join(what for _f, what in adds) or 'nothing new'), 'DarkGray'))
    if absent:
        lines.append(say('absent: %s  -> run %s' % (', '.join(absent), SETUP),
                         'Yellow'))
    lines.append(say('commands: ' + ', '.join(COMMANDS), 'DarkGray'))
    return '\n'.join(lines)


def helpers(names):
    """{pid} of the processes named one of `names`, as psutil sees them now."""
    import psutil
    names = {n + ('.exe' if WINDOWS else '') for n in names} | set(names)
    return {p.pid for p in psutil.process_iter(['name']) if p.info['name'] in names}


def stopped(names):
    """How many processes named one of `names` were stopped - every one, whoever began it: --all's sweep alone."""
    import psutil
    count = 0
    for pid in helpers(names):
        try:
            psutil.Process(pid).kill()
            count += 1
        except psutil.Error:
            continue
    return count


def cube_cmake(argv):
    """cube-cmake (cmake where it is absent) on `argv` in the tree, and the build helpers this call started
    stopped: each `cube-cmake --build` starts a cube and a cube-cmsis-scanner, and neither exits."""
    exe = shutil.which('cube-cmake') or shutil.which('cmake')
    if exe is None:
        print('neither cube-cmake nor cmake on PATH: run %s' % (SETUP if WINDOWS else SETUP + ' --firmware'))
        return 1
    with jobs.Job() as job, job.started([exe, *argv], cwd=ROOT) as run:
        return run.wait()


def cbuild(argv):
    """The firmware built by its preset - Debug unless one is named first - configured first where it never was;
    the rest of `argv` the build's."""
    with open(os.path.join(ROOT, PRESETS), encoding='utf-8') as f:
        presets = [p['name'] for p in json.load(f)['buildPresets']]
    preset = argv.pop(0) if argv and argv[0] in presets else presets[0]
    if os.path.isfile(os.path.join(ROOT, 'build', preset, CONFIGURED)):
        return cube_cmake(['--build', '--preset', preset, *argv])
    code = cube_cmake(['--preset', preset])
    if code:
        return code
    return cube_cmake(['--build', '--preset', preset, *argv])


def cflash(argv):
    """The image flashed over SWD and the core started, by the one way a load over SWD is made
    (tools/target/build_and_flash.py `flash`): the application's sealed store behind this build's bootloader,
    read back by the programmer, the load recorded. The board's preset's image (`baselines.PRESET`) unless an
    ELF is named - a baseline's among them (tools/target/baselines.py)."""
    from coaxial.devices.baselines import PRESET
    from tools.target import build_and_flash
    elf = argv[0] if argv else os.path.join(ROOT, 'build', PRESET, ELF)
    return 0 if build_and_flash.flash(elf, build_and_flash.toolchain_path()) else 1


def cubemx_found():
    """STM32CubeMX's executable: in its bundle (sought, not assumed - the bundle's layout is ST's), else where its
    installer puts it; None where it is nowhere."""
    exe = 'STM32CubeMX' + ('.exe' if WINDOWS else '')
    bundle = sorted(glob.glob(os.path.join(LOCAL, 'stm32cube', 'bundles', 'stm32cubemx-application', '**', exe),
                              recursive=True))
    places = [os.path.join(os.environ.get(v, ''), 'STMicroelectronics', 'STM32Cube', 'STM32CubeMX', exe)
              for v in ('ProgramFiles', 'ProgramFiles(x86)')] + [
        os.path.join(LOCAL, 'Programs', 'STMicroelectronics', 'STM32Cube', 'STM32CubeMX', exe),
        os.path.expanduser(os.path.join('~', 'STM32CubeMX', exe))]
    return next((p for p in bundle + places if os.path.isfile(p)), None)


def cubemx(argv):
    """The .ioc - the tree's unless one is named - opened in STM32CubeMX."""
    found = cubemx_found()
    if found is None:
        print('STM32CubeMX is not installed: run %s' % (SETUP))
        return 1
    ioc = os.path.join(ROOT, argv[0] if argv else IOC)
    if WINDOWS:                                         # the editor started apart: this shell's work is done
        subprocess.Popen([found, ioc], creationflags=subprocess.DETACHED_PROCESS)
    else:
        subprocess.Popen([found, ioc], start_new_session=True)
    return 0


def cubemx_script(argv):
    """CubeMX headless on a script file, and the java it parks after: its headless runs do not exit."""
    found = cubemx_found()
    if found is None or not argv:
        print('cubemx-script SCRIPT: STM32CubeMX headless on the script' if found else
              'STM32CubeMX is not installed: run %s' % (SETUP))
        return 1
    with jobs.Job() as job, job.started([found, '-q', argv[0]], cwd=ROOT) as run:
        return run.wait()


def cube_release(argv):
    """Every build helper stopped where --all says so - cube-cmake's cube and cube-cmsis-scanner, CubeMX's java;
    the VS Code extension's own cube comes back within a second. Without it nothing: a build here ends the helpers it
    began with its own job (`jobs.Job`), and what is left is another's."""
    if '--all' not in argv:
        print('released 0 helper(s): a build here ends its own with its job; --all stops every one')
        return 0
    print('released %d helper(s)' % stopped(HELPERS + PARKED))
    return 0


def in_host(*words):
    """`words` run by this interpreter in host/: its exit code."""
    return subprocess.call([sys.executable, '-X', 'utf8', *words], cwd=os.path.join(ROOT, 'host'))


#: A shell's commands: each a function of the same name there, run here on its words.
COMMANDS = {
    'cbuild': cbuild, 'cflash': cflash, 'cube-cmake': cube_cmake, 'cube-release': cube_release,
    'cubemx': cubemx, 'cubemx-script': cubemx_script,
    'board': lambda argv: in_host('-m', 'coaxial', *argv),
    'dbg': lambda argv: in_host('dbg.py', *argv),
    'board_chat': lambda argv: in_host('-m', 'coaxial_ollama.bench', *argv),
}


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if argv and argv[0] in COMMANDS:
        return COMMANDS[argv[0]](argv[1:])
    parser = argparse.ArgumentParser(description=(__doc__ or '').split('\n', 1)[0])
    parser.add_argument('--pwsh', action='store_true', help="what PowerShell runs (env.ps1's)")
    parser.add_argument('--sh', action='store_true', help="what bash or zsh runs (env.sh's)")
    parser.add_argument('--quiet', action='store_true', help='nothing said on success')
    args = parser.parse_args(argv)
    if not (args.pwsh or args.sh):
        parser.error('--pwsh or --sh, or a command: ' + ', '.join(COMMANDS))
    print(said('pwsh' if args.pwsh else 'sh', args.quiet))
    return 0


if __name__ == '__main__':
    sys.exit(main())
