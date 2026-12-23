"""MuJoCo's wheel built on an arm64 Windows, which its release has none for: nothing contracted.

The release publishes no wheel for an arm64 Windows (3.14.0: win_amd64 alone). There the library and its plugins are
built of the release's source by Visual Studio's own clang-cl hosted on an arm64 - its own code, none of it run
translated -, by Ninja in the environment vcvarsall lays for an arm64; then the bindings of the release's source
distribution against them, a wheel (`made`). Every binary of it is counted before it is kept (`counted`): the count is
the caller's, tools.setup.physics's, as the words that tell nothing contracted are. clang-cl contracts by itself - of a
product and its sum 4 fused multiply-adds under its defaults, none told so -, and its library holds none of its
681 485 instructions, nor any of the bindings' files. MSVC builds no bindings there (MjWrapper's copies of mjVisual's
unnamed structs unresolved at the link, on its 14.44 and 14.52 alike) and lays its switch tables among its
instructions, which a disassembly reads as 6 to 19 fused multiply-adds (windows-11-arm, runs 51316234649 and
51322312524).
"""
import glob
import os
import shutil
import subprocess
import sys
import sysconfig
import tempfile
import zipfile

from tools.setup.fetched import fetched

#: Whether this Python is an arm64 Windows' own, as sysconfig names its platform - the interpreter's: Windows'
#: platform.machine names the processor, beneath an emulated x86-64 Python too.
WIN_ARM64 = sysconfig.get_platform() == 'win-arm64'
#: The release's source distribution, what the bindings are built of against the library, and its sha256 (PyPI's).
SDIST = ('https://files.pythonhosted.org/packages/6c/32/23fe5a5818255c7e05124c4fa250589e978772677ba150cd5fac3ed65cdf/'
         'mujoco-3.14.0.tar.gz')
SDIST_DIGEST = 'f75a0731f6fd829387a1ba9c9a7891efec429000517a6c3f9af98f41735d3b6f'
#: Visual Studio's own finder; what an install is asked to hold, an arm64's compiler and clang-cl; that clang-cl in it,
#: hosted on an arm64; the batch file that lays an arm64's environment; how clang-cl passes a clang option on.
VSWHERE = os.path.join(os.environ.get('ProgramFiles(x86)', 'C:\\Program Files (x86)'), 'Microsoft Visual Studio',
                       'Installer', 'vswhere.exe')
HOLDS = ('Microsoft.VisualStudio.Component.VC.Tools.ARM64', 'Microsoft.VisualStudio.Component.VC.Llvm.Clang')
CLANG_CL = os.path.join('VC', 'Tools', 'Llvm', 'ARM64', 'bin', 'clang-cl.exe')
VCVARSALL, PASSED = os.path.join('VC', 'Auxiliary', 'Build', 'vcvarsall.bat'), '/clang:'
#: What CMake is told there beside the library's own words: Ninja - a Visual Studio generator lays the bindings'
#: extensions a configuration's folder deeper than the source distribution's setup.py takes them from -, and no
#: link-time optimisation, the library's nor the bindings', as the route was proven.
GENERATOR, BINDINGS = 'Ninja', '-DCMAKE_INTERPROCEDURAL_OPTIMIZATION:BOOL=OFF'
STUDIO = ('-G', GENERATOR, '-DMUJOCO_ENABLE_LTO=OFF')
#: The plugins the release's wheels carry, by their files, and the folder beside the library the bindings' build takes
#: them from (MUJOCO_PLUGIN_PATH); a wheel of the release, by its file's name; the files of a wheel that are code.
CARRIED, PLUGINS = ('actuator.dll', 'elasticity.dll', 'sensor.dll', 'sdf_plugin.dll'), 'plugins'
WHEELS, CODE = 'mujoco-%s-*.whl', ('.dll', '.pyd')


def installed():
    """The newest Visual Studio install that holds an arm64's compiler and clang-cl, as its own finder names it; None
    where none is."""
    if not os.path.isfile(VSWHERE):
        return None
    said = subprocess.run([VSWHERE, '-latest', '-products', '*', '-requires', *HOLDS, '-property', 'installationPath'],
                          capture_output=True, text=True, check=False).stdout.strip()
    return said or None


def clang_cl():
    """(Visual Studio's clang-cl hosted on an arm64, its own first line of its version); None where it is not."""
    studio = installed()
    cc = os.path.join(studio, CLANG_CL) if studio else ''
    if not os.path.isfile(cc):
        return None
    said = subprocess.run([cc, '--version'], capture_output=True, text=True, check=False).stdout.splitlines()
    return cc, said[0].strip() if said else ''


def environment(studio):
    """The environment vcvarsall lays for an arm64's own code in the Visual Studio install `studio`: this process's with
    what it sets, each name in capitals as Windows holds it - one PATH."""
    said = subprocess.check_output('cmd /u /s /c ""%s" arm64 > nul && set"' % os.path.join(studio, VCVARSALL))
    env = dict(os.environ)
    for line in said.decode('utf-16-le', errors='replace').splitlines():
        name, _is, value = line.partition('=')
        if name and value:
            env[name.upper()] = value
    return env


def _found(folder, name):
    """The file `name` under `folder`, wherever a build lays it there."""
    found = glob.glob(os.path.join(folder, '**', name), recursive=True)
    if not found:
        raise OSError('%s: not laid under %s' % (name, folder))
    return found[0]


def counted(wheel_file, scratch, count):
    """Each binary of the wheel `wheel_file`, unpacked into `scratch`, counted by `count` (a file's fused
    multiply-adds, None where none are read): an OSError where one holds any or is not read."""
    with zipfile.ZipFile(wheel_file) as wheel_zip:
        binaries = [name for name in wheel_zip.namelist() if name.endswith(CODE)]
        wheel_zip.extractall(scratch, binaries)
    counts = {name: count(os.path.join(scratch, name)) for name in binaries}
    if not binaries or any(each != 0 for each in counts.values()):
        raise OSError('the wheel built holds fused multiply-adds or files none reads: %s'
                      % {name: each for name, each in counts.items() if each != 0})


def made(into, sourced, release, alone, passed, count):
    """This Python's MuJoCo built as a wheel in the folder `into`: the library and its plugins of the release's source
    (`sourced` of a scratch folder: the unpacked source's) by clang-cl, CMake told `alone` and clang `passed`, then the
    bindings of the source distribution against them; each of the wheel's binaries, the library's among them, counted
    by `count` (`counted`) - a wheel that holds a fused multiply-add or a file none reads is not kept. Laid whole or not
    at all: a build cut short leaves no wheel to take for one. The wheel's path."""
    studio, compiler = installed(), clang_cl()
    if studio is None or compiler is None:
        raise OSError('no Visual Studio with clang-cl for an arm64 here (%s)' % ' '.join(HOLDS))
    told = ' '.join(PASSED + word for word in passed)
    env = dict(environment(studio), CC=compiler[0], CXX=compiler[0], CFLAGS=told, CXXFLAGS=told)
    os.makedirs(into, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=into) as scratch:
        build, laid = os.path.join(scratch, 'build'), os.path.join(scratch, 'laid')
        for run in (['-S', sourced(scratch), '-B', build, *STUDIO, '-DCMAKE_BUILD_TYPE=Release', *alone],
                    ['--build', build, '--parallel', str(os.cpu_count() or 1)], ['--install', build, '--prefix', laid]):
            subprocess.run(['cmake', *run], check=True, env=env)
        os.makedirs(os.path.join(laid, PLUGINS))
        for name in CARRIED:
            shutil.copy2(_found(build, name), os.path.join(laid, PLUGINS))
        subprocess.run([sys.executable, '-m', 'pip', 'wheel', '--disable-pip-version-check', '--no-deps', '-w', scratch,
                        fetched(SDIST, SDIST_DIGEST, scratch)], check=True,
                       env=dict(env, MUJOCO_PATH=laid, MUJOCO_PLUGIN_PATH=os.path.join(laid, PLUGINS),
                                CMAKE_GENERATOR=GENERATOR, MUJOCO_CMAKE_ARGS=BINDINGS))
        wheels = glob.glob(os.path.join(scratch, WHEELS % release))
        if len(wheels) != 1:
            raise OSError('the bindings built no one wheel: %s' % wheels)
        counted(wheels[0], os.path.join(scratch, 'counted'), count)
        wheel_file = os.path.join(into, os.path.basename(wheels[0]))
        os.replace(wheels[0], wheel_file)
    return wheel_file
