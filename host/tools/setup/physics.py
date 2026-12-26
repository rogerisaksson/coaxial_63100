"""MuJoCo built here where its release has no wheel, or its wheel's library fuses products into sums.

Every machine runs one MuJoCo (host/requirements.txt): a newer one that has the wheel would be another simulator. The
project's own library for macOS holds both processors, so its source distribution - what pip takes where there is no
wheel - is built against that library, which MUJOCO_PATH and MUJOCO_PLUGIN_PATH name to it. For FreeBSD the project
makes no library: the release's own source is built first, the library and its plugins alone (`_built`). For an
arm64 Windows the release has no wheel at all: its library, its plugins and then its bindings are built here of the
pinned sources with nothing contracted, a wheel kept for this Python that pip takes as the release's (`wheeled`).

And every machine runs one arithmetic: MuJoCo's C as it is written, no product fused into the sum after it. The
project's x86-64 libraries hold no fused multiply-add - 0 of Linux's 1 049 960 instructions, 0 of Windows' 928 755 -;
its arm64 Linux library holds 13 020 (11 432 on a number, 1 588 on a vector's lanes), a Mac's 13 854, and of one laid
state, the robot's soles 2.6e-17 m over the floor, each makes 4 sole contacts where x86-64's makes none: the robot's
5 ms hop left the floor on x86-64 and not on arm64. Built of the pinned source with nothing contracted (UNCONTRACTED)
the library gives x86-64's contacts and x86-64's bits there - alone on 39 of 39 probe lines, under the robot's loop its
state, its controls and its senses through 1000 passes of a stand and 3000 of that hop. So a machine whose wheel's
library contracts - counted in the library itself (`fused`), never taken from the machine's name - builds the library
so and lays it in place of the wheel's file (`uncontracted`), its system one of REPLACED, and one that has no wheel
builds the wheel round it (`wheeled`); x86-64's wheels stay.
"""
import glob
import hashlib
import importlib.util
import os
import platform
import re
import shutil
import subprocess
import sys
import sysconfig
import tempfile

from tools.setup import studio
from tools.setup.fetched import FAULTS, fetched, unpacked
from tools.setup.studio import WIN_ARM64

#: The release host/requirements.txt pins (tests/test_setup.py holds the two together), its library's file and sha256.
RELEASE = '3.14.0'
LIBRARY = 'https://github.com/google-deepmind/mujoco/releases/download/%s/mujoco-%s-macos-universal2.dmg' % (RELEASE, RELEASE)
DIGEST = '00cb0126d4d5770d010048628e8ce973ea2d95f2e0bf3345054d4adcb63a90d3'
#: Where it is kept, a folder a release; the library in it, and its plugins.
KEPT = os.path.expanduser(os.path.join('~', '.local', 'share', 'mujoco', RELEASE))
FRAMEWORK, PLUGINS = 'mujoco.framework', os.path.join('MuJoCo.app', 'Contents', 'MacOS', 'mujoco_plugin')
#: The machine it is for, as Python names its system and processor.
INTEL_MAC = ('darwin', 'x86_64')
#: Whether this is FreeBSD. The release's source and its sha256; what of it is built, the library and its plugins;
#: where they are laid under KEPT, and a plugin's file in the build.
FREEBSD = platform.system() == 'FreeBSD'
SOURCE = 'https://github.com/google-deepmind/mujoco/archive/refs/tags/%s.tar.gz' % RELEASE
SOURCE_DIGEST = '4e1ebd14406967f4554a9c6ed613fe7f88a8ea8a9c272ede80d083a25f9e31a9'
ALONE = ('-DMUJOCO_BUILD_EXAMPLES=OFF', '-DMUJOCO_BUILD_SIMULATE=OFF', '-DMUJOCO_BUILD_TESTS=OFF',
         '-DMUJOCO_TEST_PYTHON_UTIL=OFF')
LIBRARIES, PLUGGED, PLUGIN = 'lib', 'plugin', 'lib*.so'
BUILT = os.path.join(LIBRARIES, 'libmujoco.so')
#: Where FreeBSD's ports keep headers and libraries: its compiler looks in neither by itself, and a source
#: distribution's build - MuJoCo's window library's among them - asks for GL's and X's.
PORTS = {'CPATH': '/usr/local/include', 'LIBRARY_PATH': '/usr/local/lib'}
#: What MuJoCo's Python's build is told there: its window library for X alone, as Wayland's reads Linux's own headers.
WINDOWS = {'MUJOCO_CMAKE_ARGS': '-DGLFW_BUILD_WAYLAND:BOOL=OFF'}
#: Nothing contracted, as a compiler is told it: no product fused into a sum; and with the GNU compiler no sine and
#: cosine of one angle made one call (sincos) that the robot's libm does not answer for MuJoCo (`machine.libm_bound`).
UNCONTRACTED, GNU = ('-ffp-contract=off',), ('-fno-builtin-sin', '-fno-builtin-cos')
#: The compiler the library is built with where it replaces a wheel's, C's and C++'s: gcc, whose library gave
#: x86-64's bits (gcc 13.3.0, 44 s on an arm64 runner's 4 processors). clang 18's, built as fast, did not load there:
#: undefined symbol __muloti4, its own runtime not linked. On macOS Apple's own clang, its runtime the system's
#: (73 s on a runner's 3 processors); Homebrew's gcc 15 did not build the library there.
COMPILERS, APPLE = ('gcc', 'g++'), ('clang', 'clang++')
#: The systems the build replaces a wheel's library on, where the count asks it. An arm64 Windows has no wheel's library
#: to replace: the wheel is built round its own (`wheeled`).
REPLACED = ('Linux', 'Darwin')
#: What CMake is told on macOS: this processor's code alone, a plain library, for the system the wheel's is built for.
#: And the programs that read a library's name there, write it and sign the file again.
MACOS = ('-DCMAKE_OSX_ARCHITECTURES=%s' % platform.machine(), '-DMUJOCO_BUILD_MACOS_FRAMEWORKS=OFF',
         '-DCMAKE_OSX_DEPLOYMENT_TARGET=11.0')
NAMED, RENAMED, SIGNED = ('otool', '-D'), ('install_name_tool', '-id'), ('codesign', '--force', '--sign', '-')
#: A python's MuJoCo's own library, as each system's wheel names the file its package loads.
LOADED = ('libmujoco.so.*', 'libmujoco.*.dylib', 'mujoco.dll')
#: A fused multiply-add's line in a disassembly, its address then its name: arm64's on a number, on a vector's lanes
#: and on SVE's; x86-64's.
FUSED = re.compile(r'^\s*[0-9a-f]+:\s+(?:fn?m(?:add|sub|ad|sb|la|ls)|vfn?m(?:add|sub)\d{3}[ps][sd])\b')
#: Any instruction's line there: a disassembler that reads none of a file has counted nothing.
READ = re.compile(r'^\s*[0-9a-f]+:\s+[a-z]')
#: Setup's row of it, and what lays it by hand.
NAME, BY_HAND = "MuJoCo's library", 'python -c "from tools.setup import physics; physics.uncontracted()"   (in host/)'
#: The file in a library's folder that tells what the rule found of it - WAS_BUILT, the `key` it was built by, the
#: laid file's digest and its count, or COUNTED, the wheel's file's digest and its count -, and the folder a build is
#: kept in by its key. A file is trusted by its own bytes' count alone: a key's word of it is no count. And the name the
#: build is copied under beside the wheel's file, before it takes that file's place.
MARK, FOLDER, WAS_BUILT, COUNTED = 'uncontracted', 'uncontracted-%s', 'built', 'counted'
LAYING = MARK + '.laying'


def here():
    """Whether this machine is one MuJoCo is built on."""
    return (sys.platform, platform.machine()) == INTEL_MAC or FREEBSD or WIN_ARM64


def builds():
    """Whether this machine may build anything of MuJoCo's: its Python where no wheel is (`here`), or its library
    where the wheel's is counted to fuse - any system of REPLACED, the count read only once the wheel is laid. What
    setup brings the build's tools by, before either is known (tools/setup/system.py)."""
    return here() or platform.system() in REPLACED


def _sourced(scratch):
    """The release's source fetched into `scratch`, held to its digest and unpacked there: its folder."""
    unpacked(fetched(SOURCE, SOURCE_DIGEST, scratch), scratch)
    return os.path.join(scratch, 'mujoco-' + RELEASE)


def _told(flags):
    """CMake's words for the compilers' `flags`, C's and C++'s alike."""
    return ['-DCMAKE_C_FLAGS=' + ' '.join(flags), '-DCMAKE_CXX_FLAGS=' + ' '.join(flags)]


def _built():
    """MuJoCo's library and its plugins built of the release's source, nothing contracted, and laid under KEPT, where
    they are not yet."""
    if os.path.isfile(os.path.join(KEPT, BUILT)):
        return
    os.makedirs(os.path.join(KEPT, PLUGGED), exist_ok=True)
    with tempfile.TemporaryDirectory(dir=KEPT) as scratch:
        build = os.path.join(scratch, 'build')
        for run in (['-S', _sourced(scratch), '-B', build, '-G', 'Ninja', '-DCMAKE_BUILD_TYPE=Release',
                     '-DCMAKE_INSTALL_PREFIX=' + KEPT, *ALONE, *_told(UNCONTRACTED)],
                    ['--build', build]):
            subprocess.run(['cmake', *run], check=True)
        for plugin in glob.glob(os.path.join(build, LIBRARIES, PLUGIN)):
            if not os.path.islink(plugin) and os.path.basename(plugin) != os.path.basename(BUILT):
                shutil.copy2(plugin, os.path.join(KEPT, PLUGGED))
        subprocess.run(['cmake', '--install', build], check=True)       # last: the library says the rest is there


def environment():
    """What pip's environment takes for the build, the library fetched or built where it is not here - on an arm64
    Windows the wheel built here, where pip finds it (`wheeled`) -; {} on any other machine."""
    if not here():
        return {}
    if WIN_ARM64:
        wheeled()
        return {'PIP_FIND_LINKS': os.path.dirname(kept(''))}
    if FREEBSD:
        _built()
        return {'MUJOCO_PATH': KEPT, 'MUJOCO_PLUGIN_PATH': os.path.join(KEPT, PLUGGED), **PORTS, **WINDOWS}
    if not os.path.isdir(os.path.join(KEPT, FRAMEWORK)):
        os.makedirs(KEPT, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=KEPT) as scratch:
            unpacked(fetched(LIBRARY, DIGEST, scratch), KEPT)
    return {'MUJOCO_PATH': KEPT, 'MUJOCO_PLUGIN_PATH': os.path.join(KEPT, PLUGINS)}


def wheel():
    """This python's MuJoCo's own library, the file its package loads; None where no MuJoCo is here."""
    spec = importlib.util.find_spec('mujoco')
    folders = list(spec.submodule_search_locations or ()) if spec else []
    found = sorted(path for folder in folders for name in LOADED for path in glob.glob(os.path.join(folder, name))
                   if not os.path.islink(path))
    return found[0] if found else None


def fused(library):
    """How many fused multiply-adds `library` holds, each a line of its disassembly (FUSED) - an ELF's, a Mach-O's,
    a PE's: on an arm64 Windows by Arm's GNU toolchain's own objdump, beside the compiler that builds the robot's C -;
    None where no objdump is here to read it, or it reads none of the file's instructions."""
    objdump = shutil.which('objdump') or shutil.which('objdump', path=os.path.dirname(shutil.which(_compilers()[0]) or ''))
    if objdump is None:
        return None
    count = read = 0
    with subprocess.Popen([objdump, '-d', '--no-show-raw-insn', library], stdout=subprocess.PIPE,
                          stderr=subprocess.DEVNULL, text=True, errors='replace') as told:
        for line in told.stdout or ():
            count += FUSED.match(line) is not None
            read += READ.match(line) is not None
    return None if told.returncode or not read else count


def _compilers():
    """The compilers that build the library on this system, C's and C++'s: APPLE on macOS, COMPILERS elsewhere."""
    return APPLE if sys.platform == 'darwin' else COMPILERS


def _system():
    """What CMake is told for this system beside the rest: MACOS on macOS, nothing elsewhere."""
    return MACOS if sys.platform == 'darwin' else ()


def compiler():
    """(the C compiler, the C++ one, the first's own line of its version) that build the library here - `_compilers`, or
    on an arm64 Windows Visual Studio's clang-cl for both (`studio.clang_cl`) -; None where either is not."""
    if WIN_ARM64:
        found = studio.clang_cl()
        return None if found is None else (found[0], found[0], found[1])
    cc, cxx = (shutil.which(name) for name in _compilers())
    if cc is None or cxx is None:
        return None
    said = subprocess.run([cc, '--version'], capture_output=True, text=True, check=False).stdout.splitlines()
    return cc, cxx, said[0].strip() if said else ''


def key():
    """What a library built here is kept by, 16 hex digits: the source's bytes, what the compilers are told, the C
    compiler's version line and this machine's system and processor - another of any of them is another library -; on
    an arm64 Windows, where the wheel is built round it, what CMake is told there too, the bindings' source and the
    Python they are for. '' where no compiler is here."""
    built_by = compiler()
    if built_by is None:
        return ''
    told = (SOURCE_DIGEST, ' '.join(ALONE + UNCONTRACTED + GNU + _system()), built_by[2], platform.system(), platform.machine())
    if WIN_ARM64:
        told += (' '.join(studio.STUDIO + (studio.BINDINGS,) + tuple(studio.PASSED + word for word in UNCONTRACTED + GNU)),
                 studio.SDIST_DIGEST, sysconfig.get_config_var('EXT_SUFFIX') or '')
    return hashlib.sha256('\n'.join(told).encode('utf-8')).hexdigest()[:16]


def kept(name):
    """Where the library built here by `key` is kept, a file of the wheel's own name `name`."""
    return os.path.join(KEPT, FOLDER % key(), name)


def _made(into):
    """The library alone built of the release's source with nothing contracted, by `_compilers`: the file `into`, laid
    there whole or not at all - a build cut short leaves no file to take for one."""
    cc, cxx, _said = compiler() or (None, None, None)
    os.makedirs(os.path.dirname(into), exist_ok=True)
    with tempfile.TemporaryDirectory(dir=os.path.dirname(into)) as scratch:
        build = os.path.join(scratch, 'build')
        ninja = ['-G', 'Ninja'] if shutil.which('ninja') else []
        for run in (['-S', _sourced(scratch), '-B', build, *ninja, '-DCMAKE_BUILD_TYPE=Release',
                     '-DCMAKE_C_COMPILER=%s' % cc, '-DCMAKE_CXX_COMPILER=%s' % cxx, *ALONE, *_system(),
                     *_told(UNCONTRACTED + GNU)],
                    ['--build', build, '--target', 'mujoco', '--parallel', str(os.cpu_count() or 1)]):
            subprocess.run(['cmake', *run], check=True, stdout=subprocess.DEVNULL)
        name = os.path.basename(into)
        os.replace(shutil.copy2(os.path.join(build, LIBRARIES, name), os.path.join(scratch, name)), into)
    return into


def wheeled(say=print):
    """This Python's MuJoCo wheel built here, where the release has none for it (WIN_ARM64) and none is kept by `key`
    (`studio.made`), and kept where pip finds it (`environment`, the runner's inputs): 0, or 1 where it is asked and
    cannot be made here - what lacks said."""
    if not WIN_ARM64:
        return 0
    into = os.path.dirname(kept(''))
    found = glob.glob(os.path.join(into, studio.WHEELS % RELEASE))
    if found:
        say('MuJoCo: no wheel of the release for this Python - the one built here kept (%s): %s' % (key(), found[0]))
        return 0
    if compiler() is None or shutil.which('cmake') is None:
        say("MuJoCo: no wheel of the release for this Python - and no %s here to build one with nothing contracted"
            % ('cmake' if compiler() else "Visual Studio's clang-cl for an arm64 (%s)" % ' '.join(studio.HOLDS)))
        return 1
    try:
        say('MuJoCo: no wheel of the release for this Python - built of its sources with nothing contracted (%s), '
            'minutes' % key())
        made = studio.made(into, _sourced, RELEASE, ALONE, UNCONTRACTED + GNU, fused)
    except FAULTS as fault:
        say("MuJoCo: no wheel of the release for this Python - its build failed: %s" % fault)
        return 1
    say('MuJoCo: built here with nothing contracted (%s): %s' % (key(), made))
    return 0


def sourced():
    """`key` where this Python's MuJoCo is built here as a wheel (WIN_ARM64) - what a runner keeps the wheel by, read
    before its requirements are laid -; '' elsewhere."""
    return key() if WIN_ARM64 else ''


def _mark(library):
    """Where the rule's word of a library is kept: MARK, in its package's folder."""
    return os.path.join(os.path.dirname(library), MARK)


def _marked(library, *words):
    """The words MARK holds of `library`, [] where it has none; `words` written there first where given - left
    unwritten where its folder is not this user's to write."""
    try:
        if words:
            with open(_mark(library), 'w', encoding='utf-8', newline='\n') as f:
                f.write(' '.join(words) + '\n')
        with open(_mark(library), encoding='utf-8') as f:
            return f.read().split()
    except OSError:
        return list(words)


def _digest(path):
    """The file's bytes, hashed short: what a count of it is kept by."""
    with open(path, 'rb') as f:
        return hashlib.sha256(f.read()).hexdigest()[:16]


def _trusted(library, said, bits, keep):
    """What a library the build laid asks, `said` its mark's words and `bits` its file's digest: counted as a wheel's
    is - once, its count kept beside it by its bytes where `keep` -, and to be built again where it holds a fused
    multiply-add after all or was laid by another `key`."""
    now = key()
    count = int(said[3]) if said[2:3] == [bits] and said[3:4] else fused(library)
    if keep and count is not None and said[2:] != [bits, str(count)]:
        _marked(library, WAS_BUILT, *said[1:2], bits, str(count))
    if count:
        return bool(now), 'laid as built, yet %d fused multiply-adds counted in its file %s' % (count, bits)
    if bool(now) and said[1:2] != [now]:
        return True, 'built with nothing contracted, by another compiler or other flags'
    counted = 'no fused multiply-add counted in' if count == 0 else 'no objdump here to count'
    return False, 'built with nothing contracted (%s): %s its file %s' % (' '.join(said[1:2]), counted, bits)


def asked(library, keep=True):
    """What this machine's MuJoCo's `library` asks of the rule: (whether it is to be replaced by the build, the word
    that says why). A library the build laid is counted as a wheel's is (`_trusted`); a wheel's is counted once
    (`fused`), its count kept beside it by its bytes where `keep`."""
    said, bits = _marked(library), _digest(library)
    if said[:1] == [WAS_BUILT]:
        return _trusted(library, said, bits, keep)
    count = int(said[2]) if said[:2] == [COUNTED, bits] else fused(library)
    if count is None:
        return False, "the wheel's, not counted: no objdump here reads it"
    if keep:
        _marked(library, COUNTED, bits, str(count))
    whose = 'the wheel built here' if WIN_ARM64 else "the wheel's"
    if count == 0:
        return False, '%s: no fused multiply-add in its file %s' % (whose, bits)
    if platform.system() not in REPLACED and not WIN_ARM64:
        return False, "the wheel's: %d fused multiply-adds in its file %s, and no build is laid for %s yet" % (
            count, bits, platform.system())
    return True, '%s: %d fused multiply-adds in its file %s' % (whose, count, bits)


def cached():
    """`key` where this python's MuJoCo's library is the build's or is to be - what a runner keeps the build by -,
    '' where the wheel's stays, no MuJoCo is here or the wheel itself is built here (WIN_ARM64: kept by `sourced`)."""
    library = wheel()
    if WIN_ARM64 or library is None:
        return ''
    return key() if _marked(library)[:1] == [WAS_BUILT] or asked(library)[0] else ''


def _named(library):
    """The name a Mach-O library is loaded by, as the system's own tool reads it of the file - a wheel's plugins ask
    for MuJoCo's by it, a framework's path, whatever folder holds the file; None on another system."""
    if sys.platform != 'darwin':
        return None
    said = subprocess.run([*NAMED, library], capture_output=True, text=True, check=True).stdout.splitlines()
    return next((line.strip() for line in said if line.strip() and not line.rstrip().endswith(':')), None)


def _laid(built, library):
    """`built` laid in `library`'s place: a copy beside it - on macOS given the name the wheel's file is loaded by
    and signed again, its bytes changed by the naming - then that copy under the wheel's file's name, so a program
    that runs the old file keeps it whole."""
    laying, name = shutil.copy2(built, os.path.join(os.path.dirname(library), LAYING)), _named(library)
    if name is not None:
        for run in ([*RENAMED, name, laying], [*SIGNED, laying]):
            subprocess.run(run, check=True, capture_output=True)
    os.replace(laying, library)


def uncontracted(say=print):
    """This python's MuJoCo's library replaced by the one built with nothing contracted, where the rule asks it
    (`asked`): built where it is not kept, laid in the wheel's file's place - a new file under its name, so a program
    that runs the old one keeps it whole -, its build told beside it (MARK). 0, or 1 where it is asked and cannot be
    made here - what lacks said."""
    library = wheel()
    if library is None:
        return 0
    replace, why = asked(library)
    if not replace:
        say('MuJoCo: %s' % why)
        return 0
    if WIN_ARM64:
        say('MuJoCo: %s - not the wheel built here: lay that again, of %s' % (why, os.path.dirname(kept(''))))
        return 1
    if compiler() is None or shutil.which('cmake') is None:
        say('MuJoCo: %s - and no %s here to build it with nothing contracted' % (
            why, 'cmake' if compiler() else ' and '.join(_compilers())))
        return 1
    built = kept(os.path.basename(library))
    try:
        if not os.path.isfile(built):
            say('MuJoCo: %s - built of its source with nothing contracted, a minute' % why)
            _made(built)
        count = fused(built)                # the file itself, built now or kept: a key's word of it is no count
        if count != 0:
            os.remove(built)
            raise OSError('%s fused multiply-adds counted in the library built (%s): not laid, built anew next time'
                          % ('uncounted' if count is None else count, built))
        _laid(built, library)
        _marked(library, WAS_BUILT, key(), _digest(library), str(count))
    except FAULTS as fault:
        say('MuJoCo: %s - its build failed: %s' % (why, fault))
        return 1
    say('MuJoCo: %s - replaced by the library built with nothing contracted (%s): no fused multiply-add counted '
        'in its file %s' % (why, key(), _digest(library)))
    return 0


def laid(report):
    """Setup's row of this python's MuJoCo's library as the rule leaves it: the wheel's where nothing in it is
    contracted, the build laid over it where the count asks; looked at alone where `report.check`. Whether it stands."""
    from tools.setup import said
    library = wheel()
    if library is None:
        return True
    replace, why = asked(library, keep=not report.check)
    if not replace:
        report.row(said.OK, NAME, why)
        return True
    report.row(said.MISSING, NAME, why)
    if report.check:
        report.left(BY_HAND)
        return False
    words = []
    code = uncontracted(words.append)
    report.row(said.FAILED if code else said.DONE, NAME, words[-1].split(' - ', 1)[-1] if words else why)
    if code:
        report.left('%s failed - read the row above' % BY_HAND)
    return code == 0
