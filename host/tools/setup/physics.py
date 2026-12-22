"""MuJoCo where its release has no wheel, an Intel Mac and FreeBSD: its Python built here of it.

Every machine runs one MuJoCo (host/requirements.txt): a newer one that has the wheel would be another simulator. The
project's own library for macOS holds both processors, so its source distribution - what pip takes where there is no
wheel - is built against that library, which MUJOCO_PATH and MUJOCO_PLUGIN_PATH name to it. For FreeBSD the project
makes no library: the release's own source is built first, the library and its plugins alone (`_built`).
"""
import glob
import os
import platform
import shutil
import subprocess
import sys
import tempfile

from tools.setup.fetched import fetched, unpacked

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


def here():
    """Whether this machine is one MuJoCo is built on."""
    return (sys.platform, platform.machine()) == INTEL_MAC or FREEBSD


def _built():
    """MuJoCo's library and its plugins built of the release's source and laid under KEPT, where they are not yet."""
    if os.path.isfile(os.path.join(KEPT, BUILT)):
        return
    os.makedirs(os.path.join(KEPT, PLUGGED), exist_ok=True)
    with tempfile.TemporaryDirectory(dir=KEPT) as scratch:
        unpacked(fetched(SOURCE, SOURCE_DIGEST, scratch), scratch)
        build = os.path.join(scratch, 'build')
        for run in (['-S', os.path.join(scratch, 'mujoco-' + RELEASE), '-B', build, '-G', 'Ninja',
                     '-DCMAKE_BUILD_TYPE=Release', '-DCMAKE_INSTALL_PREFIX=' + KEPT, *ALONE],
                    ['--build', build]):
            subprocess.run(['cmake', *run], check=True)
        for plugin in glob.glob(os.path.join(build, LIBRARIES, PLUGIN)):
            if not os.path.islink(plugin) and os.path.basename(plugin) != os.path.basename(BUILT):
                shutil.copy2(plugin, os.path.join(KEPT, PLUGGED))
        subprocess.run(['cmake', '--install', build], check=True)       # last: the library says the rest is there


def environment():
    """What pip's environment takes for the build, the library fetched or built where it is not here; {} on any
    other machine."""
    if not here():
        return {}
    if FREEBSD:
        _built()
        return {'MUJOCO_PATH': KEPT, 'MUJOCO_PLUGIN_PATH': os.path.join(KEPT, PLUGGED), **PORTS, **WINDOWS}
    if not os.path.isdir(os.path.join(KEPT, FRAMEWORK)):
        os.makedirs(KEPT, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=KEPT) as scratch:
            unpacked(fetched(LIBRARY, DIGEST, scratch), KEPT)
    return {'MUJOCO_PATH': KEPT, 'MUJOCO_PLUGIN_PATH': os.path.join(KEPT, PLUGINS)}
