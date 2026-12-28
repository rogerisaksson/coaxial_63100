"""The eyes' OpenGL: the system's where it makes a renderer, Mesa's fetched where it makes none.

A Windows with no card's driver - a virtual machine, a CI runner - has Windows' own OpenGL 1.1 alone, and MuJoCo's
renderer ends there in gladLoadGL error: the robot sees nothing. Asked of the machine itself, a renderer made in a
process apart; where none is made, Mesa's software OpenGL is laid per user with no administrator's yes, where the
eyes look for it (machine/eyes/opengl.py, read once the packages stand: a bare python has not what it imports). One
release here and on CI (.github/inputs_windows.txt). A Mac with no accelerated renderer makes one of Apple's software
renderer, which leaves quads out of its pictures: there Mesa is laid as well (tools/setup/opengl_mac.py, CI's too).
"""
import os
import platform
import subprocess
import sys
import tempfile

from tools.setup import opengl_mac, ran, said
from tools.setup.fetched import FAULTS, fetched

#: The release, and where its project keeps its builds.
RELEASE, FROM = '26.3.2', 'https://github.com/pal1000/mesa-dist-win/releases/download/%s/'
#: Mesa's builds: the system and the processor, the file, its sha256. Mesa's project builds none for an arm64 Windows.
BUILDS = {('Windows', 'AMD64'): ('mesa3d-26.3.2-release-msvc.7z',
                                 'c84f03ab5732298821e9d72c9d459f5301a1f1a98ce9a195f0e5fabfc8056d08')}
#: A renderer made of the smallest model, as the eyes make theirs: 0 where the machine's OpenGL serves it - not where
#: the one made is Apple's software renderer, which serves the eyes no whole picture.
RENDERS = ('-c', 'import mujoco; from machine.eyes import opengl; named = opengl.laid(); mujoco.Renderer('
           'mujoco.MjModel.from_xml_string("<mujoco><worldbody><geom size=\'1\'/></worldbody></mujoco>"), 8, 8); '
           'raise SystemExit("drawn by %s" % named if named == opengl.APPLE else 0)')
#: The system and the processor Mesa is laid for from conda-forge's builds (`opengl_mac`).
MAC = ('Darwin', 'arm64')
#: Windows' own tar, which reads a 7z; the row's name.
TAR, NAME = os.path.join('System32', 'tar.exe'), "the eyes' OpenGL"


def unpacked(archive, into):
    """Mesa's `archive`, a 7z, unpacked into the folder `into` by Windows' own tar."""
    os.makedirs(into, exist_ok=True)
    subprocess.run([os.path.join(os.environ['SYSTEMROOT'], TAR), '-xf', archive, '-C', into], check=True)


def laid(report, home=None):
    """The eyes' OpenGL where a renderer is made on this machine, Mesa's fetched under `home` (the eyes' own, unless
    told) where none is: whether one is."""
    from machine.eyes import opengl
    home = home or opengl.HOME
    code, word = ran.host(*RENDERS)
    if code == 0:
        report.row(said.OK, NAME, opengl.found(home) or "the system's")
        return True
    machine = (platform.system(), platform.machine())
    own = (opengl_mac.BUILDS[0][0], None) if machine == MAC else BUILDS.get(machine)
    if own is None or opengl.found(home):
        report.row(said.NOTE, NAME, 'no renderer made (%s)%s: the robot sees nothing here' % (
            word, '' if own else ', and no software OpenGL is built for %s %s' % machine))
        return False
    name, digest = own
    report.row(said.MISSING, NAME, 'no renderer made (%s): %s' % (word, name))
    source, into = (opengl_mac.FROM + name, os.path.join(home, opengl_mac.RELEASE)) if machine == MAC else (
        FROM % RELEASE + name, os.path.join(home, RELEASE))
    if report.check:
        report.left('%s under %s' % (source, into))
        return False
    try:
        if machine == MAC:
            opengl_mac.laid(home)
        else:
            os.makedirs(home, exist_ok=True)
            with tempfile.TemporaryDirectory(dir=home) as scratch:
                unpacked(fetched(source, digest, scratch), into)
    except FAULTS as e:
        print(e, file=sys.stderr)
    code, word = ran.host(*RENDERS)
    report.row(said.FAILED if code else said.DONE, NAME, word if code else opengl.found(home))
    if code:
        report.left('%s under %s' % (source, into))
    return code == 0
