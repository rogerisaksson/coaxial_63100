"""A software OpenGL for the robot's eyes on a Windows with no driver: Mesa's, loaded first.

    opengl.laid()        # before a renderer is made (`machine.eyes.sight.Eyes`)

MuJoCo's renderer draws through the system's OpenGL. A Windows with no card's driver - a CI runner, a virtual
machine - has only Windows' own, 1.1, and the renderer ends in gladLoadGL error. Where Mesa's opengl32.dll is laid -
SOFTWARE names it (the gate's inputs, pinned: .github/inputs_windows.txt), or setup has put it under HOME on a
machine whose own OpenGL made no renderer (tools/setup/opengl.py) - that one and its driver beside it are loaded
into the process first: the renderer's own load of opengl32.dll then finds Mesa's, drawn on the processor (llvmpipe)
as Mesa's EGL draws on Linux. Neither there, the system's.
"""
import ctypes
import functools
import glob
import os
import sys

#: The variable naming Mesa's opengl32.dll, its driver in the same folder; the driver's file; Mesa's variable and
#: the renderer asked of it, the processor's.
SOFTWARE, DRIVER, GALLIUM, ON_PROCESSOR = 'COAXIAL_OPENGL', 'libgallium_wgl.dll', 'GALLIUM_DRIVER', 'llvmpipe'
#: The user's folder setup unpacks Mesa's releases into, a folder a release; the library's file in one, x86-64's.
HOME = os.path.join(os.environ.get('LOCALAPPDATA') or os.path.expanduser(os.path.join('~', '.local', 'share')),
                    'coaxial_opengl')
LIBRARY = os.path.join('x64', 'opengl32.dll')


def found(home=HOME):
    """Mesa's opengl32.dll: the one SOFTWARE names, else the newest release under `home`; None where there is none."""
    return os.environ.get(SOFTWARE) or next(iter(sorted(glob.glob(os.path.join(home, '*', LIBRARY)), reverse=True)), None)


@functools.cache
def laid():
    """The software OpenGL loaded where one is there (`found`) on Windows, its path; None where the system's is used."""
    named = found() if sys.platform == 'win32' else None
    if not named:
        return None
    os.environ.setdefault(GALLIUM, ON_PROCESSOR)
    for path in (os.path.join(os.path.dirname(named), DRIVER), named):
        ctypes.WinDLL(path)
    return named
