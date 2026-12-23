"""The OpenGL the robot's eyes draw on: the software one where one is named (test_sight)."""
import ctypes
import os
import pathlib

from machine.eyes import opengl
from tools.setup import opengl as fetched

#: OpenGL's name of a context's renderer (GL_RENDERER); a Mac's OpenGL, its framework's library.
RENDERER = 0x1F01
FRAMEWORK = '/System/Library/Frameworks/OpenGL.framework/OpenGL'
INPUTS = pathlib.Path(__file__).resolve().parents[2] / '.github' / 'inputs_windows.txt'


def the_eyes_draw_on_the_opengl_named(report):
    """With the eyes' renderer made and its context this thread's: where `opengl.SOFTWARE` names Mesa's opengl32.dll
    or setup has laid one on Windows the renderer is Mesa's on the processor, on a Mac whose CGL makes MuJoCo no
    accelerated context Apple's software one, and where neither none was laid; the gate's Windows inputs pin Mesa's
    file under the variable's name, the release and the bytes setup fetches."""
    named, told = opengl.laid(), b''
    if named:
        gl = ctypes.WinDLL('opengl32') if os.name == 'nt' else ctypes.CDLL(FRAMEWORK)
        gl.glGetString.restype = ctypes.c_char_p
        told = gl.glGetString(RENDERER) or b''
    drawn_by = opengl.APPLE if named == opengl.APPLE else opengl.ON_PROCESSOR
    report.check("the eyes draw on the software OpenGL where one is named, on the system's where none is",
                 (drawn_by.encode() in told) if named else (named is None), (named, told))
    rows = [line.split() for line in INPUTS.read_text(encoding='utf-8').splitlines() if line and not line.startswith('#')]
    pinned = [row[1:] for row in rows if row[0].upper() == opengl.SOFTWARE]
    name, digest = fetched.BUILDS[('Windows', 'AMD64')]
    report.check("the gate's Windows inputs pin it under the variable's name, its file where the eyes look in a "
                 "release, the release and its bytes the ones setup fetches on a machine with no driver",
                 pinned == [[digest, opengl.LIBRARY.replace('\\', '/'), fetched.FROM % fetched.RELEASE + name]], pinned)
