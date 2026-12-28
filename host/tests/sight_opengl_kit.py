"""The OpenGL the robot's eyes draw on; the checks that skip where they draw few frames.

The software one where one is named (test_sight); where the relay tells the eyes draw few frames (`spread.FRAMES`),
the checks that draw many skipped by its reason."""
import ctypes
import os
import pathlib

from machine.eyes import opengl
from tools.dev import spread
from tools.setup import opengl as fetched

#: OpenGL's name of a context's renderer (GL_RENDERER); a Mac's OpenGL, its framework's library.
RENDERER = 0x1F01
FRAMEWORK = '/System/Library/Frameworks/OpenGL.framework/OpenGL'
INPUTS = pathlib.Path(__file__).resolve().parents[2] / '.github' / 'inputs_windows.txt'


def few_frames(report, *names):
    """Whether this run's eyes draw few frames - its platform's OpenGL software alone and slow, as the relay tells it
    (`spread.FRAMES`) -: there each check of `names`, one that draws many, skipped by that reason, the tally counting it
    skipped; where every frame is drawn, False and nothing skipped."""
    why = os.environ.get(spread.FRAMES)
    for name in names if why else ():
        report.skip(name, why)
    return bool(why)


def the_eyes_draw_on_the_opengl_named(report):
    """With the eyes' renderer made and its context this thread's: where `opengl.SOFTWARE` names Mesa's library or
    setup has laid one - opengl32.dll on Windows, libOSMesa on a Mac - the renderer is Mesa's on the processor; on a
    Mac with none whose CGL makes MuJoCo no accelerated context Apple's software one; and where neither none was
    laid. The gate's Windows inputs pin Mesa's file under the variable's name, the release and the bytes setup
    fetches; a Mac's builds are pinned where both setup and a job take them (tools/setup/opengl_mac.py)."""
    named, told = opengl.laid(), b''
    if named:
        gl = ctypes.WinDLL('opengl32') if os.name == 'nt' else ctypes.CDLL(FRAMEWORK if named == opengl.APPLE else named)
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
