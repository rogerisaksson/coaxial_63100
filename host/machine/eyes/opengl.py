"""A software OpenGL for the robot's eyes where no driver is: Mesa's on Windows, Apple's on a Mac.

    opengl.laid()        # before a renderer is made (`machine.eyes.sight.Eyes`)

MuJoCo's renderer draws through the system's OpenGL. A Windows with no card's driver - a CI runner, a virtual
machine - has only Windows' own, 1.1, and the renderer ends in gladLoadGL error. Where Mesa's opengl32.dll is laid -
SOFTWARE names it (the gate's inputs, pinned: .github/inputs_windows.txt), or setup has put it under HOME on a
machine whose own OpenGL made no renderer (tools/setup/opengl.py) - that one and its driver beside it are loaded
into the process first: the renderer's own load of opengl32.dll then finds Mesa's, drawn on the processor (llvmpipe)
as Mesa's EGL draws on Linux. Neither there, the system's.

A Mac with no accelerated renderer - a CI runner, a virtual machine: the one renderer its CGL lists is Apple's
software one - makes MuJoCo's own context none: that asks for an accelerated renderer alone, and CGL answers invalid
pixel format. There the class MuJoCo's renderer makes its context of is laid as the same context without that one
attribute (`_on_a_mac`): Apple's software renderer takes it, OpenGL 2.1 with the framebuffer objects MuJoCo draws on.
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
#: A Mac's own software renderer, as its OpenGL names it. And MuJoCo's own context's pixel format (mujoco.cgl):
#: the bits of its colour, alpha, depth and stencil, its sample buffers and the samples in one.
APPLE = 'Apple Software Renderer'
BITS, BUFFERS, SAMPLES = (24, 8, 24, 8), 1, 4


def found(home=HOME):
    """Mesa's opengl32.dll: the one SOFTWARE names, else the newest release under `home`; None where there is none."""
    return os.environ.get(SOFTWARE) or next(iter(sorted(glob.glob(os.path.join(home, '*', LIBRARY)), reverse=True)), None)


def _on_a_mac():
    """MuJoCo's context on a Mac whose CGL makes none of its own, accelerated one: the class its renderer makes a
    context of (mujoco.rendering.classic.gl_context.GLContext) laid as MuJoCo's own with every attribute but the
    accelerated one, which any renderer the system lists may take - APPLE then; None where MuJoCo's own is made."""
    import mujoco
    from mujoco import cgl as own
    from mujoco.cgl import cgl
    from mujoco.rendering.classic import gl_context
    try:
        own.GLContext(0, 0).free()
        return None
    except cgl.CGLError:
        pass
    attribute, sizes = cgl.CGLPixelFormatAttribute, zip(
        ('CGLPFAColorSize', 'CGLPFAAlphaSize', 'CGLPFADepthSize', 'CGLPFAStencilSize'), BITS)
    asked = (attribute.CGLPFAOpenGLProfile, cgl.CGLOpenGLProfile.CGLOGLPVersion_Legacy,
             *(word for name, bits in sizes for word in (getattr(attribute, name), bits)),
             attribute.CGLPFAMultisample, attribute.CGLPFASampleBuffers, BUFFERS, attribute.CGLPFASample, SAMPLES, 0)

    class OnProcessor(own.GLContext):
        """MuJoCo's CGL context, asked of any renderer the system lists."""

        def __init__(self, max_width, max_height):      # pylint: disable=super-init-not-called
            del max_width, max_height                   # as MuJoCo's own: a context has no size
            self._pix, self._context = cgl.CGLPixelFormatObj(), cgl.CGLContextObj()
            cgl.CGLChoosePixelFormat((ctypes.c_int * len(asked))(*asked), ctypes.byref(self._pix),
                                     ctypes.byref(cgl.GLint()))
            cgl.CGLCreateContext(self._pix, 0, ctypes.byref(self._context))

    gl_context.GLContext = OnProcessor
    if hasattr(mujoco, 'GLContext'):
        mujoco.GLContext = OnProcessor
    return APPLE


@functools.cache
def laid():
    """The software OpenGL where the system's own makes no renderer: Mesa's loaded where one is there (`found`) on
    Windows, its path; APPLE on a Mac whose CGL makes MuJoCo no accelerated context (`_on_a_mac`); None where the
    system's is used."""
    if sys.platform == 'darwin':
        return _on_a_mac()
    named = found() if sys.platform == 'win32' else None
    if not named:
        return None
    os.environ.setdefault(GALLIUM, ON_PROCESSOR)
    for path in (os.path.join(os.path.dirname(named), DRIVER), named):
        ctypes.WinDLL(path)
    return named
