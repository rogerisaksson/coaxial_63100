"""A software OpenGL for the robot's eyes where no driver is: Mesa's, or on a Mac with none Apple's.

    opengl.laid()        # before a renderer is made (`machine.eyes.sight_eyes.Eyes`)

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

Apple's software renderer leaves out a quad that reaches well past its picture: of a box alone, the eye 1.57 m over
it, a quad 1.5 m across went at some places of the eye and one of 0.75 m and under at none of 900 - the floor's slabs,
25 m a quad, at every pixel, and walls with them. So where Mesa's off-screen library is laid on a Mac - SOFTWARE
names it, or setup or a job has put it under HOME (tools/setup/opengl_mac.py) - MuJoCo draws by that one
(`_on_mesa`), llvmpipe as on Linux: every box of that probe drawn, 36 frames of 1280 by 960 in 0.55 s.
"""
import contextlib
import ctypes
import functools
import glob
import os
import sys
import typing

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
#: Mesa's off-screen library on a Mac in a release's folder, and what MuJoCo's loader is led to it by (`_on_mesa`):
#: the folder the process stands in the while, the framework's folder and the library's name in it.
MAC_LIBRARY, LED = os.path.join('lib', 'libOSMesa.8.dylib'), ('cwd', os.path.join('Frameworks', 'OpenGL.framework'), 'OpenGL')
#: Mesa's variable and what it is told there: the one extension hidden whose function libOSMesa does not name
#: (glClipControl; of the 505 MuJoCo's loader asks for it names all but that and eleven it never calls) - the loader
#: takes a function by its name alone on a Mac, the extension said it was there, and the first frame called address 0.
HIDES, HIDDEN = 'MESA_EXTENSION_OVERRIDE', '-GL_ARB_clip_control'
#: OSMesa's numbers of a context's colours and of a byte a channel; the font's scale MuJoCo's first context is made at.
RGBA, BYTE, SCALE = 0x1908, 0x1401, 150


def found(home=HOME):
    """Mesa's library - opengl32.dll, on a Mac libOSMesa -: the one SOFTWARE names, else the newest release under
    `home`; None where there is none."""
    library = MAC_LIBRARY if sys.platform == 'darwin' else LIBRARY
    return os.environ.get(SOFTWARE) or next(iter(sorted(glob.glob(os.path.join(home, '*', library)), reverse=True)), None)


def _on_mesa(named):
    """MuJoCo drawn on a Mac by Mesa's off-screen library `named`, on the processor: the class its renderer makes a
    context of laid as one of Mesa's own, and MuJoCo's loader led to Mesa's functions - it opens
    "../Frameworks/OpenGL.framework/OpenGL" from where the process stands before the system's own, so the process
    stands in a folder of the release that has that one (LED) while MuJoCo's first context is made, a context of
    Mesa's current. `named`."""
    import mujoco
    from mujoco.rendering.classic import gl_context
    engine: typing.Any = mujoco
    os.environ.setdefault(HIDES, HIDDEN)
    mesa = ctypes.CDLL(named, mode=ctypes.RTLD_GLOBAL)
    mesa.OSMesaCreateContextExt.restype = ctypes.c_void_p
    mesa.OSMesaCreateContextExt.argtypes = (ctypes.c_uint, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_void_p)
    mesa.OSMesaMakeCurrent.argtypes = (ctypes.c_void_p, ctypes.c_void_p, ctypes.c_uint, ctypes.c_int, ctypes.c_int)
    mesa.OSMesaDestroyContext.argtypes = (ctypes.c_void_p,)

    class OnMesa:
        """A context of Mesa's own, its picture a buffer here: MuJoCo's `GLContext` in its three calls."""

        def __init__(self, max_width, max_height):
            self._size = (max(1, int(max_width)), max(1, int(max_height)))
            self._buffer = ctypes.create_string_buffer(4 * self._size[0] * self._size[1])
            self._context = mesa.OSMesaCreateContextExt(RGBA, BITS[2], BITS[3], 0, None)
            if not self._context:
                raise RuntimeError('Mesa made no context')

        def make_current(self):
            if not mesa.OSMesaMakeCurrent(self._context, self._buffer, BYTE, *self._size):
                raise RuntimeError('Mesa made its context not current')

        def free(self):
            context, self._context = self._context, None
            if context:
                mesa.OSMesaDestroyContext(context)

    lib, release = os.path.dirname(named), os.path.dirname(os.path.dirname(named))
    stood, framework, name = os.path.join(release, LED[0]), os.path.join(release, LED[1]), os.path.join(lib, LED[2])
    os.makedirs(stood, exist_ok=True)
    os.makedirs(os.path.dirname(framework), exist_ok=True)
    for link, to in ((framework, lib), (name, os.path.basename(named))):
        with contextlib.suppress(FileExistsError):      # the robot's loop and its camera apart lay them at once
            os.symlink(to, link)
    first, was = OnMesa(1, 1), os.getcwd()
    first.make_current()
    os.chdir(stood)
    try:
        engine.MjrContext(engine.MjModel.from_xml_string('<mujoco/>'), SCALE).free()
    finally:
        os.chdir(was)
        first.free()
    setattr(gl_context, 'GLContext', OnMesa)
    if hasattr(mujoco, 'GLContext'):
        setattr(mujoco, 'GLContext', OnMesa)
    return named


def _on_a_mac():
    """MuJoCo's context on a Mac: by Mesa where its library is laid (`found`, `_on_mesa`), its path. Else, where the
    Mac's CGL makes none of MuJoCo's own, accelerated one: the class its renderer makes a context of
    (mujoco.rendering.classic.gl_context.GLContext) laid as MuJoCo's own with every attribute but the accelerated
    one, which any renderer the system lists may take - APPLE then; None where MuJoCo's own is made."""
    named = found()
    if named:
        return _on_mesa(named)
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
    """The software OpenGL where the system's own makes no renderer: Mesa's loaded where one is there (`found`), on
    Windows and on a Mac, its path; APPLE on a Mac with none laid whose CGL makes MuJoCo no accelerated context
    (`_on_a_mac`); None where the system's is used."""
    if sys.platform == 'darwin':
        return _on_a_mac()
    named = found() if sys.platform == 'win32' else None
    if not named:
        return None
    os.environ.setdefault(GALLIUM, ON_PROCESSOR)
    for path in (os.path.join(os.path.dirname(named), DRIVER), named):
        ctypes.WinDLL(path)
    return named
