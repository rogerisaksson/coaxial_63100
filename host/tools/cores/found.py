"""A core where it is built or can be here, None where neither: its twin in Python then, and why.

    path = found.library(SOURCES, INCLUDES, 'raster', FLAGS)           # its library's path, for its caller to load
    made = found.extension('_quick', SOURCES, includes, NAMED, FLAGS)  # an extension of this interpreter, loaded
    found.here(library, SOURCES, INCLUDES, 'raster', FLAGS)            # whether it is loaded, or built on the disk
    found.WHY                                                          # {name: why} of each this process stands without

A compiler builds a core and loads none: asked for first, as each of these did, a machine whose terminal did not find one
drew every page in numpy with the library beside it, and said nothing - SHAFT ANGLE's first frame 2.8 s for 0.55, each after
it 62 ms for 27. A source the compiler refuses is none either: raised through whoever asked, the front page had the same
sixteen sources compiled again at each frame, 1.5 s a time, till one of them ended the terminal.
"""
import importlib.machinery
import importlib.util
import re
import sys

from tools.cores import build

#: Why each core that this process stands without is not here, by the name it is built under.
WHY: dict[str, str] = {}
#: What is said of a core that is not here, where its loader has no other word for it.
TWIN = 'stays on its twin in Python, slower'
#: A file's folder before its name, line and column, as a compiler names what it refuses.
FOLDER = re.compile(r'^.*[\\/](?=[^\\/]+:\d+:)')


def told(why):
    """The line of `why` that says what was refused, its file named alone: a compiler's first error, else its first line."""
    lines = [line.strip() for line in why.splitlines() if line.strip()]
    return FOLDER.sub('', next((line for line in lines if 'error' in line), lines[0] if lines else ''))


def without(name, why, instead=TWIN):
    """None: `name` is not here, `why` kept (WHY) and said on stderr, with what comes `instead` of it."""
    WHY[name] = why
    print('%s %s: %s' % (name, instead, told(why)), file=sys.stderr)


def library(sources, includes, name, extra=(), instead=TWIN):
    """The path of `build.cached`'s library, built now where it is not yet; None where no compiler is here to build it, or
    the one here refuses it, and what comes `instead` of it said."""
    try:
        return build.cached(sources, includes, name, extra)[0]
    except RuntimeError as refused:
        return without(name, str(refused), instead)


def extension(module, sources, includes, name, extra=()):
    """The extension of this interpreter whose own name is `module`, built as `library` and loaded; None where neither."""
    path = library(sources, includes, name, extra)
    if path is None:
        return None
    loader = importlib.machinery.ExtensionFileLoader(module, path)
    try:
        made = importlib.util.module_from_spec(importlib.machinery.ModuleSpec(module, loader, origin=path))
        loader.exec_module(made)
    except ImportError as refused:
        return without(name, str(refused))
    return made


def here(loader, sources, includes, name, extra=()):
    """Whether a core is here: loaded in this process by its `loader` (kept by functools), or its library built on the disk
    - not one the loader has found refused."""
    return (loader.cache_info().currsize > 0 and loader() is not None) or build.is_built(sources, includes, name, extra)
