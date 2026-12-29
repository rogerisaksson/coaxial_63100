"""A core's library where it is built or can be here, None where neither: its numpy twin then, said.

    path = found.library(SOURCES, INCLUDES, 'raster', FLAGS)
    if path is None:                 # no library of these sources, and no compiler to build one
        return None                  # the caller's numpy twin

A compiler builds a core and loads none: asked for first, as each of these did, a machine whose terminal did not find one
drew every page in numpy with the library beside it, and said nothing - SHAFT ANGLE's first frame 2.8 s for 0.55, each after
it 62 ms for 27.
"""
import sys

from tools.cores import build


def library(sources, includes, name, extra=()):
    """The path of `build.cached`'s library, built now where it is not yet; None, said on stderr, where it is not and no
    compiler is here."""
    if build.is_built(sources, includes, name, extra) or build.find_cc() is not None:
        return build.cached(sources, includes, name, extra)[0]
    print('%s stays on its numpy twin, slower: not built here, and no C compiler found (setup lays one)' % name, file=sys.stderr)
    return None
