"""The STL as solids."""
import functools
import sys

from coaxial.graphics import crew, mesh
from coaxial.draw import orientation
from machine.body import stamped


#: In-memory decimates of the STL, keyed on (path, divisions, what it holds - `stamped.signed`):
#: a fresh export replaces them by itself, and NOTHING is written
#: beside the model - the mesh module's disk cache is deliberately
#: bypassed here.
MESHES = {}


def decimated(path, divisions):
    stamp = (path, divisions, stamped.signed(path))
    got = MESHES.get(stamp)
    if got is not None:
        return got
    # Six LODs and the shadow casters of one file coexist; only a runaway set -
    # a re-exported STL changing every stamp - clears the lot.
    if len(MESHES) > MESHES_KEPT:
        forget()
    got = MESHES[stamp] = mesh.clustered(mesh.loaded(path), divisions,
                                           keep=bore_keep)
    return got


#: THE BORE STAYS EXACT in every decimate: corners within BORE_KEEP of
#: the axis - the hole is 0.2 across at the origin, its wall 0.032
#: thick - are their own clusters. Clustered, the wall's rings merged
#: (0.032 against a 0.042 cell at grid 48) and the see-through came
#: out smaller and shifted from the mesh's circle the art is drawn
#: to, so the bench saw TWO holes at i -0.7063 j 0.2652 k -0.4117
#: real 0.5110: the art's blank, ringed, up and right of
#: the decimate's slit. 86 corners at radius 0.100, 257 triangles
#: touching them, against the 48 decimate's 5 645.
BORE_KEEP = 0.115
RIM_KEEP = 0.97


def bore_keep(corner):
    r2 = corner[0] * corner[0] + corner[1] * corner[1]
    return r2 < BORE_KEEP * BORE_KEEP or r2 > RIM_KEEP * RIM_KEEP


def forget():
    """Every solid this process holds, and the slab planes and outlines measured off them."""
    MESHES.clear()
    _PLANES.clear()
    for mod_name, attr in (('coaxial.graphics.creases', 'OUTLINES'),
                           ('coaxial.graphics.stereotype', 'STEREO'),
                           ('coaxial.graphics.wireframe', '_REACH')):
        mod = sys.modules.get(mod_name)
        cache = getattr(mod, attr, None) if mod is not None else None
        if isinstance(cache, dict):
            cache.clear()


#: Decimates kept before the cache is emptied - six LODs and the shadow
#: casters of one file coexist, so only a runaway set clears it.
MESHES_KEPT = 8


#: The decimation each zoom band earns, (zoom below, grid divisions).
#: Finer decimates cost real raster time - measured at 94x36, single
#: process: 16 -> 7.8 ms, 24 -> 13, 32 -> 29, 48 -> 37, 64 -> 63 - so
#: each only draws past the zoom that can see it. The parse is 0.46 s
#: once a process, then 0.14-0.18 s a grid; all six 1.2 s in parallel,
#: each worker parsing its own - which is why a view loads
#: them up front, behind its boot strip, not on the first zoom that
#: wants one.
LODS = ((1.0, 12), (1.5, 16), (2.0, 24), (2.7, 32), (3.6, 48), (None, 64))


def decimate_missing(path, stamp, missing, progress):
    """The absent decimates, built by the crew at once."""
    if len(MESHES) + len(missing) > MESHES_KEPT:
        forget()
    for divisions, solid in crew.decimate(path, missing, progress, keep=bore_keep).items():
        MESHES[(path, divisions, stamp)] = solid


@functools.cache
def parametric():
    """The parametric board, only for a tree without the STL - once,
    since `facets` at 48 steps is not free."""
    return orientation.facets(steps=48, relief=1.5)


@functools.cache
def _parametric_casters():
    """The parametric board for the shadow pass, without an STL."""
    return orientation.facets(steps=20, relief=1.5)


#: The shadow pass's grid: the same STL, coarser than any level of detail.
CASTERS = 10


def casters() -> tuple:
    """The shadow pass's own solid: the same STL, coarser still."""
    try:
        return decimated(orientation.MODEL, CASTERS)
    except (OSError, ValueError):
        return _parametric_casters()


#: A level over the slab's most populated one is its top at this share of that one's corners, this far over it.
SLAB_TOP_SHARE, SLAB_LEAST = 0.6, 0.02


def slab_top(pos):
    """The z of the slab's top face, from the mesh: the most populated z
    level - unless a level at least 60 % as populated lies a millimetre
    or more ABOVE it, which is the slab's other face when the bottom
    happened to win the count.
    """
    counts = {}
    for i in range(2, len(pos), 3):
        key = round(pos[i], 4)
        counts[key] = counts.get(key, 0) + 1
    if not counts:
        return 0.0
    mode = max(counts, key=lambda k: counts[k])
    floor = SLAB_TOP_SHARE * counts[mode]
    higher = [z for z, n in counts.items()
              if n >= floor and z - mode >= SLAB_LEAST]
    return max(higher) if higher else mode


#: A z level this share of the slab's most populated one, at least
#: 0.02 units (a millimetre) under the top, is the slab's bottom face.
SLAB_BOTTOM_SHARE = 0.3


def slab_bottom(pos, top):
    """The z of the slab's bottom face, from the mesh: the most populated
    level a millimetre or more under `top` that still carries
    SLAB_BOTTOM_SHARE of the top's population - or None for a slab with
    one face, like the suite's synthetic one.
    """
    counts = {}
    for i in range(2, len(pos), 3):
        key = round(pos[i], 4)
        counts[key] = counts.get(key, 0) + 1
    if not counts:
        return None
    floor = SLAB_BOTTOM_SHARE * max(counts.values())
    under = [z for z, n in counts.items() if n >= floor and top - z >= SLAB_LEAST]
    return max(under, key=lambda z: counts[z]) if under else None


#: Per solid, by identity: the slab's (top, bottom) z, the faces the
#: art is read on - measured off the solid's own vertices once.
_PLANES = {}


def slab_planes(solid):
    """(top, bottom) of `solid`'s slab, from its vertices (`slab_top`,
    `slab_bottom`), once per solid."""
    got = _PLANES.get(id(solid))
    if got is not None and got[0] is solid:
        return got[1]
    if len(_PLANES) > MESHES_KEPT:
        _PLANES.clear()
    top = slab_top(solid[0])
    planes = (top, slab_bottom(solid[0], top))
    _PLANES[id(solid)] = (solid, planes)
    return planes
