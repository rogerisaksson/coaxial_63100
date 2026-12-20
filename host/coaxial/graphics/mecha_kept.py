"""Where the robot's drawn links are kept: by a digest of every file of the tree their drawing read.

Each limb is drawn in a process of its own that hears what it loads and opens (`tools.render.sourced`); the whole
laid of them lists those files for the build, and is kept by what they hold now, with the build's specs and name.
A file of the list changed, a spec, another build: another digest, the links drawn anew and listed anew.
"""
import contextlib
import functools
import json
import os
import threading
from typing import Any

from coaxial.graphics import head_coax
from machine.body import mechatronics

#: The tree's files a build's links were last drawn from, beside the links.
SOURCES_JSON = 'mecha_coax_%s_sources.json'
#: The array a limb's links carry the files their drawing read in.
_SOURCES = '_sources'


def listed_at(build=None):
    """Where the files the links of `build` (this one where None) were drawn from are listed."""
    return os.path.join(head_coax.CACHE_DIR, SOURCES_JSON % (build or mechatronics.cache_id()))


def listed(at=None):
    """[source] the links were last drawn from, as their drawing told; none before the first."""
    try:
        with open(at or listed_at(), encoding='utf-8') as f:
            return [str(s) for s in json.load(f)]
    except (OSError, ValueError):
        return []


@functools.lru_cache(maxsize=4)
def _sig(_stamp, build):
    """The digest of the listed files, the build's specs and its name, once a list a process."""
    from tools.render import sourced
    specs = {sourced.named(p) for p in mechatronics.body_sources()}
    return sourced.digest(sorted(set(listed()) | {s for s in specs if s}), build)


def sig():
    """The digest the links are kept by: what every file their drawing read holds now, the build's specs and name."""
    try:
        st = os.stat(listed_at())
        stamp: Any = (st.st_size, st.st_mtime_ns)
    except OSError:
        stamp = None
    return _sig(stamp, mechatronics.cache_id())


def whole_at():
    """Where the links are kept, all of them, for these sources."""
    return os.path.join(head_coax.CACHE_DIR, head_coax.MECHA_NPZ % sig())


def limb_at(name):
    """Where the links of the limb `name` stand till the whole is laid: what a process drew for another."""
    return os.path.join(head_coax.CACHE_DIR, head_coax.MECHA_NPZ % ('%s_%s' % (sig(), name)))


def _read(path):
    """(`{key: (corners, triangles, uv, materials)}`, [source]) of the links kept at `path`."""
    from coaxial.model.blocks import numpy as np
    with np.load(path, allow_pickle=False) as data:
        links = {k[:-2]: (data[k], data[k[:-2] + '_t'], data[k[:-2] + '_u'], data[k[:-2] + '_m'])
                 for k in data.files if k.endswith('_c')}
        return links, ([str(s) for s in data[_SOURCES]] if _SOURCES in data.files else [])


@contextlib.contextmanager
def _replacing(path):
    """A file to write beside `path`, laid at `path` whole once written or not at all: a reader meets the old or the new."""
    os.makedirs(head_coax.CACHE_DIR, exist_ok=True)
    tmp = head_coax.WRITTEN_NPZ % (path, os.getpid(), threading.get_ident())
    try:
        yield tmp
        try:
            os.replace(tmp, path)
        except PermissionError:
            if not os.path.isfile(path):
                raise
    finally:
        with contextlib.suppress(OSError):
            if os.path.exists(tmp):
                os.remove(tmp)


def _written(path, got, sources=()):
    """The links `got` kept at `path`, and the files their drawing read where told."""
    from coaxial.model.blocks import numpy as np
    arrays: dict[str, Any] = {k + suf: arr for k, vals in got.items() for suf, arr in zip(('_c', '_t', '_u', '_m'), vals)}
    if sources:
        arrays[_SOURCES] = np.array(sources, dtype=str)
    with _replacing(path) as tmp:
        np.savez(tmp, **arrays)


def _list(sources):
    """The files the links were drawn from, listed for the build."""
    with _replacing(listed_at()) as tmp, open(tmp, 'w', encoding='utf-8', newline='\n') as f:
        json.dump(sources, f, indent=0)


def laid(name, draw):
    """The links `draw()` draws of the limb `name`, kept for the process that lays the whole, with what it read."""
    from tools.render import sourced
    sourced.begin()
    at = limb_at(name)
    _written(at, draw(), sourced.read())


def whole(names):
    """`{key: (corners, triangles, uv, materials)}` of every limb of `names` in their order, kept whole: the limbs not
    kept drawn side by side, each in a process of its own (`abreast`), the files they read listed for the next."""
    from coaxial.graphics import abreast
    path = whole_at()
    if os.path.isfile(path):
        return _read(path)[0]
    at = {name: limb_at(name) for name in names}
    abreast.run({name: head_coax.LIMB_CODE % name for name, p in at.items() if not os.path.isfile(p)})
    got: dict[str, Any] = {}
    sources: set[str] = set()
    for p in at.values():
        links, used = _read(p)
        got.update(links)
        sources.update(used)
    _list(sorted(sources))
    _written(whole_at(), got)
    for p in at.values():                       # another process may read one this moment: its own to take away
        with contextlib.suppress(OSError):
            os.remove(p)
    return got
