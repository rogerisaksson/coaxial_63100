"""The tree's files a process loaded and opened: what a drawing it kept stands on, and their digest.

    sourced.begin()                          # from now on, the files this process opens are heard
    used = sourced.read()                    # ['coaxial/graphics/mecha_coax.py', 'machine/library/motors.toml', ...]
    key = sourced.digest(used, build)        # what those files hold now, and `build`: a drawing's own name

A drawing kept on disk is good while every file it read holds what it held: the modules its process loaded (all of
them, what imports them aside) and the files it opened under the tree - specs, tables, pictures. The process that
draws begins hearing before it imports anything of the drawing, so a spec read at an import is heard too.
"""
import hashlib
import os
import sys

from tools import HOST

#: Under the tree, what is none of its sources: the modules' compiled copies.
COMPILED = '__pycache__'
#: The paths this process opened since `begin`; whether it listens, and whether a digest of its own reads mutes it.
_opened: set[str] = set()
_state = {'heard': False, 'muted': False}


def _heard(event, args):
    """An audit event: the path of a file this process opened, kept."""
    if event == 'open' and not _state['muted'] and args and isinstance(args[0], (str, os.PathLike)):
        _opened.add(str(os.fspath(args[0])))


def begin():
    """From now on, the files this process opens are heard: once a process, a hook staying to its end."""
    if not _state['heard']:
        _state['heard'] = True
        sys.addaudithook(_heard)


def named(path, root=HOST):
    """`path` as the tree under `root` names it, '/'-joined; None where it is none of the tree's files."""
    full = os.path.abspath(path)
    top = os.path.normcase(os.path.abspath(root)) + os.sep
    if not os.path.normcase(full).startswith(top) or not os.path.isfile(full):
        return None
    rel = full[len(top):].replace(os.sep, '/')
    return None if COMPILED in rel.split('/') else rel


def read(root=HOST):
    """[source] - each module this process loaded and each file it opened since `begin` that is the tree's own."""
    paths = {getattr(m, '__file__', None) for m in list(sys.modules.values())} | _opened
    return sorted({rel for rel in (named(p, root) for p in paths if isinstance(p, str)) if rel})


def digest(sources, *also, root=HOST):
    """A short fingerprint of what the tree's `sources` hold now, and of `also`: a file gone told as gone."""
    sha = hashlib.sha256(repr(also).encode('utf-8'))
    _state['muted'] = True                       # the digest's own reads are none of a drawing's
    try:
        for rel in sources:
            sha.update(rel.encode('utf-8') + b'\0')
            try:
                with open(os.path.join(root, *rel.split('/')), 'rb') as f:
                    sha.update(f.read())
            except OSError:
                sha.update(b'\0gone')
            sha.update(b'\0')
    finally:
        _state['muted'] = False
    return sha.hexdigest()[:16]
