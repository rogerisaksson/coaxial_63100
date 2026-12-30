"""The libraries this desk's trees have built, one shelf for them all: what one built, another takes.

    shelf.taken(lib)      # whether another tree's build of the same name is laid as `lib`
    shelf.put(lib)        # `lib`, just built, for the others

A library is named by its code and its flags, no tree's place in it (`build.library_path`), and each tree built its own: thirteen
on one desk held 2925 texts of 944 codes. A shelf a compiler (its file, its size and its time), as a library is its compiler's
too. None on a runner, one tree's for an hour, nor for a build that counts (gcov), whose notes lie beside its own objects.
"""
import contextlib
import glob
import hashlib
import os
import shutil
import threading

from tools.cores import compiler, kept_libs

#: Where this user's shelves are, and the most each holds, bytes: what was taken last stays.
SHELVES = os.path.join(os.environ.get('LOCALAPPDATA') or os.path.expanduser(os.path.join('~', '.cache')), 'coaxial_63100', 'built')
SHELF_B = 2_000_000_000


def _folder():
    """This compiler's shelf, None where there is none to be."""
    from tools.dev import background
    cc = compiler.find_cc()
    if cc is None or background.runner() or os.environ.get(compiler.GCOV_VAR) or not os.path.isfile(cc):
        return None
    stands = os.stat(cc)
    told = '%s %d %d' % (os.path.normcase(os.path.abspath(cc)), stands.st_size, stands.st_mtime_ns)
    return os.path.join(SHELVES, hashlib.sha1(told.encode()).hexdigest()[:12])


def of_the_tree(lib):
    """Whether `lib` is built where the tree's are (`kept_libs.OUT`): a check's own folder shelves nothing."""
    return os.path.normcase(os.path.dirname(os.path.abspath(lib))) == os.path.normcase(kept_libs.OUT)


def _laid(path, at):
    """`path` copied to `at` whole or not at all."""
    part = '%s.%d.%d' % (at, os.getpid(), threading.get_ident())
    shutil.copyfile(path, part)
    kept_libs.lay(part, at)


def taken(lib):
    """Whether `lib` is laid from the shelf, what its build warned first."""
    folder = _folder() if of_the_tree(lib) else None
    at = os.path.join(folder or '', os.path.basename(lib))
    if folder is None or not kept_libs.laid(at):
        return False
    with contextlib.suppress(OSError):
        _laid(at + kept_libs.WARNINGS, lib + kept_libs.WARNINGS)
        _laid(at, lib)
        kept_libs.used(at)
        return True
    return False


def put(lib):
    """`lib` on the shelf, what it has no room for gone from it (`kept_libs.room`)."""
    folder = _folder() if of_the_tree(lib) else None
    if folder is None:
        return
    with contextlib.suppress(OSError):
        os.makedirs(folder, exist_ok=True)
        _laid(lib + kept_libs.WARNINGS, os.path.join(folder, os.path.basename(lib) + kept_libs.WARNINGS))
        _laid(lib, os.path.join(folder, os.path.basename(lib)))
        held = [lib for lib in glob.glob(os.path.join(folder, '*')) if not lib.endswith(kept_libs.WARNINGS)]
        for old in set(held).difference(kept_libs.room([(lib, os.path.getmtime(lib)) for lib in held], SHELF_B)):
            os.remove(old)
            os.remove(old + kept_libs.WARNINGS)
