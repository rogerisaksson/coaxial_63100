"""What of a C source makes its library another: its code, no comment, no line, no tree (test_setup)."""
import importlib
import os
import tempfile
import time

#: How far ahead of the clock a check's files are written, s: just written, however long the check takes.
AHEAD_S = 3600.0
#: Pairs of C that are one to a compiler, and pairs that are not.
ALIKE = ((b'int a; /* one */\n', b'int a;\n'), (b'/* gone */\n\nint a;\n', b'int a;\n'), (b'f(/* x */ 1);', b'f(/* why */ 1);'),
         (b'#define A 1 /* t\n t */ + 2\n', b'#define A 1 /* u */ + 2\n'), (b'int a; // z\r\n', b'int a;\n'))
APART = ((b's = "a /* b */";', b's = "a";'), (b's = "a  b";', b's = "a b";'), (b'#define A\nb', b'#define A b'),
         (b"c = '\"'; /* a */ d", b"c = '\"'; /* a */ e"), (b'x; // __LINE__ 1', b'x; // __LINE__ 2'))


def _wrote(path, says, at):
    """`says` in the file at `path`, its time `at` whichever write it is: two within one tick of a file system's clock bear one."""
    with open(path, 'w', encoding='ascii', newline='\n') as f:
        f.write(says)
    os.utime(path, (at, at))


def test_a_comment_builds_nothing(report):
    """`ccode.bare`: C apart in its comments and blank lines alone is one, a string kept as it stands; and so a library whose
    source had a comment put right is the one laid (`build.library_path`), one whose code changed another, and one built for
    gcov, that counts lines, another by its comment too."""
    from tools.cores import build, ccode
    from tools.cores.compiler import GCOV_VAR
    report.check('comments and blank lines are no code, strings and lines are', all(
        ccode.bare(a) == ccode.bare(b) for a, b in ALIKE) and all(ccode.bare(a) != ccode.bare(b) for a, b in APART),
        [ccode.bare(a) for a, _b in ALIKE + APART])
    was, folder, at = os.environ.pop(GCOV_VAR, None), os.path.join(build.REPO, 'build'), time.time() + AHEAD_S
    os.makedirs(folder, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=folder) as top:
        def named(text, header='#define K 1\n'):
            """The library's path of a source and a header of this tree's."""
            for name, says in (('named.c', '#include "named.h"\n' + text), ('named.h', header)):
                _wrote(os.path.join(top, name), says, at)
            return build.library_path([os.path.join(top, 'named.c')], [top], 'ccode_named')
        first = named('int one;\n')
        same = [named('/* why */\nint one;   // here\n'), named('int one;\n', '/* a header told */\n#define K 1\n')]
        others = [named('int two;\n'), named('int one;\n', '#define K 2\n')]
        try:
            os.environ[GCOV_VAR] = '1'
            counted = [named('int one;\n'), named('\nint one;\n')]
        finally:
            os.environ.pop(GCOV_VAR, None)
            if was is not None:
                os.environ[GCOV_VAR] = was
    report.check('a comment put right finds the library laid, in its source or a header; other code does not',
                 same == [first, first] and first not in others and len(set(others)) == 2, (first, same, others))
    report.check('one built to count its lines is another by a line', len(set(counted)) == 2, counted)


def test_a_part_s_c_tells_no_line(report):
    """`emit._stood`: a traced statement's note names its Python file from the host folder on, no line, no tree's place - told
    by its path and its line, 944 parts of the robot's C were 2925 texts in one desk's thirteen trees, each compiled."""
    from tools.cores import emit
    stood = {emit._stood(place) for place in ('/home/runner/work/tree/host/machine/libm.py:40',      # pyright: ignore[reportPrivateUsage]
                                              'D:\\a\\tree\\host\\machine\\libm.py:41', 'C:\\trees\\other\\host\\machine\\libm.py:7')}
    report.check('one note for a file in every tree, at every line', stood == {'machine/libm.py'}, stood)


def test_every_host_core_is_built_with_no_warning(report):
    """Each host core setup lays (`environment.CORES`), built now or found built: none its compiler warned of. Setup takes no
    other, and no gate asked: a sum of the boards' library, its loop laid flat, was warned of 44 times, every suite green
    and setup red on all seven systems a day long."""
    from tools.cores import build
    from tools.dev import environment
    if build.find_cc() is None:
        print('  SKIP  no host C compiler; setup installs one')
        return
    for core in environment.CORES:
        importlib.import_module('tools.cores.' + core).ensure()
    warned = {name: (len(said), said[0]) for name, said in build.WARNED.items() if said}
    report.check('the host cores built, %d libraries, none with a warning' % len(build.WARNED),
                 'native_board' in build.WARNED and not warned, warned)


def test_a_library_is_told_by_what_it_reads(report):
    """`ccode.included`: the headers a source includes, one through another, beside it or in a folder, and no other: a part that
    reads four of a folder's headers is the same library after a change of a fifth. Where a macro names one, every header of
    the folders."""
    from tools.cores import build
    folder, at = os.path.join(build.REPO, 'build'), time.time() + AHEAD_S
    os.makedirs(folder, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=folder) as top:
        inc = os.path.join(top, 'inc')
        os.makedirs(inc)

        def wrote(name, says):
            """A file of the check's tree."""
            _wrote(os.path.join(top, name), says, at)

        def named(*asks):
            """The library's path of a source that asks so."""
            wrote('reads.c', ''.join('#include %s\n' % ask for ask in asks) + 'int reads;\n')
            return build.library_path([os.path.join(top, 'reads.c')], [inc], 'ccode_reads')
        for name, says in (('beside.h', '#include <deep.h>\n'), ('inc/deep.h', '#define D 1\n'), ('inc/other.h', '#define O 1\n'),
                           ('inc/by.h', '#define BY "deep.h"\n')):
            wrote(name, says)
        read, blind = ('"beside.h"', '<math.h>'), ('"by.h"', 'BY')
        first, told = named(*read), named(*blind)
        wrote('inc/other.h', '#define O 2\n')
        unread, blindly = named(*read), named(*blind)
        wrote('inc/deep.h', '#define D 2\n')
        deep = named(*read)
    report.check('a header it does not read builds nothing, one read through another does', unread == first and deep != first,
                 (first, unread, deep))
    report.check('one named by a macro: any header of the folders does', blindly != told, (told, blindly))


def test_a_dead_stop_leaves_no_empty_build(report):
    """`kept_libs.lay`: what is laid is on the disk before it has its name, for a machine that stops dead keeps a name and a
    length and loses what was not written yet; and a traced program's C (`held.built`) that such a stop left full of zeros is
    written anew: taken for laid, it built a library of nothing, that failed to load at every start."""
    from unittest import mock
    from setup_warm_kit import own_folder
    from tools.cores import build, held
    if build.find_cc() is None:
        print('  SKIP  no host C compiler; setup installs one')
        return
    text, flushed, early = 'void laid_whole(void);\nvoid laid_whole(void)\n{\n}\n', [], []

    def synced(fd, real=os.fsync):
        """The disk's own flush, the file it was asked for kept."""
        flushed.append(os.fstat(fd).st_ino)
        real(fd)

    def moved(made, at, real=os.replace):
        """The move, noted where the file was not flushed first."""
        early.extend([os.path.basename(at)] * (os.stat(made).st_ino not in flushed))
        real(made, at)
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as top, own_folder(top):
        _texts, (path,), sources, name, extra = held._made_of(text, 'laid_whole', False)       # pyright: ignore[reportPrivateUsage]
        os.makedirs(os.path.dirname(path))
        with open(path, 'wb') as f:
            f.write(bytes(len(text)))
        build.cached(sources, held.INCLUDES, name, extra)      # the start after the stop: a library of nothing, without a word
        found = held.cached_path(text, 'laid_whole', False)
        with mock.patch('os.fsync', synced), mock.patch('os.replace', moved):
            lib = held.built(text, 'laid_whole', False)
        with open(path, encoding='utf-8', newline='') as f:
            stands = f.read()
        told = os.path.exists(lib)
    report.check('a source of zeros is written anew and its library built of it, the one built of the zeros not taken',
                 stands == text and told and found is None, (stands[:40], found))
    report.check('a source, a library and what its build warned are on the disk before they are named', not early
                 and len(flushed) >= 3, (early, len(flushed)))
