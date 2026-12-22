"""A file outside the tree is named whole by each tool naming files: one on another drive too."""
import ntpath
import posixpath

#: A runner's two drives, drawn: the checkout on D:, TEMP and the packages on C:; Linux's twins beside them.
TREE, TEMP = r'D:\a\tree', r'C:\Temp\work'
ROOT, TMP = '/a/tree', '/tmp/work'


def _check_the_helper_tells_no_case_apart(report):
    """Windows' names are one whatever their case: a drive's letter small, as pyright prints it, is the same drive."""
    from tools.dev import within
    names = [within.named(r'd:\a\tree\wbc\x.c', TREE, ntpath), within.named(r'D:\A\Tree\wbc\x.c', TREE, ntpath),
             within.named('/A/tree/wbc/x.c', ROOT, posixpath)]
    report.check("a file in the tree is named from it under Windows whatever the case of its path, never under Linux",
                 names == ['wbc/x.c', 'wbc/x.c', '/A/tree/wbc/x.c'], names)


def _check_misra_names_a_packages_header_whole(report):
    """cppcheck's path of a header found through a package's own folder is on another drive than the build laid in
    TEMP: named whole, a name no own source has; the build's own files from it, a relative one as it is."""
    from tools.dev import misra_builds as builds
    names = [builds.rel(*told) for told in (
        (r'D:\py\include\Python.h', TEMP, ntpath), (TEMP + r'\wbc\src\wbc_qp.c', TEMP, ntpath),
        (r'wbc\inc\..\src\wbc_qp.c', TEMP, ntpath), ('/usr/include/python3/Python.h', TMP, posixpath),
        (TMP + '/wbc/src/wbc_qp.c', TMP, posixpath))]
    mine = {'wbc/src/wbc_qp.c'}
    report.check("misra names a package's header whole - on another drive than TEMP too -, the build's own from it",
                 names == ['D:/py/include/Python.h', 'wbc/src/wbc_qp.c', 'wbc/src/wbc_qp.c',
                           '/usr/include/python3/Python.h', 'wbc/src/wbc_qp.c']
                 and [n in mine for n in names] == [False, True, True, False, True], names)


def _check_lint_names_a_file_outside_whole(report):
    """pyright's line of a file in TEMP that is no notebook's twin, and an edit outside the tree, are named whole; a
    twin's line is its notebook's cell, a file's of the tree its name from there."""
    from tools.dev import lint
    cells = {ntpath.normcase(TEMP + r'\study_cells.py'): (TREE + r'\docs\study.ipynb', [(1, 1), (9, 2)])}
    where = [lint._where(TEMP + r'\other.py', 3, cells, TREE, ntpath),
             lint._where(TEMP.lower() + r'\study_cells.py', 11, cells, TREE, ntpath),
             lint._where(r'd:\a\tree\host\x.py', 5, cells, TREE, ntpath),
             lint._where(TMP + '/other.py', 3, {}, ROOT, posixpath)]
    report.check("lint names pyright's line whole where the file is outside the tree, a twin's by its notebook's cell",
                 where == ['C:/Temp/work/other.py:3', 'docs/study.ipynb: code cell 2, line 3', 'host/x.py:5',
                           '/tmp/work/other.py:3'], where)
    said = [lint._blocked(*told)['reason'] for told in (
        (TEMP + r'\note.md', ['f'], TREE, ntpath), (TREE + r'\docs\note.md', ['f'], TREE, ntpath),
        (TMP + '/note.md', ['f'], ROOT, posixpath))]
    report.check("lint's hook names an edited file outside the tree whole, one in it from there",
                 said == ['lint, C:/Temp/work/note.md:\nf', 'lint, docs/note.md:\nf', 'lint, /tmp/work/note.md:\nf'],
                 said)


def _check_a_command_lines_files_are_named(report):
    """named.py's and once.py's arguments: a file outside the tree whole - read all the same, under no rule a
    path of the tree's selects -, one in it from there; once.py asks as named.py does."""
    from tools.dev import named, once
    got = named.asked([r'C:\Temp\work\a.py', TREE + r'\host\tools\b.py'], TREE, ntpath) + named.asked(
        [TMP + '/a.py', ROOT + '/host/tools/b.py'], ROOT, posixpath)
    report.check("a command line's file outside the tree is named whole, one in it from there; once.py's as named.py's",
                 got == ['C:/Temp/work/a.py', 'host/tools/b.py', '/tmp/work/a.py', 'host/tools/b.py']
                 and once.asked is named.asked and not got[0].startswith(once.UNDER), got)


def _check_memray_carries_the_trees_scripts_alone(report):
    """The container is laid from the tree: a script of the tree's is run where it lies there, one outside it - on
    another drive, or beside the tree - is none the container holds."""
    from tools.dev import leak_audit
    got = [leak_audit._carried(*told) for told in (
        (TEMP + r'\probe.py', TREE, ntpath), (TREE + r'\host\tools\sim\leaks.py', TREE, ntpath),
        (r'D:\a\probe.py', TREE, ntpath), (TMP + '/probe.py', ROOT, posixpath),
        (ROOT + '/host/tools/sim/leaks.py', ROOT, posixpath))]
    report.check("memray's container runs a script of the tree's where it lies there, none from outside it",
                 got == [None, 'host/tools/sim/leaks.py', None, None, 'host/tools/sim/leaks.py'], got)


def _check_pyrights_file_is_the_trees_or_none(report):
    """pyright's diagnostic names its file with the drive's letter small: the tree's own from the tree laid in TEMP;
    one outside it, or none at all, is no own file - whatever its name ends on."""
    from tools.dev import typed
    got = [typed._file(*told) for told in (
        ({'file': r'c:\Temp\work\host\tools\dev\a.py'}, TEMP, ntpath), ({'file': r'D:\py\Lib\host\a.py'}, TEMP, ntpath),
        ({}, TEMP, ntpath), ({'file': ''}, TEMP, ntpath), ({'file': TMP + '/host/tools/dev/a.py'}, TMP, posixpath),
        ({'file': '/usr/lib/python3/host/a.py'}, TMP, posixpath), ({}, TMP, posixpath))]
    report.check("pyright's file is named from the tree laid, the drive's letter small or not; none outside it, none unnamed",
                 got == ['host/tools/dev/a.py', None, None, None, 'host/tools/dev/a.py', None, None]
                 and typed.own(got[0]), got)


def _check_a_build_laid_elsewhere_names_no_firmware(report):
    """A compile database's entry is a firmware file's by its name from the tree: one configured through another
    drive is whole, and no firmware file's name."""
    from tools.dev import cover
    here, there = {'file': 'D:/a/tree/drive/src/drive.c'}, {'file': 'E:/a/tree/drive/src/drive.c'}
    got = cover._compiled([here, there], TREE, ntpath)
    twin = cover._compiled([{'file': ROOT + '/drive/src/drive.c'}, {'file': '/b/tree/drive/src/drive.c'}], ROOT,
                           posixpath)
    report.check("a compile database's entry is named from the tree, whole where it was laid through another drive",
                 got == {'drive/src/drive.c': here, 'E:/a/tree/drive/src/drive.c': there}
                 and sorted(twin) == ['/b/tree/drive/src/drive.c', 'drive/src/drive.c'], (sorted(got), sorted(twin)))


def test_a_file_outside_the_tree_is_named_whole(report):
    """Each tool naming files from a folder names one outside it whole: across a Windows machine's drives too."""
    _check_the_helper_tells_no_case_apart(report)
    _check_misra_names_a_packages_header_whole(report)
    _check_lint_names_a_file_outside_whole(report)
    _check_a_command_lines_files_are_named(report)
    _check_memray_carries_the_trees_scripts_alone(report)
    _check_pyrights_file_is_the_trees_or_none(report)
    _check_a_build_laid_elsewhere_names_no_firmware(report)
