"""Pyright strict's rows: the table is its tool's, wrong-program errors held, a row only falls."""


def _check_the_table_is_its_tools(report, typed):
    """The table on disk is what its tool lays of it, line for line - however few its rows: the ratchet ends at none."""
    version, table = typed.laid()
    with open(typed.PATH, encoding='utf-8') as f:
        held = f.read()
    report.check('typed_rows.py is what typed.text lays of it', version is not None and typed.text(version, table)
                 == held, '%s, %d rows' % (version, len(table)))


def _check_the_rules_held(report, typed):
    """A wrong program's rules and the dead's are held; strict mode's unknown-type family and the machine's own
    imports are not; a test is no file of the tree's own Python."""
    held = {'reportArgumentType', 'reportCallIssue', 'reportAttributeAccessIssue', 'reportOptionalMemberAccess',
            'reportPossiblyUnbound', 'reportUnusedImport', 'reportPrivateUsage'}
    loose = {'reportUnknownMemberType', 'reportUnknownArgumentType', 'reportMissingParameterType',
             'reportMissingImports', 'reportMissingTypeStubs'}
    report.check("a wrong program's rules held, the unknown family and the machine's imports not; tests apart",
                 held <= typed.HELD and not loose & typed.HELD and typed.own('host/machine/law/composer.py')
                 and not typed.own('host/tests/test_depends.py'), sorted(held - typed.HELD) + sorted(loose & typed.HELD))


def _check_a_row_only_falls(report, typed):
    """A table laid again may raise no row; another reader's is its own; a staged change of no own Python reads
    nothing."""
    before = typed.text(('p', 'y'), {'host/a.py': {'reportCallIssue': 2}})
    up = typed.text(('p', 'y'), {'host/a.py': {'reportCallIssue': 3}})
    other = typed.text(('q', 'y'), {'host/a.py': {'reportCallIssue': 9}})
    raised = typed.raised(before, up)
    faults, laid = typed.staged(['M\thost/tools/dev/typed.py', 'M\t' + typed.REL], up, before)
    report.check('a row raised by laying the table stops the commit with nothing read; another reader is not held',
                 raised == ['host/a.py: reportCallIssue 3 above its row 2'] and not typed.raised(before, other)
                 and faults == raised and laid is None, (raised, faults, laid))


def _check_a_file_reads_as_its_row(report, typed):
    """Where this desk's pyright laid the table, a file read now holds its row exactly: what the hook lowers."""
    path = 'host/tools/dev/power10.py'
    version, table = typed.laid()
    read = typed.findings([path])
    if read is None or read.version != version:
        report.check('a file reads as its row', True, 'another reader here (%s): the table is not held' % (
            read and read.version))
        return
    now = {r: n for (p, r), n in typed.counted(read.lines).items() if p == path}
    report.check('%s reads as its row' % path, now == table.get(path, {}), (now, table.get(path)))


def test_typed_rows(report):
    """Pyright strict's rows: the table is its tool's, a wrong program's errors held, a row only ever falls."""
    from tools.dev import typed
    _check_the_table_is_its_tools(report, typed)
    _check_the_rules_held(report, typed)
    _check_a_row_only_falls(report, typed)
    _check_a_file_reads_as_its_row(report, typed)
