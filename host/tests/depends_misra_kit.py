"""MISRA C's rows: the table is its tool's, each build read as it compiles, a row only falls."""
import os
import subprocess


def _check_the_table_is_its_tools(report, misra):
    """The table on disk is what its tool lays of it, line for line, under the reader that laid it."""
    version, table = misra.laid()
    with open(misra.PATH, encoding='utf-8') as f:
        held = f.read()
    report.check('misra_rows.py is what misra.text lays of it', version is not None and misra.text(version, table)
                 == held and len(table) > 100, '%s, %d rows' % (version, len(table)))


def _check_lines_are_read(report, misra):
    """The addon's lines and cppcheck's are read for their file, line and rule, a drive's colon in a path too;
    a rule deviated where it is, held where its lines are."""
    from tools.dev import misra_read, misra_register as register
    addon = '[wbc/src/wbc_qp.c:207] (style) misra violation (use --rule-texts=<file>) (Undefined) [misra-c2012-12.1]'
    told = 'C:\\x\\drivers\\CMSIS\\Include\\cmsis_gcc.h:151:comparePointers'
    m, t = misra_read.FOUND.match(addon), misra_read.TOLD.match(told)
    report.check('a finding is read for its file, line and rule', m is not None and m.groups() == (
        'wbc/src/wbc_qp.c', '207', '12.1') and t is not None and t.group(2) == '151' and t.group(3)
        == 'comparePointers', (m and m.groups(), t and t.groups()))
    texts = {'a.c': ['', '_Alignas(64) double x[8];', 'int y;', 'float accel = 1.0f;', 'long z = 1ul;']}
    report.check('restrict deviated everywhere, the heap in a harness alone; 17.3 held on every line, 1.4 on '
                 "_Alignas's", register.deviated('wbc/src/wbc_qp.c', '8.14') and register.deviated('wbc/test/h.c', '21.3')
                 and not register.deviated('wbc/src/wbc_blas.c', '21.3') and register.held(('a.c', 2, '17.3'), texts, '.')
                 and register.held(('a.c', 1, '1.4'), texts, '.') and not register.held(('a.c', 2, '1.4'), texts, '.'))
    report.check("7.3 counted on a literal's lowercase l, never on a name of hex letters (accel)",
                 register.held(('a.c', 3, '7.3'), texts, '.') and not register.held(('a.c', 4, '7.3'), texts, '.'))
    marked = {'b.c': ['', '  Py_XDECREF(x);', '  ok = (a > 0) & (b < 1);', '  q = (r > 0) && s;',
                      '  const bool more = (half != 0U) == skew_up;',
                      '  void (*const *run_to)(uint64_t us);',
                      '  /* misra-deviation(15.5): the exit keeps the loops vectorised */', '  return z;'],
              'c.c': ['', '#define CS_PORT GPIOE', 'static int obj;', 'int *p = &obj;',
                      'void f(void) { HAL_GPIO_WritePin(CS_PORT, 1U, 0); }',
                      '/* misra-deviation(11.4): fixed buffer address */',
                      'void g(void) { CS_PORT->MODER = (uint32_t)p; }']}
    report.check("a CPython macro's expansion and a Boolean &/== of comparisons held; a marked line's rule deviated, "
                 'counted apart', register.held(('b.c', 1, '11.3'), marked, '.') and register.held(('b.c', 2, '10.4'),
                 marked, '.') and not register.held(('b.c', 3, '10.4'), marked, '.')
                 and register.held(('b.c', 4, '10.4'), marked, '.')
                 and register.held(('b.c', 5, '8.2'), marked, '.')
                 and register.held(('c.c', 2, '8.9'), marked, '.')
                 and register.held(('c.c', 4, '11.4'), marked, '.')
                 and not register.held(('c.c', 6, '11.4'), marked, '.')
                 and register.marked(('b.c', 7, '15.5'), marked, '.') == ('b.c', 7, 'dev:15.5')
                 and register.marked(('b.c', 7, '12.1'), marked, '.') == ('b.c', 7, '12.1')
                 and register.deviated('b.c', 'dev:15.5') and register.deviated('host/tools/cores/quick.c', '11.3')
                 and not register.deviated('wbc/src/wbc_qp.c', '11.3'))


def _check_a_function_holds_a_page(report):
    """A function's lines past Power of 10's page are counted from its braces; a brace in a comment or a table at
    file scope is none."""
    from tools.dev import power10
    text = ('int f(int a)\n{\n' + '  a++;\n' * 70 + '  return a;\n}\n'
            'static const int t[] = {1, 2};\nvoid g(void) { /* { */ }\n')
    report.check("a function's lines past the page are its row's, a table's and a comment's braces none",
                 power10.pages(text) == {('f', 2): 13}, power10.pages(text))
    knot = ('int h(int a)\n{\n#if X\n#endif\n' + '  if ((a > 1) && (a < 9)) { a++; }\n' * 11
            + '  return (a > 0) ? a : 0; /* if ? */\n}\nint k(int a) { return (a > 0) ? a : 0; }\n'
            'int d(int a)\n{\n  switch (a)\n  {\n' + ''.join('    case %d: a = 0; break;\n' % i for i in range(30))
            + '    default: break;\n  }\n  return a;\n}\n')
    report.check("a function's paths past 20 are its row's: a branch, an operand and a conditional one each, a "
                 "switch one whatever its cases, a directive's and a comment's none",
                 power10.knots(knot) == {('h', 2): 4}, power10.knots(knot))


def _check_the_stack_bound_adds_up(report):
    """An image's stack bound is `main`'s deepest chain and each handler's beside it on the processor's entry frame;
    a call through a pointer goes where REACHES says, one of our own it tells nothing of, a cycle and a bound past its row
    are faults, the vendor's and a callee with no frame counted."""
    from tools.dev import stacked

    def node(name, size):
        return 'node: { title: "%s" label: "%s\\nfile.c:1:1\\n%d bytes (static)" }\n' % (name, name, size)

    def edge(a, b):
        return 'edge: { sourcename: "%s" targetname: "%s" label: "file.c:2:2" }\n' % (a, b)
    text = (node('main', 100) + node('a.c:deep', 40) + node('HAL_leaf', 8) + node('Tick_Handler', 24) + node('spare', 900)
            + edge('main', 'a.c:deep') + edge('a.c:deep', 'HAL_leaf') + edge('main', 'memset')
            + edge('Tick_Handler', 'HAL_leaf') + edge('HAL_leaf', stacked.INDIRECT))
    row = stacked.bound(stacked.graphed([text]), frozenset({'Tick_Handler', 'Reset_Handler'}))
    looped = stacked.bound(stacked.graphed([node('main', 8) + node('x', 8) + edge('main', 'x') + edge('x', 'main')]),
                           frozenset())
    grown = stacked.past({'app': dict(row, room=4096, refused=0, bound=row['bound'] + 4)},
                         {'app': dict(row, room=4096, refused=0)})
    other = stacked.past({'app': dict(row, room=4096, refused=0, bound=row['bound'] + 4, compiler='9')},
                         {'app': dict(row, room=4096, refused=0, compiler='8')})
    tight = stacked.past({'app': dict(row, room=64, refused=0)}, {})
    report.check("a bound is main's chain and each handler's on its entry frame, an unused function's none; a "
                 'pointer call and a frameless callee counted, a cycle, a grown bound and a short stack faults',
                 row['bound'] == 148 + 32 + stacked.ENTRY and row['main_chain'] == ['main', 'deep', 'HAL_leaf']
                 and row['through_pointers'] == 1 and row['unmeasured_callees'] == 1 and looped['cycles']
                 and len(grown) == 1 and not other and len(tight) == 1 and stacked.laid() == stacked.laid()
                 and all(r['bound'] <= r['room'] for r in stacked.laid().values()),
                 (row, looped['cycles'], grown, tight))
    sent = stacked.bound(stacked.graphed([
        node('main', 10) + node('a.c:cmd_dispatch', 20) + node('b.c:h_one', 300) + node('b.c:h_two.constprop.0', 310)
        + node('mine', 4) + edge('main', 'a.c:cmd_dispatch') + edge('a.c:cmd_dispatch', stacked.INDIRECT)
        + edge('main', 'mine') + edge('mine', stacked.INDIRECT)]), frozenset())
    report.check("a pointer's call goes to the deepest of its table, a clone by its function's name; one REACHES tells "
                 'nothing of is a fault', sent['main_chain'] == ['main', 'cmd_dispatch', 'h_two'] and sent['bound'] == 340
                 and sent['untold_pointers'] == ['mine'] and len(stacked.past({'app': dict(sent, room=999, refused=0)}, {})) == 1,
                 sent)


def _check_a_condition_is_shown_to_decide(report):
    """A decision's conditions are read off the coverage build (`build.CONDITIONS`): three runs of a decision of
    three conditions show five of its six outcomes to decide, the sixth told by its line, condition and outcome."""
    import sys
    import tempfile
    from tools.cores import build
    from tools.dev import cover
    cc = build.find_cc()
    if cc is None or not build.conditioned(cc):
        report.skip("a decision's conditions read off the coverage build", 'no compiler here counts conditions')
        return
    with tempfile.TemporaryDirectory(prefix='conditions_') as top:
        with open(os.path.join(top, 't.c'), 'w', encoding='utf-8') as f:
            f.write('int f(int a, int b, int c) { if ((a > 0) && ((b > 0) || (c > 0))) { return 1; } return 0; }\n'
                    'int run(void) { return f(1, 1, 0) + f(0, 1, 0) + f(1, 0, 0) - 1; }\n')
        lib = os.path.join(top, 't' + ('.dll' if os.name == 'nt' else '.so'))
        flags = ([] if os.name == 'nt' else ['-fPIC']) + ['-shared']
        subprocess.run([cc] + flags + build.GCOV + [build.CONDITIONS, 't.c', '-o', lib], cwd=top, check=True,
                       capture_output=True)
        subprocess.run([sys.executable, '-c', 'import ctypes, sys; sys.exit(ctypes.CDLL(sys.argv[1]).run())', lib],
                       cwd=top, check=True)
        notes = next(n for n in os.listdir(top) if n.endswith('.gcda'))
        seen = {}
        cover.gcov_json(cover.gcov_tool(cc), notes, top, seen)
    import ntpath
    import posixpath
    from tools.dev import within
    names = [within.named(*told) for told in ((r'C:\Temp\t.c', r'D:\a\tree', ntpath), (r'D:\a\tree\wbc\x.c', r'D:\a\tree', ntpath),
                                              (r'D:\a\tree2\x.c', r'D:\a\tree', ntpath), ('/tmp/t.c', '/a/tree', posixpath),
                                              ('/a/tree/wbc/x.c', '/a/tree', posixpath))]
    report.check("a file is named from the repository where it lies in it, whole elsewhere - on another drive too, "
                 "where a runner's TEMP is", names == ['C:/Temp/t.c', 'wbc/x.c', 'D:/a/tree2/x.c', '/tmp/t.c', 'wbc/x.c'], names)
    shown = [v for rows in seen.values() for v in rows.values()]
    missed = sorted(k for rows in seen.values() for k, v in rows.items() if not v)
    report.check("a decision's six outcomes read, five shown to decide, the third condition's true not",
                 len(shown) == 6 and sum(shown) == 5 and missed == [(1, 0, 2, True)], (len(shown), missed))


def _check_a_row_only_falls(report, misra):
    """A table laid again may raise no row its reader laid lower; another reader's table is its own; a staged
    change touching no own C reads nothing."""
    before = misra.text(('r', 'b'), {'x.c': {'12.1': 2, '8.14': 1}})
    up = misra.text(('r', 'b'), {'x.c': {'12.1': 3, '8.14': 9}})
    other = misra.text(('s', 'b'), {'x.c': {'12.1': 3}})
    raised = misra.raised(before, up)
    report.check('a row raised by laying the table is named; a deviated rule and another reader are not',
                 raised == ['x.c: 12.1 3 above its row 2'] and not misra.raised(before, other), raised)
    faults, laid = misra.staged(['M\thost/tools/dev/misra.py', 'M\t' + misra.REL], up, before)
    report.check('a staged table above HEAD stops the commit, with no C read', faults == raised and laid is None,
                 (faults, laid))


def _check_the_builds_are_the_trees(report):
    """The firmware's two builds are their CMakeLists', the host's its modules', and the cores' folders come
    before the board's same-named headers."""
    from tools import REPO
    from tools.dev import leak_audit, misra_builds
    app, boot = misra_builds.firmware()
    tracked = set(subprocess.run(['git', 'ls-files', '*.c'], cwd=REPO, capture_output=True, text=True,
                                 check=True).stdout.split())
    report.check("the application's and the boot loader's sources are tracked own C, each its folders and "
                 'defines', app.sources <= tracked and boot.sources <= tracked and len(app.sources) > 50
                 and 'BOOT_BOARD=1' in boot.defines and 'STM32H753xx' in app.defines and app.includes[0]
                 == 'modbus/inc' and 'drivers/CMSIS/Include' in app.includes,
                 (len(app.sources), boot.defines, app.includes[:2]))
    names = [b.name for b in misra_builds.builds()]
    want = ['%s@%s' % (h, f[0]) for f in misra_builds.FOREIGN for h in ('native', 'fake', 'cores', 'se3-single')]
    report.check("every host build read on CI's platforms too, their macros laid (misra_predefined.py)",
                 set(want) <= set(names) and 'cores@avx' in names, sorted(set(want) - set(names))[:4])
    order = list(leak_audit.C_INCLUDES)
    late = [d for d in order if d.endswith('/inc') and d.split('/')[0] in ('ctrl', 'drive', 'thermal', 'daq')
            and order.index(d) > order.index('comms/inc/board')]
    report.check("every core's folder before the board's same-named headers (drive.h read as the core's)",
                 not late, late)


def _check_a_source_reads_as_its_row(report, misra):
    """Where this desk's reader laid the table, a source read now holds its row exactly: what the hook lowers."""
    source = 'filter/src/filter.c'
    version, table = misra.laid()
    read = misra.findings([source], jobs=2)
    if read is None or read.version != version:
        report.skip('a source reads as its row', 'another reader here (%s): the table is not held' % (
            read and read.version[:1]))
        return
    now = {r: n for (p, r), n in misra.counted(read.lines).items() if p == source}
    report.check('%s reads whole, its findings its row' % source, not read.unread and now == table.get(source, {}),
                 (read.unread[:2], now, table.get(source)))


def test_misra_rows(report):
    """MISRA C's rows: the table is its tool's, the tree read as built, a row only ever falls."""
    from tools.dev import misra
    _check_the_table_is_its_tools(report, misra)
    _check_lines_are_read(report, misra)
    _check_a_row_only_falls(report, misra)
    _check_a_function_holds_a_page(report)
    _check_the_stack_bound_adds_up(report)
    _check_a_condition_is_shown_to_decide(report)
    _check_the_builds_are_the_trees(report)
    _check_a_source_reads_as_its_row(report, misra)
