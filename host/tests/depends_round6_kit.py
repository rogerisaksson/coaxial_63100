"""Round-6 regression tests: the glue's C refuses what its tables do not hold; incoming code is judged."""
import collections
import os

import numpy as np


def _check_a_walks_rows(report, q):
    """A walk's rows are held to their keys, table and places once, where it is laid (quick.c `context`): the walk
    read them unchecked, a row past them an index past a block."""
    from tools.cores import quick
    words, scalars, own = np.zeros(1, np.uint64), np.zeros(1), np.zeros(1, np.uint64)

    def laid(at, value):
        rows = np.zeros((1, quick.WIDTH), np.int64)
        rows[0, at] = value
        try:
            q.context(rows.ctypes.data, 1, (), words.ctypes.data, scalars.ctypes.data, own.ctypes.data, 1, 1, 1)
        except ValueError:
            return False
        return True
    # a row's argument, first key, depth, slot, place, scalar and dimensions, in quick.h's order
    refused = [laid(0, -1), laid(1, -1), laid(2, 1), laid(3, 1), laid(4, 1), laid(4, -1), laid(6, 9)]
    report.check("a walk's row past its keys, its table, its places or MAXD is refused where it is laid",
                 laid(0, 0) and not any(refused), 'a whole row laid, %d of 7 past theirs refused' % refused.count(False))


def _check_answers_carry_no_exception(report, q):
    """A miss is its answer alone (quick_part.c `unpack_overlay`, quick_tty_runs.c `runs`): -1 or None came back with an
    exception still set - a SystemError at the caller -, and a row's offsets were read past the run arrays."""
    ints = [np.zeros(2, np.int32), np.zeros(2, np.int32), np.zeros(2, np.uint32), np.zeros(2, np.int64)]
    try:
        overlay = q.unpack_overlay({('row', 0): ('ab', 1)}, *ints)
    except SystemError as error:
        overlay = repr(error)
    segment = collections.namedtuple('segment', 'text style control')
    try:
        fallen = q.tty_runs(['abcdef', 'ghi'], [0, 7, 3], [0, 0, 0], [1, 1, 1], [-1, -1, -1], segment, {}, str)
        no_int = q.tty_runs(['abc'], [0, 'x'], [0], [1], [-1], segment, {}, str)
    except (SystemError, TypeError) as error:
        fallen = no_int = repr(error)
    report.check('an overlay no row and column, offsets that fall or are no ints: the miss alone, no exception',
                 overlay == -1 and fallen is None and no_int is None, (overlay, fallen, no_int))


def _check_told_writes_no_read_only(report, q):
    """`told` copies into its outputs where each may be written (quick_loop.c): a read-only one was written through."""
    g = {'qacc': np.ones(2), 'tau': np.ones(3), 'over': np.ones(3, np.bool_)}
    kept, drive = np.zeros(3, np.bool_), np.ones(3)
    kept.flags.writeable = False
    took = q.told(g, np.zeros(2), np.zeros(3), np.zeros(3), kept, drive)
    over = np.zeros(3, np.bool_)
    whole = q.told(g, np.zeros(2), np.zeros(3), np.zeros(3), over, drive)
    report.check('told into a read-only array is its miss, nothing written; into a writeable one its copy',
                 took is False and not kept.any() and whole is True and over.all(), (took, kept.tolist(), whole))


def _check_incoming_code_is_judged(report):
    """What a pull or a rebase brought in is held to the pre-commit's rules (tools.dev.incoming, post-merge's):
    code written elsewhere passed no pre-commit here."""
    from tools.dev import incoming
    rules = [h['rule'] for h in incoming.judged([
        ('host/machine/law/latent.py', 'def step(go, x):\n    go.acquire()\n    return 1 if x else 2\n')])]
    report.check("code brought in is held to both of the pre-commit's rule sets, a checkout to none",
                 rules == ['PY_MANUAL_LOCK_ACQUIRE', 'HOT_BRANCH'] and incoming.main(['checkout']) == 0
                 and incoming.changed('HEAD', 'HEAD') == [] and incoming.changed('no-such-commit', 'HEAD') == [], rules)


def _check_what_two_sides_made_is_judged(report):
    """Two sides each within the token budget made one past it, no conflict told, and CI's every job was the first
    to say so: what is pushed is held to the budget and the briefs too (`tools.dev.commit_rules.SAID`)."""
    import contextlib
    import io
    from tools.dev import commit_rules, token_budget
    text, told = '"""A file of a line."""\n', io.StringIO()
    with contextlib.redirect_stdout(told):
        got = [commit_rules.texts([('host/tools/dev/x.py', size, said)], commit_rules.SAID)
               for size, said in ((1.0, text), (token_budget.BUDGET + 1.0, text), (1.0, '"""%s."""\n' % ('so ' * 60)))]
    report.check('a file past the budget and a brief past its line are told of what a push brings',
                 got == [0, 1, 1] and [token_budget.read(p, text) for p in (
                     'docs/a.md', 'host/a.py', 'drivers/a.c', 'host/a.bin')] == [True, True, False, False],
                 (got, told.getvalue()[-200:]))


#: A page that reads a name through the module that imported it, one that shadows the module's, one that sets its own.
NAMES = {'host/machine/body/shape.py': 'ROBOT = 1\n',
         'host/machine/process/told.py': 'from ..body import shape\ndef lay():\n    return shape.ROBOT\n',
         'host/terminal/views/page.py': 'from machine.process import told\ndef rows():\n    return told.shape.ROBOT, told.lay()\n'
                                        'def apart(told):\n    return told.anything\n',
         'host/tests/test_page.py': 'from machine.process import told\ntold.lay = told.mine = None\nprint(told.mine)\n'}


def _check_a_name_gone_is_told_where_it_is_read(report):
    """A function moved took its import along, and a page that read the name through the module it left broke on CI
    alone (`tools.dev.module_names`): told at the commit that takes it away, in the file that did not change."""
    from tools.dev import module_names

    def gone(texts):
        return module_names.gone({path: module_names.read(path, text) for path, text in texts.items()})
    had, now = gone(NAMES), gone(dict(NAMES, **{'host/machine/process/told.py': 'def lay():\n    return 1\n'}))
    child = gone(dict(NAMES, **{'host/tools/sim/run.py': "CHILD = '''\\nfrom machine.process.told import _lay\\n_lay()\\n'''\n"}))
    report.check('a name taken out of a module is told in each file that reads it there, a shadow and one set never',
                 had == [] and [(h['path'], h['line'], h['detail'].split()[0]) for h in module_names.grown(now, [had])]
                 == [('host/terminal/views/page.py', 3, 'machine.process.told.shape')] and module_names.grown(now, [now]) == []
                 and child == [('host/tools/sim/run.py', 2, 'machine.process.told._lay')], (had, now, child))


#: What a page's `main` holds: what it draws each frame, what a keeper lays once a key, and a tuned pair in a sum.
PAGE = """import numpy as np
from tools.cores import raster
def main(g):
    def draw():
        return np.sin(g)
    g["draw"] = draw
    return raster.kept("lut", (g,), lambda: np.repeat(g, 3))
def bent(x, dry):
    return ((2.5 * x + 3.5) * x + 4.5) * x + (7.5 if dry else 9.5)
"""


def _check_a_pages_own_functions_are_read(report):
    """A page's `draw`, written at the top of its `main`, was read as `main` itself, which runs once, and no numpy in it
    was told; a number a condition chooses was taken for a polynomial's."""
    import ast

    from tools.dev import hot_numpy, known_numbers
    path = 'host/terminal/views/page.py'
    hot = hot_numpy.judged({path: hot_numpy.read(path, PAGE)})
    bent = next(n for n in ast.parse(PAGE).body if isinstance(n, ast.FunctionDef) and n.name == 'bent')
    known = known_numbers.of_python(bent, PAGE.split('\n'))
    told = [n.value for n in ast.walk(bent) if isinstance(n, ast.Constant) and id(n) not in known]
    report.check("a page's inner function is read as its own, what a keeper is handed as laid once, a number a condition "
                 'chooses as tuned', {n: [what for _l, what in uses] for n, (_p, uses, _t) in hot.items()}
                 == {'terminal.views.page.main.<draw>': ['np.sin']} and {7.5, 9.5} <= set(told), (hot, told))


def _check_rules_read_a_copy_with_no_repository(report):
    """The rules' file lists walk a copy of the tree git tracks none of (`hot_static.listed`): in the sanitizers'
    runner, a copy, the hot loop's check read no text and failed as if the tree broke its rules."""
    import tempfile
    from tools.dev import hot_static
    with tempfile.TemporaryDirectory() as top:
        for name in ('host/machine/law/a.py', 'host/machine/law/b.c', 'host/machine/law/c.txt',
                     'host/machine/.hidden/d.py', 'host/machine/build/e.py'):
            os.makedirs(os.path.dirname(os.path.join(top, name)), exist_ok=True)
            with open(os.path.join(top, name), 'w', encoding='utf-8') as f:
                f.write('x = 1\n')
        got = hot_static.listed(('host/machine/',), ('.py', '.c'), top)
    report.check("the rules' file list walks a copy git tracks none of, no hidden folder or build",
                 got == ['host/machine/law/a.py', 'host/machine/law/b.c'], got)


def test_round6_audit_glue_bounds(report):
    """The glue's C (tools.cores.quick's extension) holds its tables' indices and its answers' exceptions."""
    from tools.cores import quick
    _check_incoming_code_is_judged(report)
    _check_what_two_sides_made_is_judged(report)
    _check_a_name_gone_is_told_where_it_is_read(report)
    _check_a_pages_own_functions_are_read(report)
    _check_rules_read_a_copy_with_no_repository(report)
    q = quick.module()
    if q is None:
        report.check('the glue is built for the round-6 checks', True, 'no C compiler: none to hold')
        return
    _check_a_walks_rows(report, q)
    _check_answers_carry_no_exception(report, q)
    _check_told_writes_no_read_only(report, q)
