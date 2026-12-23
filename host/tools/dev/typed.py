#!/usr/bin/env python3
"""Own Python under pyright strict's errors of a wrong program, each file held to its row.

    python -X utf8 tools/dev/typed.py                  # the errors held, by rule
    python -X utf8 tools/dev/typed.py --show RULE      # ... each line of a rule (--path P: of one file)
    python -X utf8 tools/dev/typed.py --write          # every file's row laid into tools/dev/typed_rows.py
    python -X utf8 tools/dev/typed.py --check          # 1 where a file holds more of a rule than its row
    typed.staged(changes, table, head)                 # the pre-commit's: (faults, the table laid anew or None)

Pyright reads host's own Python, its tests aside, in strict mode, laid out of git - the staged tree at a commit - with
the tree's import roots. HELD are the rules that name a wrong program: an argument, a call, an attribute, an index, an
operator, an optional, a name unbound or undefined, an override, an assignment, a return; and the dead: an import, a
variable, a function or a class unused, a private name read outside its module, a test that cannot fail. Strict
mode's unknown-type family (reportUnknown*, a parameter or type argument unannotated) is not held yet - most of it is
the libraries' untyped surface - nor what the machine decides (an import missing here). A file's count of a rule only
falls: a commit raising one stops, one lowering one lays its row anew, and a new file holds none. A table another
pyright or Python laid is not held. A pyright laid here that reads nothing - `--version` silent, or a run without its
summary - is a fault, why told: never a reading of no errors.
"""
import argparse
import ast
import collections
import json
import os
import subprocess
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools import REPO
from tools.dev import lint, unrun, within
from tools.dev.misra import counted as counted, rows as rows

#: The rules held: a wrong program's, and the dead's.
HELD = frozenset((
    'reportArgumentType', 'reportAssignmentType', 'reportAttributeAccessIssue', 'reportCallIssue',
    'reportFunctionMemberAccess', 'reportGeneralTypeIssues', 'reportIncompatibleMethodOverride',
    'reportIncompatibleVariableOverride', 'reportIndexIssue', 'reportOperatorIssue', 'reportOptionalCall',
    'reportOptionalIterable', 'reportOptionalMemberAccess', 'reportOptionalOperand', 'reportOptionalSubscript',
    'reportPossiblyUnbound', 'reportRedeclaration', 'reportReturnType', 'reportUndefinedVariable',
    'reportAbstractUsage', 'reportTypedDictNotRequiredAccess', 'reportConstantRedefinition', 'reportPrivateUsage',
    'reportUnusedImport', 'reportUnusedVariable', 'reportUnusedFunction', 'reportUnusedClass', 'reportUnusedExpression',
    'reportUnnecessaryComparison', 'reportUnnecessaryIsInstance', 'reportUnnecessaryContains', 'reportUnnecessaryCast',
    'reportSelfClsParameterName', 'reportInvalidStringEscapeSequence'))
#: The table, where git has it, and its first line.
PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'typed_rows.py')
REL = 'host/tools/dev/typed_rows.py'
NOTICE = "Pyright strict's held errors in own Python: written by host/tools/dev/typed.py, not by hand."
#: A reading: its lines, the pyright and Python that read, the files asked, and why none was read where pyright is
#: laid here and did not finish (`unrun.said`'s line), else none.
Read = collections.namedtuple('Read', 'lines version files unread')


def own(path):
    """Whether `path` is the tree's own Python, its tests aside."""
    return path.startswith('host/') and path.endswith('.py') and '/tests/' not in path


def _version():
    """((pyright's version, Python's), '') where pyright is laid here and answers; (None, why) where laid and silent;
    (None, '') where not laid."""
    if not os.path.isfile(lint.PYRIGHT_MAIN):
        return None, ''
    said = subprocess.run([sys.executable, '-m', 'pyright', '--version'], capture_output=True, text=True,
                          env=dict(os.environ, PYTHONPATH=lint.PYRIGHT))
    words = said.stdout.split()
    if said.returncode or not words:
        return None, unrun.said('pyright --version', said)
    return ('pyright ' + words[-1], 'python %d.%d' % sys.version_info[:2]), ''


def _strict(top, asked):
    """(pyright strict's JSON report over `asked`, laid at `top`; [why none was read] where pyright ended without
    the report's summary, else []): ({}, []) where none is asked."""
    if not asked:
        return {}, []
    with open(os.path.join(top, lint.PYRIGHT_CONFIG), 'w', encoding='utf-8') as f:
        json.dump({'include': asked, 'extraPaths': ['host', 'host/tools', 'host/tests'],
                   'typeCheckingMode': 'strict'}, f)
    said = subprocess.run([sys.executable, '-X', 'utf8', '-m', 'pyright', '-p', top, '--outputjson'], cwd=top,
                          capture_output=True, text=True, encoding='utf-8', errors='replace',
                          env=dict(os.environ, PYTHONPATH=lint.PYRIGHT))
    try:
        report = json.loads(said.stdout)
    except ValueError:
        report = {}
    if 'summary' in report:
        return report, []
    return {}, ['pyright strict, %d files: %s' % (len(asked), unrun.said('pyright', said))]


def _laid(top, index):
    """host's Python laid under `top` (as staged where `index`): the files git lists."""
    out = subprocess.run(['git', 'ls-files', '-z', '--', 'host/*.py'], cwd=REPO, capture_output=True,
                         check=True).stdout.decode('utf-8')
    paths = [p for p in out.split('\0') if p and (index or os.path.isfile(os.path.join(REPO, p)))]
    if index:
        subprocess.run(['git', 'checkout-index', '-z', '--stdin', '--prefix=%s/' % top.replace(os.sep, '/')],
                       cwd=REPO, input='\0'.join(paths).encode(), check=True, capture_output=True)
    else:
        _copied(top, paths)
    return paths


def _copied(top, paths):
    for path in paths:
        os.makedirs(os.path.dirname(os.path.join(top, path)), exist_ok=True)
        with open(os.path.join(REPO, path), 'rb') as src, open(os.path.join(top, path), 'wb') as dst:
            dst.write(src.read())


def _file(d, top, paths=os.path):
    """The file pyright's diagnostic `d` names, from the tree laid at `top` (pyright prints the drive's letter small);
    None where it names none, or one outside that tree: neither is a file of the tree's own, whatever its name ends
    on. `paths`: the system's rules, this one's unless told."""
    name = within.named(d['file'], top, paths) if d.get('file') else None
    return None if name is None or paths.isabs(name) else name


def findings(files=None, index=False):
    """`Read`: {(path, line, rule): n} of the held rules over `files` (host's own Python where None), as staged where
    `index`; None where pyright is not laid here. A pyright laid here that read nothing says why in `unread`, its
    lines none."""
    version, why = _version()
    if why:
        return Read({}, None, frozenset(), [why])
    if version is None:
        return None
    with tempfile.TemporaryDirectory(prefix='typed_') as top:
        paths = _laid(top, index)
        asked = sorted(p for p in (files if files is not None else paths) if own(p) and p in set(paths))
        report, unread = _strict(top, asked)
        lines = collections.Counter()
        for d in report.get('generalDiagnostics', []):
            path = _file(d, top)
            if d.get('severity') == 'error' and d.get('rule') in HELD and path is not None and own(path):
                lines[(path, d['range']['start']['line'] + 1, d['rule'])] += 1
    return Read(dict(lines), version, frozenset(asked), unread)


def laid(text=None):
    """(what the table was laid by, its rows) of its text `text` (the file's where None); (None, {}) where none."""
    if text is None and os.path.isfile(PATH):
        with open(PATH, encoding='utf-8') as f:
            text = f.read()
    found = {t.id: ast.literal_eval(n.value) for n in ast.parse(text or '').body if isinstance(n, ast.Assign)
             for t in n.targets if isinstance(t, ast.Name)}
    return (tuple(found['VERSION']), found['ROWS']) if 'VERSION' in found else (None, {})


def text(version, table):
    """The table's text: what laid it, then every file's row."""
    lines = ['"""%s"""' % NOTICE, "# pyright and Python that laid it; each own Python file: its held errors by rule.",
             'VERSION = %r' % (tuple(version),), 'ROWS = {']
    lines += ['    %r: {%s},' % (p, ', '.join('%r: %d' % rn for rn in sorted(c.items())))
              for p, c in sorted(table.items())]
    return '\n'.join(lines + ['}', ''])


def past(found, table, paths):
    """Lines of each of `paths` holding more of a rule than its row: path, rule, now, its row."""
    out = []
    for path in sorted(paths):
        now = {r: n for (p, r), n in found.items() if p == path}
        out += ['%s: %s %d past its row %d' % (path, r, n, table.get(path, {}).get(r, 0))
                for r, n in sorted(now.items()) if n > table.get(path, {}).get(r, 0)]
    return out


def raised(before, after):
    """Lines of each row table text `after` holds above `before`'s, both laid by one reader."""
    (was, old), (now, new) = laid(before), laid(after)
    if was is None or was != now:
        return []
    return ['%s: %s %d above its row %d' % (p, r, n, old.get(p, {}).get(r, 0)) for p, c in sorted(new.items())
            for r, n in sorted(c.items()) if n > old.get(p, {}).get(r, 0)]


def _moved(changes):
    """({a path gone}, {a path touched}) of `git diff --name-status -M` lines."""
    gone, touched = set(), set()
    for change in changes:
        parts = change.split('\t')
        gone |= {parts[1]} if parts[0][:1] in 'RD' else set()
        touched |= {parts[-1]} if parts[0][:1] != 'D' else set()
    return gone, touched


def _lowered(rows_now, found, gone, read):
    """The table's rows `rows_now` without those of the files `gone`, those of the files `read` as `found` now."""
    kept = {p: r for p, r in rows_now.items() if p not in gone and p not in read}
    return {**kept, **rows({k: n for k, n in found.items() if k[0] in read})}


def staged(changes, table, head=''):
    """(faults: a file past its row, a row raised; the table laid anew where a row fell or a file went, else None) of
    the staged `changes` (`git diff --cached --name-status -M` lines), the table's text `table` as staged, `head`
    as HEAD holds it; ([], None) where they touch no own Python, pyright is not here or another laid the table. A
    pyright laid here that read nothing is a fault, why told."""
    gone, touched = _moved(changes)
    up = raised(head, table) if REL in touched else []
    gone, touched = {p for p in gone if own(p)}, {p for p in touched if own(p)}
    version, rows_now = laid(table)
    if not gone | touched or version is None:
        return up, None
    read = findings(sorted(touched), index=True)
    if read is not None and read.unread:
        return up + read.unread, None
    if read is None or read.version != tuple(version):
        return up, None
    found = counted(read.lines)
    faults = up + past(found, rows_now, read.files)
    lowered = _lowered(rows_now, found, gone, read.files)
    return faults, (text(version, lowered) if lowered != rows_now and not faults else None)


def _checked(read, found):
    """1 where a file holds more of a rule than its row - `found` of the reading `read` -, told; 0 where none does."""
    version, table = laid()
    over = (past(found, table, read.files) if tuple(version or ()) == read.version
            else ['typed: the table was laid by another'])
    print('\n'.join(over) or 'typed: no file past its row')
    return 1 if over else 0


def main(argv=None):
    p = argparse.ArgumentParser(description=(__doc__ or '').split('\n\n')[0])
    p.add_argument('--write', action='store_true', help='lay tools/dev/typed_rows.py anew, every file')
    p.add_argument('--check', action='store_true', help='1 where a file holds more of a rule than its row')
    p.add_argument('--show', metavar='RULE', help="each line of a rule's errors")
    p.add_argument('--path', action='append', help='read only these files')
    args = p.parse_args(argv)
    read = findings(args.path)
    if read is None:
        print('typed: no pyright laid here (tools/dev/lint.py lays it on first use)')
        return 0
    if read.unread:
        print('\n'.join('typed: nothing read - ' + why for why in read.unread))
        return 1
    if args.show:
        print('\n'.join('%s:%d %s' % k for k in sorted(read.lines) if k[2] == args.show) or 'typed: none')
        return 0
    found = counted(read.lines)
    if args.write:
        with open(PATH, 'w', encoding='utf-8', newline='\n') as f:
            f.write(text(read.version, rows(found)))
    if args.check:
        return _checked(read, found)
    by_rule = collections.Counter()
    for (_path, rule), n in found.items():
        by_rule[rule] += n
    print('typed: %d errors held in %d files, %s' % (sum(by_rule.values()), len({k[0] for k in found}),
                                                     ' '.join('%s %d' % rn for rn in by_rule.most_common())))
    return 0


if __name__ == '__main__':
    sys.exit(main())
