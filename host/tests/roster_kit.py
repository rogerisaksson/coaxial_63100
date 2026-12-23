"""Every test is run: each a suite or a kit binds stands in a roster, each kit's roster in a suite's."""
import ast
import glob
import os

HERE = os.path.dirname(os.path.abspath(__file__))


def _bound(tree):
    """({a test or a ROSTER `tree` defines}, {one it brings: the module it is brought from}, {the names it reads})."""
    own, brought = set(), {}
    for node in tree.body:
        if isinstance(node, ast.FunctionDef) and node.name.startswith('test_'):
            own.add(node.name)
        elif isinstance(node, ast.Assign):
            own |= {t.id for t in node.targets if isinstance(t, ast.Name) and t.id == 'ROSTER'}
        elif isinstance(node, ast.ImportFrom):
            brought.update({a.asname or a.name: (node.module, a.name) for a in node.names
                            if a.name.startswith('test_') or a.name == 'ROSTER'})
    return own, brought, {n.id for n in ast.walk(tree) if isinstance(n, ast.Name) and isinstance(n.ctx, ast.Load)}


def unrun(texts):
    """['file: the test'] of the tests' files `texts` {name: its text} no roster runs: bound and read nowhere in a file, or
    a kit's no other file brings."""
    files = {name: _bound(ast.parse(text)) for name, text in texts.items()}
    taken = {at for _own, brought, _read in files.values() for at in brought.values()}
    out = []
    for name, (own, brought, read) in sorted(files.items()):
        kit = not name.startswith('test_')
        out += ['%s: %s' % (name, n) for n in sorted(own | set(brought)) if n not in read
                and not (n in own and kit and (name[:-3], n) in taken)]
    return out


def test_every_test_is_run(r):
    """A test bound and in no roster runs in no relay, and none says so: two of the map's cores' and one of the commit's
    stood so. The tests' own files are held to it, and the rule to a suite, a kit and a roster left out."""
    texts = {}
    for path in glob.glob(os.path.join(HERE, '*.py')):
        with open(path, encoding='utf-8') as f:
            texts[os.path.basename(path)] = f.read()
    left = unrun(texts)
    r.check('every test a suite or a kit binds stands in a roster that is run', not left and len(texts) > 100,
            '; '.join(left[:6]) or '%d files' % len(texts))
    told = unrun({'test_a.py': 'from b_kit import test_x, test_y\nfrom c_kit import ROSTER as C\n\n\ndef test_z(r):\n    pass\n\n\n'
                               'ROSTER = (test_x,)\nprint(ROSTER)\n',
                  'b_kit.py': 'def test_x(r):\n    pass\n\n\ndef test_y(r):\n    pass\n\n\ndef test_w(r):\n    pass\n',
                  'c_kit.py': 'def test_v(r):\n    pass\n\n\nROSTER = (test_v,)\n'})
    r.check('a test brought or defined and rostered nowhere is told, a kit no one brings too, a roster unread as well',
            told == ['b_kit.py: test_w', 'test_a.py: C', 'test_a.py: test_y', 'test_a.py: test_z'], told)


ROSTER = (test_every_test_is_run,)
