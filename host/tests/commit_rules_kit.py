"""The commit's rules on a text, each proven: refused on its breach, silent on the same said right."""
import contextlib
import io

#: By rule: a path, a text that breaks it, the same said right. What CLAUDE.md told in words, these hold; a rule with no row
#: here is one no one has seen bite. A word is cut in two where the rule reads this file as well.
SAMPLES = {
    '_briefs': ('host/tools/dev/x.py', '"""%s."""\n' % ('A module that says at great length what it is for ' * 3), '"""A module\'s brief."""\n'),
    '_english': ('host/tools/dev/x.py', '# Roboten st\u00e5r p\u00e5 golvet och g\u00e5r inte\n', '# The robot stands on the floor\n'),
    'budget': ('host/tools/dev/x.py', 'x = 1\n' * 9000, 'x = 1\n'),
    '_named': ('docs/x.md', '# The robot\n\nIt turns.\n', '# The robot\n\nThe robot turns.\n'),
    '_persons': ('docs/x.md', 'The robot stops, and s' 'he turns.\n', 'The robot stops, and turns; the word "she" is a word.\n'),
    '_signed': ('host/tools/dev/x.py', '# Copyright 2026 Someone\n', '# The board\'s own copyright rule: none\n'),
    '_suites': ('host/tools/dev/x.py', 'RUN = ["test_floor.py"]\n', 'from tools.dev.suites_named import FLOOR\nRUN = [FLOOR]\n'),
    '_schemes': ('host/tools/sim/x.py', 'URL = "native://"\n', 'from machine.rig.links import NATIVE_URL\nURL = NATIVE_URL\n'),
    '_waits': ('host/machine/process/x.py', 'import threading\nL = threading.Lock()\ndef f():\n    L.acquire()\n    work()\n    L.release()\n',
               'import threading\nL = threading.Lock()\ndef f():\n    with L:\n        work()\n'),
    '_hot': ('host/machine/law/x.py', 'import time\ndef f():\n    time.sleep(0.1)\n', 'def f(x):\n    return x + 1.0\n'),
    '_leaks': ('host/tools/dev/x.py', 'import json\ndef f(p):\n    return json.load(open(p))\n',
               'import json\ndef f(p):\n    with open(p) as h:\n        return json.load(h)\n'),
    '_held': ('host/tools/sim/x.py', 'from scipy.sparse.linalg import splu\ndef f(a, b):\n    return splu(a).solve(b)\n',
              'from scipy.sparse.linalg import splu\nfrom tools.dev import background\ndef f(a, b):\n    background.capped()\n    return splu(a).solve(b)\n'),
    '_solved': ('host/tools/sim/x.py', 'from scipy.sparse.linalg import splu\ndef f(a, b):\n    return splu(a).solve(b)\n',
                'from scipy.sparse.linalg import splu\nfrom tools.render import mesh_checked\ndef f(p, t, held, a, b):\n    mesh_checked.bricks(p, t, held)\n    return splu(a).solve(b)\n'),
    '_sown': ('host/tools/sim/x.py', 'import numpy as np\nrng = np.random.default_rng(1)\nx = rng.uniform(0.0, 1.0)\n',
              'import numpy as np\nfrom machine import sown\nrng = np.random.default_rng(1)\nx = sown.uniform(rng, 0.0, 1.0)\n'),
    '_walked': ('host/machine/rig/x.py', 'class Door:\n    def shut(self):\n        if not self.locked:\n            self.closed, self.locked = True, None\n'
                '\n    def lock(self):\n        if self.closed:\n            self.locked, self.closed = True, False\n',
                "class Door:\n    def lock(self):\n        if self.at == 'shut':\n            self.at = 'locked'\n"),
    '_syntax': ('host/tools/dev/x.py', 'def broken(:\n    pass\n', 'def valid():\n    return 1\n'),
    '_markers': ('host/tools/dev/x.py', 'def debug():\n    ' + 'break' + 'point()\n', 'def clean():\n    return 1\n'),
    '_target_briefs': ('board/src/x.c', '/* missing dash */\nint f(void) { return 0; }\n',
                       '/** x.c - brief header. */\nint f(void) { return 0; }\n'),
    '_emulation': ('board/src/x.c', '/** x.c - brief. */\n#ifdef NATIVE\nint x;\n#endif\n',
                   '/** x.c - brief. */\nint x;\n'),
    '_weak': ('board/src/x.c', '/** x.c - brief. */\n__attribute__((we' + 'ak)) void f(void) {}\n',
              '/** x.c - brief. */\nvoid f(void) {}\n'),
    '_notebooks': ('notebook_examples/x.ipynb',
                   '{"cells":[{"cell_type":"code","outputs":[{"output_type":"error","ename":"ValueError"}]}],"metadata":{}}',
                   '{"cells":[{"cell_type":"code","outputs":[]}],"metadata":{}}'),
}
#: The rules that read what a commit adds to the tree or to the wire's kept maps, proven on trees of their own
#: (tests/depends_hooks_kit.py, test_wire_map.py, test_libm.py, platform_stepped_kit.py).
APART = {'_once', '_stepped', '_arity', '_wire'}


def _told(rule, path, text):
    """(1 where commit rule `rule` refuses `text` at `path`, the first line it says)."""
    said = io.StringIO()
    with contextlib.redirect_stdout(said):
        code = rule([(path, len(text) / 4.0, text)])
    return int(bool(code)), said.getvalue().split('\n')[0]


def test_each_rule_of_the_commit_refuses_its_breach(report):
    """Each rule on a commit's texts refuses a text that breaks it, saying what to do, and lets the same said right by: with a
    rule gone blind the words it took the place of would have to come back."""
    from tools.dev import commit_rules
    rules = {rule.__name__: rule for rule in commit_rules.TEXTS}
    blind, loud = [], []
    for name, (path, breach, right) in SAMPLES.items():
        refused, said = _told(rules[name], path, breach)
        blind += [name] * (not refused or ' - ' not in said and '(' not in said)
        loud += ['%s: %s' % (name, _told(rules[name], path, right)[1])] * _told(rules[name], path, right)[0]
    report.check('each rule on a commit\'s text refuses its breach, with what to do', not blind, 'blind: %s' % blind)
    report.check('and lets the same said right by', not loud, loud)
    report.check('every rule has its breach here or a proof of its own', set(rules) == set(SAMPLES) | APART,
                 sorted(set(rules) ^ (set(SAMPLES) | APART)))


def test_a_commits_message_says_no_maker(report):
    """A trailer, an author's line, a copyright, non-English text, and Rule 8 violations are rejected in messages."""
    from tools.dev import commit_strict, signed
    said = 'Turn the robot on the spot\n\nThe author of the page is told.\n\nCo-Authored-By: Someone <s@x>\nSigned-off-by: One\n'
    got = [line for line, _said in signed.lines(said)]
    report.check('a message that says who made it is told, line by line', got == [5, 6], got)
    good = commit_strict.message_faults('Harden DAQ sensor snapshot parity\n\nThe simulated DAQ now mirrors firmware counts.\n# comment\n')
    bad_trailer = commit_strict.message_faults('Fix bug\n\nCo-Authored-By: Someone <s@x>\n')
    bad_person = commit_strict.message_faults('Fix robot balance when ' + 's' + 'he turns\n')
    bad_open = commit_strict.message_faults('Fix robot balance\n\n' + 'I' + 't holds the cone.\n')
    cyc = commit_strict.cycle_faults([('host/coaxial/a.py', 'from coaxial import b\n'),
                                      ('host/coaxial/b.py', 'from coaxial import a\n')])
    acyc = commit_strict.cycle_faults([('host/coaxial/a.py', 'from coaxial import b\n'),
                                       ('host/coaxial/b.py', 'X = 1\n')])
    report.check('commit_strict enforces message rules and top-level import cycles cleanly',
                 not good and bool(bad_trailer) and bool(bad_person) and bool(bad_open) and cyc == ['coaxial.a <-> coaxial.b'] and not acyc,
                 (good, bad_trailer, bad_person, bad_open, cyc, acyc))
