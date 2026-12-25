"""The hooks' leak, fork and hot-path rules: each bites on a planted fault, and the tree stands."""
import ast
import os
import re

#: The tree's host/ folder: what the rules' paths (host/...) are read under.
HOST = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
#: Planted Python, by rule: (its path, a text the rule bites on, a text of the held forms it lets be).
PLANTED = {
    'LEAK_OPEN': ('host/tools/dev/x.py', 'import json\ndef f(p):\n    return json.load(open(p))\n',
                  'def f(p):\n    with open(p) as h:\n        return h.read()\n'
                  'def g(p):\n    h = open(p)\n    try:\n        return h.read()\n    finally:\n        h.close()\n'),
    'LEAK_PROC': ('host/tools/dev/x.py', 'import subprocess\ndef f():\n    p = subprocess.Popen(["x"])\n    return p.pid\n',
                  'import subprocess\ndef f():\n    with subprocess.Popen(["x"]) as p:\n        p.wait()\n'
                  'def g():\n    subprocess.Popen(["x"], creationflags=subprocess.CREATE_NEW_CONSOLE)\n'),
    'LEAK_TEMP': ('host/tools/dev/x.py', 'import shutil, tempfile\ndef f():\n    d = tempfile.mkdtemp()\n'
                  '    shutil.rmtree(d)\n',
                  'import shutil, tempfile\ndef f():\n    d = tempfile.mkdtemp()\n    try:\n        pass\n'
                  '    finally:\n        shutil.rmtree(d)\n'),
    'LEAK_THREAD': ('host/tools/dev/x.py', 'import threading\ndef f():\n    threading.Thread(target=f).start()\n',
                    'import threading\ndef f():\n    t = threading.Thread(target=f)\n    t.start()\n    t.join()\n'
                    'def g():\n    threading.Thread(target=g, daemon=True).start()\n'),
    'LEAK_QUEUE': ('host/machine/x.py', 'import collections, queue\nq = queue.Queue()\nd = collections.deque()\n',
                   'import collections, queue\nq = queue.Queue(8)\nd = collections.deque(maxlen=4)\n'),
}
#: Planted glue C: main's quick_tuple2_f64 (C1) and an initializer of two made; round 7's fixed forms.
GLUE = ('PyObject *quick_pair(double a, double b)\n{\n  PyObject *fa = PyFloat_FromDouble(a), *fb = PyFloat_FromDouble(b);\n'
        '  if (fa == NULL || fb == NULL)\n    return NULL;\n  PyObject *v[2] = {PyFloat_FromDouble(a), PyLong_FromLong(1)};\n'
        '  return PyTuple_Pack(2, fa, fb);\n}\n')
HELD_GLUE = ('PyObject *quick_pair(double a, double b)\n{\n  PyObject *fa = PyFloat_FromDouble(a), *fb = (fa != NULL) ? '
             'PyFloat_FromDouble(b) : NULL;\n  PyObject *d = NULL;\n  if (fb == NULL || (d = PyDict_New()) == NULL)\n'
             '    return NULL;\n  return PyTuple_Pack(2, fa, fb);\n}\n'
             'PyObject *quick_either(int flag, double a, double b)\n{\n  PyObject *out = NULL;\n'
             '  if (flag) {\n    out = PyFloat_FromDouble(a);\n  } else {\n    out = PyFloat_FromDouble(b);\n  }\n'
             '  return out;\n}\n'
             'PyObject *quick_short(int flag, double a, double b)\n{\n  PyObject *out = NULL;\n'
             '  if (flag)\n    out = PyFloat_FromDouble(a);\n  else\n    out = PyFloat_FromDouble(b);\n'
             '  return out;\n}\n')
BRANCH_GLUE = ('PyObject *quick_after(int flag, double a, double b)\n{\n  PyObject *out = NULL;\n'
               '  if (flag) {\n    out = PyFloat_FromDouble(a);\n  } else {\n    (void)b;\n  }\n'
               '  PyObject *extra = PyFloat_FromDouble(a);\n  return (extra != NULL) ? out : NULL;\n}\n')
#: Planted forks, each line a hit, and the spawned forms none.
FORKS = ('import concurrent.futures, multiprocessing, os, subprocess\nmultiprocessing.Pool(2)\n'
         'concurrent.futures.ProcessPoolExecutor(2)\nmultiprocessing.get_context("fork")\nos.fork()\n'
         'subprocess.run(["x"], preexec_fn=os.setsid)\nclass P(multiprocessing.Process):\n    pass\n')
SPAWNS = ('import concurrent.futures, multiprocessing\nmultiprocessing.get_context("spawn").Pool(2)\n'
          'concurrent.futures.ProcessPoolExecutor(2, mp_context=multiprocessing.get_context("forkserver"))\n')


def _check_planted(report):
    from tools.dev import hang_static, hot_static, leak_glue, leak_static
    bit = {rule: ([h['rule'] for h in leak_static.scan_py(path, bad)], leak_static.scan_py(path, good))
           for rule, (path, bad, good) in PLANTED.items()}
    report.check('each leak rule bites on its planted fault and lets its held forms be',
                 all(set(got) == {rule} and not held for rule, (got, held) in bit.items()), bit)
    known = leak_glue.glue([GLUE])
    glued = [h['detail'] for h in leak_glue.scan('host/x.c', GLUE, known)]
    held = leak_glue.scan('host/x.c', HELD_GLUE, known)
    branched = [h['detail'] for h in leak_glue.scan('host/x.c', BRANCH_GLUE, known)]
    report.check("LEAK_PYREF bites on C1, an initializer of two made and a call past an if/else; chained tests and "
                 "mutually exclusive branches stand",
                 len(glued) == 2 and 'fa made' in glued[0] and 'initializer' in glued[1] and not held
                 and len(branched) == 1 and 'out made' in branched[0], (glued, held, branched))
    lines = sorted(h['line'] for h in hang_static.scan_py('host/x.py', FORKS)[0] if h['rule'] == 'HANG_FORK')
    kept = hang_static.scan_py('host/tests/depends_round6_pools_kit.py', 'import os\ndef _forked():\n    os.fork()\n')[0]
    report.check('HANG_FORK bites on a default context, a fork context, a raw fork, a preexec_fn and a Process '
                 'subclass; spawned, forkserved and FORKED none',
                 lines == [2, 3, 4, 5, 6, 7] and not hang_static.scan_py('host/x.py', SPAWNS)[0] and not kept, lines)
    c_hits = [hang_static.scan_c('x.c', src) for src in (
        'void f(void) { pthread_create(&t, 0, run, 0); }\n',
        'void f(void) { pthread_atfork(0, 0, again); pthread_create(&t, 0, run, 0); }\n',
        '/* pthread_create in a comment */\n')]
    report.check('HANG_ATFORK bites on threads started with no pthread_atfork, none registered or in a comment',
                 [[h['rule'] for h in got] for got in c_hits] == [['HANG_ATFORK'], [], []], c_hits)
    law = 'import importlib, time\nX = importlib.import_module("m")\ndef f():\n    importlib.import_module("m")\n' \
          '    time.sleep(0.1)\n    print(1)\n    return open("p")\n'
    hot = [(h['rule'], h['line']) for h in hot_static.scan_py('host/machine/law/x.py', law)]
    report.check("HOT_SEARCH and HOT_IO bite in a function of the loop's modules, not at their import nor elsewhere",
                 hot == [('HOT_SEARCH', 4), ('HOT_IO', 5), ('HOT_IO', 6), ('HOT_IO', 7)]
                 and not hot_static.scan_py('host/terminal/x.py', law), hot)


#: Planted modules: a pass's function, the same compiled, laid once, handed on by a late import, a C's twin.
NUMPY = {'host/machine/law/x.py': 'import functools\nimport numpy as np\nfrom tools.cores import bodied\n'
                                  '@functools.cache\ndef _late():\n    from machine.way import y\n    return y\n'
                                  'def traced(a):\n    return inner(a) @ a\ndef inner(a):\n    return np.sin(a)\n'
                                  'def laid(g):\n    g["k"] = np.zeros(3)\n    g["f"] = bodied.on_args(traced, "t", (0,))\n'
                                  'def control(g, world):\n    _late().near(g)\n    world._np.tanh(g)\n'
                                  '    return np.asarray(g)\ndef run(g):\n    g["c"] = control\n',
         'host/machine/way/y.py': 'import numpy as np\ndef near(g):\n    return np.abs(g)\n'
                                  'def far_twin(g):\n    """`far` in numpy, wbc_far.c\'s bits."""\n    return g @ g\n',
         'host/tools/sim/z.py': 'import numpy as np\ndef told(a):\n    return np.mean(a)\n'}


#: Each way round the array rule found in its review, in a loop's function `control`, and what is told of it.
RUN = 'def run(g):\n    g["c"] = control\n'
ROUND = {
    'from numpy import *\ndef control(g):\n    return sin(g)\n': 'sin',
    'import importlib\nN = importlib.import_module("numpy")\ndef control(g):\n    return N.sin(g)\n': 'N.sin',
    'import numpy as np\nm = np\ndef control(g):\n    return m.sin(g)\n': 'm.sin',
    'import numpy as np\n_sin = np.sin\ndef control(g):\n    return _sin(g)\n': '_sin',
    'import numpy as np\ndef control(g):\n    f = np.maximum\n    return f(g, 0)\n': 'f',
    'def control(g):\n    return g["x"].dot(g["y"])\n': '.dot',
    'def control(g):\n    t = 0.0\n    for i in range(9):\n        t += g["a"][i] * g["b"][i]\n    return t\n':
        'a loop over indexed numbers',
    'import torch\ndef control(g):\n    return torch.sin(g)\n': 'torch.sin',
    'import numpy as np\ndef laid(g):\n    return np.zeros(3)\ndef control(g):\n    return laid(g)\n':
        'machine.law.x.laid laid anew',
    'import numpy as np\nclass A:\n    def __init__(self):\n        self.x = np.zeros(3)\ndef control(g):\n    return A()\n':
        'machine.law.x.A.__init__ laid anew'}


#: A core asked first, numpy where it gives nothing; a twin by its docstring, and what it alone calls.
SPARED = {'host/machine/way/w.py':
          'import numpy as np\nfrom tools.cores import way\ndef gaps(p):\n    q = np.abs(p)\n    got = way.gaps(q)\n'
          '    if got is not None:\n        return got\n    return np.sin(p)\n'
          'def of(p):\n    """`of` in numpy, its twin."""\n    return under(p)\ndef under(p):\n    return np.cos(p)\n'}


def _check_spared(report):
    """Numpy past a core's answer is the way of a host without the C, and what a twin alone calls is its C's twin too."""
    from tools.dev import hot_numpy
    got = {n: ([what for _l, what in uses], twin) for n, (_p, uses, twin) in hot_numpy.judged(
        {path: hot_numpy.read(path, text) for path, text in SPARED.items()}).items()}
    report.check("a core's fallback is not the loop's, its way in is; a twin's own callee is a twin",
                 got == {'machine.way.w.gaps': (['np.abs'], []), 'machine.way.w.under': (['np.cos'], [''])}, got)


def _check_rounds(report):
    """No way found round the array rule stands: an alias, a star, a name imported, an array's method, a Python loop, a
    thing laid anew each pass, a folder not yet there, a tool's function a loop calls."""
    from tools.dev import hot_numpy

    def told(texts):
        hot = hot_numpy.judged({path: hot_numpy.read(path, text) for path, text in texts.items()})
        return [what for _path, uses, _twin in hot.values() for _line, what in uses]
    missed = {text: told({'host/machine/law/x.py': text + RUN}) for text, what in ROUND.items()
              if told({'host/machine/law/x.py': text + RUN}) != [what]}
    sine = 'import numpy as np\ndef %s(g):\n    return np.sin(g)\n'
    new = told({'host/newpkg/x.py': sine % 'control' + RUN})
    tool = told({'host/tools/sim/h.py': sine % 'f',
                 'host/machine/law/x.py': 'from tools.sim import h\ndef control(g):\n    return h.f(g)\n' + RUN})
    report.check('no way round the array rule found in its review stands', not missed and new == tool == ['np.sin'],
                 (missed, new, tool))


def _check_numpy(report):
    """`tools.dev.hot_numpy`: what a loop runs is told from what is compiled, laid once or a tool's; growth stops the
    commit, a move or a swap does not, a twin grows with its C alone; the tree's own law reads so too."""
    from tools.dev import hot_numpy, hot_static

    def read(texts):
        return hot_numpy.judged({path: hot_numpy.read(path, text) for path, text in texts.items()})
    was = read(NUMPY)
    report.check("numpy the interpreter runs in a loop is told: by a world's own name, through a late import; none "
                 "compiled, laid once, handed to C or a tool's",
                 {name: [what for _line, what in row[1]] for name, row in was.items()}
                 == {'machine.law.x.control': ['world._np.tanh'], 'machine.way.y.near': ['np.abs'],
                     'machine.way.y.far_twin': ['@']}, was)
    law, way = NUMPY['host/machine/law/x.py'], NUMPY['host/machine/way/y.py']
    more = read(dict(NUMPY, **{'host/machine/way/y.py': way.replace('np.abs(g)', 'np.abs(np.sign(g))')}))
    moved = read(dict(NUMPY, **{'host/machine/way/y.py': way.replace('np.abs(g)', 'g'),
                                'host/machine/law/x.py': law.replace('np.asarray(g)', 'np.abs(np.asarray(g))')}))
    paid = read(dict(NUMPY, **{'host/machine/way/y.py': way.replace('np.abs(g)', 'g'),
                               'host/machine/law/x.py': law.replace('np.asarray(g)', 'np.hypot(g, g)')}))
    twin = read(dict(NUMPY, **{'host/machine/way/y.py': way.replace('g @ g', 'g @ g @ g')}))
    said = read(dict(NUMPY, **{'host/machine/way/y.py': '"""near is wbc_near.c\'s twin."""\n' + way}))
    got = [[(h['rule'], h['path'][-4:], h['line']) for h in hot_numpy.grown(now, [was], c)] for now, c in (
        (more, []), (moved, []), (paid, []), (twin, []), (twin, ['wbc/src/wbc_far_rows.c']), (was, []), (said, []))]
    report.check('a commit that adds one stops, another taken out elsewhere or not; one moved and one named a twin since pass; a twin grows '
                 'with its C alone', got == [[('HOT_NUMPY', 'y.py', 3)], [], [('HOT_NUMPY', 'x.py', 18)], [('HOT_TWIN', 'y.py', 6)], [], [], []], got)
    texts = {}
    for path in hot_static.listed(('host/machine/', 'host/tools/cores/'), ('.py',)):
        with open(os.path.join(HOST, path[5:]), encoding='utf-8') as f:
            texts[path] = f.read()
    hot = read(texts)
    known = {'machine.law.motion._pose_weights': True, 'machine.way.cocoon._clear': True, 'machine.world.referee.fallen': True,
             'machine.law.latent.step': False, 'machine.senses.grip.felt': False, 'machine.stack.wbc.sense': False}
    report.check("the law's own pass reads as the loop's, its compiled parts as C's",
                 {name: name in hot for name in known} == known and len(hot) > 100, [n for n in known if n in hot])


#: Planted constants: a spec, a module that copies it, says no reason and holds values inline, and its honest forms.
MAGIC = {'host/machine/library/x.toml': '[arm]\nmass_kg = 1.234\n',
         'host/terminal/x.py': 'import argparse\nARM_MASS = 1.234     # kg\nBARE = 0.37\n#: Why, s.\nWAIT_S = 0.43\nTOP = 2\n'
                               'def f(p):\n    """Read log.txt."""\n    open("log.txt")\n    g("10.0.0.7:80", ".txt", "*.txt")\n'
                               '    p.add_argument("--x", default=0.71, help="log.txt")\n    return 0.39 * p[17] + 0.5\n',
         'wbc/src/x.c': '#define A_M 0.37f\n#define B_M 0.37f /* m, why */\nfloat f(float a)\n{\n    return a * 0.39f;\n}\n'}


#: Each way round the constants' rule found in its review: a text, where it stands, and the rule that tells it.
HIDDEN = (('if True:\n    def f(a):\n        return a * 0.37\n', 'host/terminal/x.py', 'NUMBER'),
          ('if True:\n    W = 0.37\n', 'host/terminal/x.py', 'UNSAID'),
          ('if __name__ == "__main__":\n    run(0.37)\n', 'host/terminal/x.py', 'NUMBER'),
          ('def f(:\n', 'host/terminal/x.py', 'UNREAD'), ('"""A thing."""\nA = 0.37\n', 'host/terminal/x.py', 'UNSAID'),
          ('def f():\n    open("run.jsonl")\n', 'host/terminal/x.py', 'NAME'),
          ('def f(env):\n    return env["COAXIAL_NEW"]\n', 'host/terminal/x.py', 'NAME'),
          ('ARM_MASS, N = 1.234, 2     # kg\n', 'host/terminal/x.py', 'COPY'),
          ('#: Where.\nHERE = "http://10.0.0.1:80"\n', 'host/terminal/x.py', 'COPY'),
          ('#define F(x) ((x) * 0.37f)\n', 'wbc/src/x.c', 'UNSAID'), ('const float k = 0.37f;\n', 'wbc/src/x.c', 'UNSAID'))


def _check_hidden(report):
    """No way found round the constants' rule stands; numbers taken out of one package are no room in another."""
    from tools.dev import magic_static
    beside = {'host/machine/library/x.toml': '[arm]\nmass_kg = 1.234\n', 'host/coaxial/a.py': '#: W.\nAT = "http://10.0.0.1:80"\n'}

    def judged(texts):
        return magic_static.judged({path: magic_static.read(path, text) for path, text in texts.items()})
    missed = [(text, rule) for text, path, rule in HIDDEN
              if [r[6:] for r, p, _line, _what in judged({**beside, path: text}) if p == path] != [rule]]
    num = 'def f(a):\n    return a * 0.39\n'
    across = magic_static.grown(judged({'host/terminal/x.py': num}), [judged({'host/tools/render/x.py': num * 9})])
    report.check("no way round the constants' rule found in its review stands, nor one package's room in another",
                 not missed and len(across) == 1, (missed, across))


#: A function's text and the numbers of it that are told to need a name: what is inferred, flagged, and what only looks it.
KNOWN = (('return 0.299 * a + 0.587 * b + 0.114 * c', []), ('x = 0.299 * a\n    return 0.587 * x', [0.299, 0.587]),
         ('return ((0.13 * a + 0.27) * a + 0.39) * a + 0.71', []), ('return (a ^ (a >> 27)) * 0x94D049BB ^ 73856093', []),
         ('return 0.1234567 * a + 0.7654321 * b + 0.2345678', []), ('return g(a, timeout=0.37)', []),
         ('return g(a, q=0.37)', [0.37]), ('return a * 0.37     # known(the Magnus effect on a cylinder)', []),
         ('# known(Euler buckling, its ends pinned)\n    return a * 0.37', []), ('return a * 0.37     # known()', [0.37]),
         ('"""One.\n\n    known(form: a plate, m)"""\n    return a * 0.37', []), ('return a * 0.37     # tuned', [0.37]))


def _check_known(report):
    """A number an equation, a polynomial, a hash, its place or a flag tells of needs no name; one like it alone does; in
    C too. Naming one changes no meaning, and changing one does."""
    from tools.dev import magic_audit, same_meaning
    got = [[v for _p, _l, _s, v in magic_audit.scan_py('host/terminal/x.py', 'def f(a, b, c):\n    %s\n' % body)]
           for body, _want in KNOWN]
    law = magic_audit.scan_py('host/machine/law/x.py', 'def f(a, timeout=0.37):\n    return a\n')
    c = [[v for _p, _l, _s, v in magic_audit.scan_c('wbc/src/x.c', text)] for text in (
        'float f(float a)\n{\n  return a * 0.37f;\n}\n', '/* known(Huber on a disc) */\nfloat f(float a)\n{\n  return a * 0.37f;\n}\n',
        'int f(int a)\n{\n  return (a ^ (a >> 27U)) * 73856093;\n}\n')]
    report.check('a number is known by its equation, its polynomial, its hash, its place or its flag - none by looking it, '
                 'and no place names one in the law', got == [want for _body, want in KNOWN] and len(law) == 1
                 and c == [[0.37], [], []], ([(b, g) for (b, w), g in zip(KNOWN, got) if g != w], law, c))
    was = 'K = 2.0\ndef f(a):\n    """One."""\n    return a * 0.37 + K\n'
    named = '#: Why.\nSHARE, K = 0.37, 2.0\ndef f(a):\n    """Two."""\n    return a * SHARE + K\n'
    report.check('a number named is the same meaning, one changed another', same_meaning.apart(was, named) == []
                 and same_meaning.apart(was, named.replace('0.37', '0.38')) == ['f'],
                 (same_meaning.apart(was, named), same_meaning.apart(was, named.replace('0.37', '0.38'))))


def _check_magic(report):
    """`tools.dev.magic_static`: a value no definition states is told by its rule, its honest forms are not; what a
    commit adds stops it, a value moved or swapped does not, but none is added under the audit's roots."""
    from tools.dev import magic_static

    def judged(texts):
        return magic_static.judged({path: magic_static.read(path, text) for path, text in texts.items()})
    was = judged(MAGIC)
    got = sorted((rule[6:], path[-4:], line) for rule, path, line, _what in was)
    report.check("a number, a file's name and an address inside a function, a spec's value copied and a constant with "
                 'no reason are told; a named one, an argument, an index and an ending are not',
                 got == [('COPY', 'x.py', 2), ('NAME', 'x.py', 9), ('NAME', 'x.py', 10), ('NUMBER', '/x.c', 5),
                         ('NUMBER', 'x.py', 12), ('UNSAID', '/x.c', 1), ('UNSAID', 'x.py', 3)], got)
    page, core = MAGIC['host/terminal/x.py'], MAGIC['wbc/src/x.c']
    law = {'host/machine/law/x.py': 'def f(a):\n    return a * 0.39\n', 'host/terminal/x.py': page.replace('0.39 * ', '')}
    grew = [[(h['rule'], h['path'][-4:], h['line']) for h in magic_static.grown(judged(dict(MAGIC, **now)), [was])]
            for now in ({'host/terminal/x.py': page.replace('0.39 *', '0.39 * 0.41 *')},
                        {'host/terminal/x.py': page.replace('0.39 *', '0.41 *')},
                        {'host/terminal/x.py': page.replace('0.39 * ', ''), 'host/terminal/y.py': 'def f(a):\n    return 0.39\n'},
                        law, {'wbc/src/x.c': core.replace('0.39f', '0.39f * 0.41f')}, {})]
    report.check("a commit that adds a value stops; one swapped and one moved pass, not into the law's own",
                 grew == [[('MAGIC_NUMBER', 'x.py', 12)], [], [], [('MAGIC_NUMBER', 'x.py', 2)],
                          [('MAGIC_NUMBER', '/x.c', 5)], []], grew)


def _check_tree(report):
    from tools.dev import hang_forks, incoming, leak_static
    hits, texts = leak_static.tree_hits()
    over, apart = leak_static.past(hits)
    rows = {}
    for h in hits:
        rows.setdefault(h['path'], {}).setdefault(h['rule'], 0)
        rows[h['path']][h['rule']] += 1
    report.check('the tree stands under the leak rules, each held-apart row its file\'s count (round 7, the glue)',
                 not over and rows == leak_static.APART and texts > 1000,
                 '; '.join('%s %s:%d' % (h['rule'], h['path'], h['line']) for h in over[:6])
                 or ', '.join('%s %s' % (os.path.basename(p), r) for p, r in sorted(rows.items())))
    unbounded = set()
    for path in {path for path, _name in leak_static.UNBOUNDED}:
        with open(os.path.join(HOST, path[5:]), encoding='utf-8') as f:
            unbounded |= {(path, m) for h in leak_static.scan_py(path, f.read(), allowed={})
                          for m in re.findall(r'kept by (\w+)', h['detail'])}
    stale = sorted(set(leak_static.UNBOUNDED) - unbounded)
    report.check('every queue left unbounded names one the tree holds, its reason said', not stale, stale)
    forks, read = hang_forks.tree_hits()
    held = [(path, fn) for path, fn in hang_forks.FORKED if not _forks_in(path, fn)]
    report.check('no process of the tree forked, every thread-starting C source registers pthread_atfork, each '
                 'kept fork still there', not forks and not held and read > 1000,
                 [(h['path'], h['line']) for h in forks] + held or '%d texts' % read)
    told = [h['rule'] for h in incoming.judged([('host/tools/dev/x.py', PLANTED['LEAK_OPEN'][1])])]
    report.check('code a pull brings in is held to the leak rules too', told == ['LEAK_OPEN'], told)


def _forks_in(path, fn):
    """Whether the function `fn` of the tree's `path` still forks."""
    with open(os.path.join(HOST, path[5:]), encoding='utf-8') as f:
        tree = ast.parse(f.read())
    return any(isinstance(n, ast.Call) and ast.unparse(n.func) in ('os.fork', 'os.forkpty', 'pty.fork')
               for d in ast.walk(tree) if isinstance(d, ast.FunctionDef) and d.name == fn for n in ast.walk(d))


def test_hooks_rules(report):
    """The leak rules (tools.dev.leak_static, its glue's C in leak_glue), the forks (hang_forks' HANG_FORK and
    HANG_ATFORK, read by hang_static), the hot loop's searches and waits (hot_static HOT_SEARCH, HOT_IO) and its
    numpy (hot_numpy), the values no definition states (magic_static): each bites on a planted fault and lets its held
    forms be; the tree stands, its held-apart rows exact, every allowance still needed."""
    _check_planted(report)
    _check_numpy(report)
    _check_rounds(report)
    _check_spared(report)
    _check_known(report)
    _check_magic(report)
    _check_hidden(report)
    _check_tree(report)
