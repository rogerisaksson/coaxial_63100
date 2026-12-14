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
    HANG_ATFORK, read by hang_static) and the hot loop's searches and waits (hot_static HOT_SEARCH, HOT_IO): each
    bites on a planted fault and lets its held forms be; the tree stands, its held-apart rows exact, every allowance
    still needed."""
    _check_planted(report)
    _check_tree(report)
