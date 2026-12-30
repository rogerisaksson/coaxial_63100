#!/usr/bin/env python3
"""A new machine's needs written where setup reads them (tools.dev.depends): trees, machines laid here.

A distribution laid in a folder - its module of another name, one extra met, one not - is asked by the name a
requirements file writes; a tree laid in a folder imports it by a statement, by a name and in a notebook, and
looks two programs up; and the tree itself, as it stands: every module written, every requirements file read
by setup, every program named there. The same pre-commit removes every recording (`pre_commit.purged`)."""
import json
import os
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from tools.dev.focus import chosen
from depends_commit_kit import test_the_ledger_holds_the_machines_commit
from depends_hooks_kit import test_hooks_rules
from depends_magic_kit import test_magic_rules
from depends_measured_kit import test_function_measures
from depends_misra_kit import test_misra_rows
from depends_names_kit import test_a_file_outside_the_tree_is_named_whole
from depends_typed_kit import test_typed_rows
from depends_warned_kit import test_a_red_end_says_so, test_dependencies_stay_quiet
from depends_audit_kit import (test_core_audit_leaks_deadlocks_and_regressor,
                               test_round2_audit_c11_bounds_comm_and_cleanup,
                               test_round3_audit_c11_ipc_caches_and_nan)
from depends_round4_kit import test_round4_audit_leaks_bounds_and_failsafes
from depends_round5_kit import test_round5_audit_leaks_ui_c11_and_firmware
from depends_round6_kit import test_round6_audit_glue_bounds
from depends_round6_glue_kit import test_round6_glue
from depends_round6_pools_kit import test_round6_pools
from depends_round6_procs_kit import test_round6_procs
from depends_round6_raster_kit import test_round6_raster
from depends_round7_c_kit import test_round7_c
from depends_round7_py_kit import test_round7_py
from gynoid_kit import Report

#: The distribution depends-fake 1.4 as an installer leaves it: an extra that asks itself, one that asks an absent.
METADATA = ('Metadata-Version: 2.1\nName: depends-fake\nVersion: 1.4\nProvides-Extra: less\nProvides-Extra: more\n'
            'Requires-Dist: depends-fake>=1; extra == "less"\nRequires-Dist: depends-fake-absent>=1; extra == "more"\n')

#: A script of a tree: the standard library's, another's module by a statement, its own, a name, two programs.
SCRIPT = ('import os, json\nimport depends_fake_mod.part\nfrom own import thing\n'
          'import importlib, shutil, subprocess\n'
          "importlib.import_module('depends_never_mod.sub')\n"
          "shutil.which('depends-tool')\nsubprocess.run(['depends-other', '-v'])\nos.path.join(['depends-not'])\n")

#: A module of its own: an import nested in a function's try, in a file that names no sought call.
DEEP = 'def f():\n    try:\n        import depends_fake_mod\n    except ImportError:\n        pass\n'

#: A notebook of it: a cell an editor's own line keeps from parsing, and a cell that is no code.
BOOK = {'cells': [{'cell_type': 'code', 'source': ['%matplotlib inline\n', 'from depends_fake_mod import thing\n']},
                  {'cell_type': 'markdown', 'source': ['import depends_prose_mod']}]}


def _written(path, text):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w', encoding='utf-8', newline='') as f:
        f.write(text)


class Laid:
    """The distribution depends-fake on the path while its block runs: its module is `depends_fake_mod`."""

    def __init__(self, top):
        self.site = os.path.join(top, 'site')
        for name, text in (('METADATA', METADATA), ('top_level.txt', 'depends_fake_mod\n')):
            _written(os.path.join(self.site, 'depends_fake-1.4.dist-info', name), text)

    def __enter__(self):
        sys.path.insert(0, self.site)

    def __exit__(self, *_exc):
        sys.path.remove(self.site)


def _tree(top, requirements, setup, more=None):
    """A tree under `top`: its requirements file, its setup script, a module of its own, SCRIPT and BOOK."""
    root = os.path.join(top, 'tree')
    for path, text in (('host/requirements.txt', requirements), ('setup.ps1', setup), ('host/own/__init__.py', ''),
                       ('host/own/deep.py', DEEP),
                       ('host/script.py', SCRIPT), ('book.ipynb', json.dumps(BOOK))) + (
                           (('host/requirements-more.txt', more),) if more is not None else ()):
        _written(os.path.join(root, *path.split('/')), text)
    return root


def test_a_requirement_is_asked_by_the_name_it_writes(report):
    """`depends.asked`, `met` and `absent` on a requirements file and a distribution laid here."""
    from tools.dev import depends
    with tempfile.TemporaryDirectory() as top:
        path = os.path.join(top, 'requirements.txt')
        _written(path, '# a comment\n\n--extra-index-url https://example.invalid/whl\n'
                       'depends-fake>=1.2,<2   # its module is depends_fake_mod\nDepends_Fake[less]==1.4\n'
                       'depends-fake[more]\ndepends-fake>=2\ndepends-fake-absent\n'
                       "depends-other-os>=1; sys_platform == 'never_this_os'\n")
        asked = depends.asked(path)
        with Laid(top):
            absent = depends.absent(path)
    report.check("a requirements file read: comments, blank lines and pip's options left out, extras and versions kept",
                 asked == [('depends-fake', (), '>=1.2,<2'), ('Depends_Fake', ('less',), '==1.4'),
                           ('depends-fake', ('more',), ''), ('depends-fake', (), '>=2'),
                           ('depends-fake-absent', (), ''),
                           ('depends-other-os', (), ">=1; sys_platform == 'never_this_os'")],
                 asked)
    report.check('a distribution asked by the name written, its module of another: here; one short of an extra, '
                 'older than asked or absent: said; another platform marker skipped',
                 absent == ['depends-fake[more]', 'depends-fake', 'depends-fake-absent'],
                 absent)
    held = [depends.met(have, spec) for have, spec in (
        ('3.14', '==3.14.0'), ('2.14.1+cu130', '>=2.14'), ('13.4.3', '==13.*'), ('1.9', '>=1.2,<2'), ('2.0', '>=1.2,<2'),
        ('1.4.2', '~=1.4'), ('1.5', '~=1.4.2'), ('1.4', '!=1.4'), ('14.2.0', ''))]
    report.check('a version against what is asked of it: a release padded, a local label cut, a wildcard a prefix',
                 held == [True, True, True, True, False, True, False, False, True], held)


def test_the_lock_pins_what_is_asked(report):
    """The lock (host/constraints.txt, `tools.dev.pinned`) pins every requirement and what the package's build asks
    at a version each allows; `depends.unpinned` says a distribution here at another version than a lock pins, both
    versions, and passes over one the lock pins that is not here - another platform's."""
    from tools.dev import depends, pinned
    left = pinned.check()
    report.check('every requirement and the build pinned, each at a version it allows', not left, left)
    with tempfile.TemporaryDirectory() as top:
        requirements, lock = os.path.join(top, 'requirements.txt'), os.path.join(top, 'constraints.txt')
        _written(requirements, 'depends-fake>=1\n')
        with Laid(top):
            _written(lock, 'depends-fake==1.5\ndepends-fake-absent==2.0\n')
            off = depends.unpinned(requirements, lock)
            _written(lock, 'depends-fake==1.4\ndepends-fake-absent==2.0\n')
            on = depends.unpinned(requirements, lock)
    report.check('here at another version than pinned: said with both; pinned and not here: passed over',
                 off == ['depends-fake 1.4 (locked 1.5)'] and on == [], (off, on))


def test_windows_linux_and_ci_run_the_same_modules(report):
    """This host's Python runs the lock's versions: every requirement here, and every distribution the lock pins that
    is here at its pin (`depends.unpinned`). The desk (setup installs through the lock), the Linux containers and CI
    (their environments made through it) each run this suite, so where all three pass they run the same modules."""
    from tools.dev import depends, pinned
    off = depends.unpinned(str(pinned.REQUIREMENTS), str(pinned.LOCK))
    report.check("this host's modules the lock's versions, as the desk's, the Linux containers' and CI's", not off,
                 ', '.join(off) + ' - setup.ps1 installs them through host/constraints.txt')


def test_a_module_s_distribution_is_written(report):
    """`depends.told` and `faults` on a tree laid here: what it imports and seeks, written and named or not."""
    from tools.dev import depends
    with tempfile.TemporaryDirectory() as top, Laid(top):
        root = _tree(top, 'depends-fake>=1\n', '# reads requirements.txt, checks depends-tool and Depends-Other.exe\n')
        modules, programs, unparsed = depends.told(depends.sources(root))
        clean, counted = depends.faults(root)
    report.check('a tree read: another\'s modules by a statement - a nested one too -, by a name and in a '
                 'notebook\'s code; its programs',
                 modules == {'depends_fake_mod': {'host/script.py', 'host/own/deep.py', 'book.ipynb'},
                             'depends_never_mod': {'host/script.py'}}
                 and programs == {'depends-tool': {'host/script.py'}, 'depends-other': {'host/script.py'}}
                 and unparsed == [], '%s %s %s' % (modules, programs, unparsed))
    report.check('all written and named: no fault, a module no distribution here holds said and not judged',
                 clean == [] and 'not here, not judged: depends_never_mod' in counted, '%s | %s' % (clean, counted))
    with tempfile.TemporaryDirectory() as top, Laid(top):
        found, _counted = depends.faults(_tree(top, '', '# nothing of it\n', more='depends-fake\n# of no setup\n'))
        short, _counted = depends.faults(_tree(os.path.join(top, 'other'), '# none\n', 'requirements.txt depends-tool\n'))
    report.check('a requirements file no setup reads, programs it never names: each a fault, the module written',
                 len(found) == 4 and found[0].startswith('host/requirements-more.txt')
                 and found[1].startswith('host/requirements.txt') and found[2].startswith('depends-other (host/script.py)')
                 and found[3].startswith('depends-tool (host/script.py)'), found)
    report.check('a module in no requirements file: a fault that names its distribution and its files',
                 len(short) == 2 and short[0].startswith('depends_fake_mod (book.ipynb and 2 more) comes with depends-fake')
                 and short[1].startswith('depends-other'), short)


def test_the_tree_writes_what_it_asks(report):
    """The tree as it stands: nothing a new machine would lack unwritten."""
    from tools.dev import depends
    found, counted = depends.faults()
    report.check('the tree: every module in a requirements file, each of those read by setup, every program named '
                 'there', found == [], '; '.join(found) or counted)


def test_a_commit_removes_recordings_older_than_two_days(report):
    """`pre_commit.purged` on a folder laid here: each recording last written over two days ago (KEPT_S), in it and
    in a folder of it, removed, and a folder it left empty with it; one written since kept, and its folder."""
    import shutil
    import time
    from tools.dev import pre_commit
    folder, now = tempfile.mkdtemp(), time.time()
    for sub in ('old', 'mixed'):
        os.mkdir(os.path.join(folder, sub))
    days = {'page.csv': 3.0, 'gate.jsonl': 1.0, os.path.join('old', 'gate.jsonl'): 2.5,
            os.path.join('mixed', 'old.csv'): 9.0, os.path.join('mixed', 'new.csv'): 0.1}     # since last written
    for name, d in days.items():
        with open(os.path.join(folder, name), 'w', encoding='utf-8') as f:
            f.write('{}\n')
        os.utime(os.path.join(folder, name), (now - d * 86400.0, now - d * 86400.0))
    got = pre_commit.purged(folder, now=now)
    left = sorted(os.path.relpath(os.path.join(r, n), folder) for r, _d, fs in os.walk(folder) for n in fs)
    subs = sorted(d for d in os.listdir(folder) if os.path.isdir(os.path.join(folder, d)))
    shutil.rmtree(folder, ignore_errors=True)
    report.check('the three over two days old removed, the two newer kept, the folder they emptied gone',
                 got == (3, []) and left == sorted(['gate.jsonl', os.path.join('mixed', 'new.csv')])
                 and subs == ['mixed'] and pre_commit.KEPT_S == 2 * 24 * 3600.0, (got, left, subs))


def test_leak_audit_probes_and_markers(report):
    """`tools.dev.leak_audit` measures Python handle/memory deltas cleanly and handles debug-only `pytest-leaks`."""
    from tools.dev import leak_audit
    res = leak_audit.probe_callable(lambda: [0] * 64, warmup=2, cycles=5)
    report.check('leak_audit.probe_callable reports zero handle, thread, child, and ResourceWarning drift on pure work',
                 res['handles_diff'] == 0 and res['threads_diff'] == 0 and res['children_diff'] == 0
                 and not res['resource_warnings'], res)
    pl = leak_audit.check_pytest_leaks()
    report.check('leak_audit.check_pytest_leaks reports mode cleanly with or without a debug Python build',
                 pl['mode'] in ('pytest-leaks', 'unavailable') and pl['returncode'] == 0, pl)


def test_hang_audit_static_lockdep_and_watchdog(report):
    """`tools.dev.hang_audit` and `hang_static` detect lock-order cycles, self-deadlocks, and spins."""
    import threading
    from tools.dev import hang_audit, hang_static
    with tempfile.TemporaryDirectory() as top:
        bad_py = os.path.join(top, 'bad.py')
        _written(bad_py,
                 'import subprocess\n'
                 'def f(a_lock, b_lock):\n'
                 '    with a_lock:\n'
                 '        with b_lock:\n'
                 '            pass\n'
                 '    with b_lock:\n'
                 '        with a_lock:\n'
                 '            pass\n'
                 '    p = subprocess.Popen(["x"], stdout=subprocess.PIPE)\n'
                 '    p.wait()\n')
        py_hits = hang_static.check_py_static([bad_py])
        rules = {h['rule'] for h in py_hits}
        loops_py = os.path.join(top, 'loops.py')
        _written(loops_py,
                 'import os\n'
                 'def spin():\n'
                 '    while True:\n'
                 '        pass\n'
                 'def watch():\n'
                 '    while True:\n'
                 '        os._exit(3)\n')
        spun = [h['line'] for h in hang_static.check_py_static([loops_py]) if h['rule'] == 'PY_WHILE_TRUE_NO_EXIT']
        bad_c = os.path.join(top, 'bad.c')
        _written(bad_c, 'void f(unsigned n) { for (unsigned i = n; i >= 0; i--) {} }\n')
        c_rep = hang_static.check_c_static([bad_c], run_cppcheck=False)
        c_rules = {h['rule'] for h in c_rep['findings']}
    report.check('hang_static catches static AB-BA lock cycle, Popen+PIPE+wait, and unsigned >= 0 C loop',
                 'PY_LOCK_ORDER_CYCLE' in rules and 'PY_POPEN_PIPE_WAIT' in rules
                 and 'C_UNSIGNED_GE_ZERO' in c_rules, (rules, c_rules))
    report.check('hang_static flags a while True loop without exit, not one its process ends (os._exit)',
                 spun == [3], spun)
    waits = ('def served(go, done, sem, rig):\n'
             '    go.acquire()\n'
             '    while not sem.acquire(timeout=0.25):\n'
             '        pass\n'
             '    rig.acquire()\n'
             '    done.release()\n'
             'class Told:\n'
             '    def acquire(self):\n'
             '        self.lock.acquire()\n')
    staged = [(h['rule'], h['line']) for h in hang_static.staged_hits([('host/served.py', waits)])]
    report.check("the pre-commit's rules on a staged text: a bare acquire with no timeout, not a bounded one, a rig's or a lock's own",
                 staged == [('PY_MANUAL_LOCK_ACQUIRE', 2)], staged)
    with hang_audit.lockdep_guard(strict=False) as dep:
        la, lb = threading.Lock(), threading.Lock()
        with la:
            with lb:
                pass
        with lb:
            with la:
                pass
    dep_rules = {f['rule'] for f in dep.findings}
    report.check('Lockdep detects runtime AB-BA lock-order inversion without requiring a live deadlock',
                 'LOCK_ORDER_CYCLE' in dep_rules, dep.findings)
    spin = hang_audit.watch_command([sys.executable, '-c', 'x = 0\nwhile True:\n    x += 1\n'],
                                    timeout_s=0.4, sample_s=0.15)
    report.check('watch_command terminates a spinning process and classifies it as non-ok',
                 spin['status'] in ('INFINITE_LOOP_OR_SPIN', 'STALLED_MIXED', 'DEADLOCK_OR_WAIT'),
                 spin.get('summary'))
    with tempfile.TemporaryDirectory() as top:
        ok_py = os.path.join(top, 'test_ok.py')
        _written(ok_py, 'def test_fast():\n    assert 1 + 1 == 2\n')
        pt = hang_audit.check_pytest_timeout(suite=ok_py, timeout_s=10.0)
    report.check('check_pytest_timeout reports cleanly with or without pytest-timeout installed',
                 pt['mode'] in ('pytest-timeout', 'unavailable') and pt['returncode'] == 0, pt)


def test_the_hot_loops_rules_bite_and_the_tree_stands(report):
    """`tools.dev.hot_static`, the pre-commit's: a branch, a loop, a thread, a held interpreter in a staged text
    are each a hit, a part's C called with the interpreter let go is none; the tree as it stands holds none."""
    from tools.dev import hot_static
    call = 'r = ((part_i)(uintptr_t)fn)(a);\n'
    staged = [(h['rule'], h['path'].rsplit('/', 1)[-1], h['line']) for h in hot_static.staged_hits([
        ('host/machine/law/latent.py', 'x = 1 if y else 2\nfor k in z:\n    pass\n'),
        ('host/machine/senses/observer.py', 'import threading\nt = threading.Thread(target=f)\n'),
        ('host/tools/cores/wbc.py', 'import ctypes\nlib = ctypes.PyDLL(p)\n'),
        ('host/tools/cores/quick_x.c', call + 'Py_BEGIN_ALLOW_THREADS\n' + call + 'Py_END_ALLOW_THREADS\n'),
        ('host/terminal/menu.py', 'import threading\nt = threading.Thread(target=f) if a else None\n')])]
    report.check("the hot loop's rules bite: a branch, a loop, a thread, a held interpreter - and none off the loop",
                 staged == [('HOT_BRANCH', 'latent.py', 1), ('HOT_LOOP_OR_DICT', 'latent.py', 2),
                            ('HOT_THREAD', 'observer.py', 2), ('HOT_GIL', 'quick_x.c', 1), ('HOT_GIL', 'wbc.py', 2)],
                 staged)
    hits, texts = hot_static.tree_hits()
    report.check("the tree stands under the hot loop's rules", not hits and texts > 100,
                 '; '.join('%s %s:%d' % (h['rule'], h['path'], h['line']) for h in hits[:6]) or '%d texts' % texts)


def test_an_it_the_terminal_shows_stops_the_commit(report):
    """`tools.dev.named.finds`, the pre-commit's: an it in a string the terminal shows is a hit, one a quote closes
    straight after the word too, and so is a sentence opening on It anywhere; a shown file's docstring and comment,
    and a tool's string, are none."""
    from tools.dev import named
    page = ('def f():\n    """The page, it."""\n    # its comment\n    told(0.6, \'BOARD 1 OF 4 ON ITS BUS\')\n'
            "    raise E('the next open loads it')\n")
    opens, said = named.finds([('host/terminal/page.py', page), ('host/tools/dev/tool.py', "say('on its bus')\n"),
                               ('host/tools/dev/told.py', 'x = 1\n"""It opens here."""\n')])
    report.check("a shown string's ITS and closing it are hits, a sentence opening on It too; a docstring, a comment "
                 "and a tool's string none", [(p, n) for p, n, _w in opens] == [('host/tools/dev/told.py', 2)]
                 and said == [('host/terminal/page.py', 4, 'ITS'), ('host/terminal/page.py', 5, 'it')], (opens, said))


def test_a_string_declared_twice_stops_the_commit(report):
    """`tools.dev.once`, the pre-commit's: a module-level string another module declares is a hit, an escape spelled
    another way too; the name imported, a character alone, none. The tree declares each once, APART's pairs aside,
    and each of those still declared where APART says."""
    from tools.dev import once
    told = once.finds([('host/tools/dev/x.py', "LINK = 'COM4'\nR, G = '\\033[0m', '-'\n"),
                       ('host/tools/dev/y.py', 'from machine.rig.links import PORT\nAPI = PORT\nX: str = "-"\n')])
    report.check("a declared port and an escape spelled apart are hits; an imported name and a glyph none",
                 [(p, n, name) for p, n, name, _l, _t in told] == [('host/tools/dev/x.py', 1, 'LINK'),
                                                                   ('host/tools/dev/x.py', 2, 'R')], told)
    texts = once.read()
    twice = once.twice(texts)
    report.check('no string constant is declared by two modules (tools/dev/once.py)', not twice, twice[:4])
    stale = [literal for literal, (paths, _why) in once.APART.items()
             if not all(literal in {d[0] for d in once.declared(texts.get(p, ''))} for p in paths)]
    report.check('each of APART still declared by the modules it names', not stale, stale)


ROSTER = (test_a_requirement_is_asked_by_the_name_it_writes, test_the_lock_pins_what_is_asked,
          test_windows_linux_and_ci_run_the_same_modules, test_a_module_s_distribution_is_written,
          test_the_tree_writes_what_it_asks, test_a_commit_removes_recordings_older_than_two_days,
          test_leak_audit_probes_and_markers, test_hang_audit_static_lockdep_and_watchdog,
          test_core_audit_leaks_deadlocks_and_regressor, test_round2_audit_c11_bounds_comm_and_cleanup,
          test_round3_audit_c11_ipc_caches_and_nan, test_round4_audit_leaks_bounds_and_failsafes,
          test_round5_audit_leaks_ui_c11_and_firmware, test_round6_audit_glue_bounds,
          test_round6_glue, test_round6_pools, test_round6_procs, test_round6_raster, test_round7_c,
          test_round7_py, test_the_hot_loops_rules_bite_and_the_tree_stands,
          test_an_it_the_terminal_shows_stops_the_commit, test_a_string_declared_twice_stops_the_commit,
          test_the_ledger_holds_the_machines_commit,
          test_misra_rows, test_typed_rows, test_hooks_rules, test_magic_rules, test_function_measures,
          test_a_file_outside_the_tree_is_named_whole, test_a_red_end_says_so, test_dependencies_stay_quiet)


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped' % (report.passed, report.failed, report.skipped))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
