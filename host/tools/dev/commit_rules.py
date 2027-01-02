"""The rules a commit is held to, on its texts and on what it adds to the tree.

    code = commit_rules.texts(items)                 # (path, tokens, text) each, as staged: 1 where one bites
    asked = commit_rules.asked(pool)                 # the rules that read two whole trees, beside the rest
    code = commit_rules.settled(asked)               # ... and what they say

tools/dev/pre_commit.py runs them; tools/dev/incoming.py holds what a pull brings in to the same.
"""
import ast
import os

from tools.dev import (
    arity, commit_strict, doc_names, enrolled, fused, hang_static, hot_numpy, hot_static, leak_static, machines, magic_static,
    measured, memory_static, module_names, named, once, schemes, signed, solver_first, stepped, suite_names, token_budget, wire_map,
)
from tools.dev.host_map import brief

#: How to take a file of each kind under the budget.
SPLIT = {
    'tests': 'split it by subject: python tools/dev/split_suite.py plan.json - its tests into '
             'files, its helpers where they are used',
    '.py': 'move a subject to its own module, every user repointed (no shim)',
    '.c': 'move a step and its state to their own file, the header its API',
    '.h': 'move a subject\'s structs and prototypes to their own header',
    '.md': 'keep what holds now, one line a finding; move a subject to its own page',
}


#: The lines a rule prints at most: a screen's worth, the first of them enough to find the rest by.
TOLD = 30


def listed(why, lines):
    """1 where there are `lines`, printed under `why`."""
    if lines:
        print('pre-commit: %s:' % why)
    for line in lines[:TOLD]:
        print('  ' + line)
    if len(lines) > TOLD:
        print('  ... and %d more' % (len(lines) - TOLD))
    return int(bool(lines))


def told(hits, why):
    """1 where there are `hits`, each printed with its place under `why`."""
    return listed(why, ['[%s] %s:%d %s' % (h['rule'], h['path'], h['line'], h['detail']) for h in hits])


def how(path):
    """The way to split `path`."""
    if '/tests/' in '/' + path:
        return SPLIT['tests']
    return SPLIT.get(os.path.splitext(path)[1], SPLIT['.py'])


def long_brief(text):
    """Whether a staged module's docstring opens on a sentence past test_structure's brief (`host_map.brief`):
    held at the commit, not three runners' jobs later."""
    try:
        doc = ast.get_docstring(ast.parse(text))
    except SyntaxError:
        return False
    return bool(doc) and brief(doc).endswith('...')


def _briefs(items):
    return listed('a module opens on a brief past one line of 100 - say it shorter (tools/dev/host_map.py)', [
        p for p, _t, text in items if p.startswith('host/') and p.endswith('.py') and long_brief(text)])


def _english(items):
    return listed('non-English text found (English only in code and docs)', [
        fault for p, _t, text in items for fault in token_budget.english_text_faults(p, text)])


def budget(items):
    """1 where a file of `items`, (path, tokens, text) each, is past what a model reads whole."""
    caps = [(p, t, token_budget.HEAVY.get(p, token_budget.BUDGET)) for p, t, _text in items]
    return listed('a file past what a model reads whole - split it into files before committing, never by shortening '
                  'its wording or comments', [
        '%s  %.1f k tokens of %.1f k: %s' % (p, t / 1e3, cap / 1e3, how(p)) for p, t, cap in caps if t > cap])


def _waits(items):
    return told(hang_static.staged_hits((p, text) for p, _t, text in items),
                'a wait that can last for ever - bound it, or hold it by with or try/finally '
                '(tools/dev/hang_audit.py static-py, static-c)')


def _hot(items):
    return told(hot_static.staged_hits((p, text) for p, _t, text in items) + hot_static.simd([p for p, _t, _x in items]),
                "the hot loop's rules broken - no branch, loop or dict in the law, no thread beside it, no held "
                'interpreter, no SIMD loop lost (tools/dev/hot_static.py)')


def _leaks(items):
    leaked, apart = leak_static.past(leak_static.staged_hits((p, text) for p, _t, text in items))
    if apart and not leaked:
        print("pre-commit: %d leak hits within their files' rows (leak_static.APART), told" % len(apart))
    return told(leaked, 'a handle, process, folder or thread let go, a queue unbounded or a glue reference made over an '
                        'error - hold it by with or try/finally, bound it (tools/dev/leak_static.py)')


def _named(items):
    opens, said = named.finds((p, text) for p, _t, text in items)
    return listed('a sentence opens on It or Its, or an it stands where the thing is named - name the thing '
                  '(tools/dev/named.py, CLAUDE.md rule 8)',
                  ['%s:%d %s' % row for row in opens] + ['%s:%d "%s"' % row for row in said])


def _persons(items):
    return listed('a machine told as a person - name it by its noun (tools/dev/named.py)',
                  ['%s:%d "%s"' % row for row in named.persons((p, text) for p, _t, text in items)])


def _signed(items):
    return listed('a line that says who made it - no trailer, author or copyright (tools/dev/signed.py)',
                  ['%s:%d %s' % row for row in signed.finds((p, text) for p, _t, text in items)])


def _once(items):
    again = once.finds((p, text) for p, _t, text in items)
    return listed('a string constant another module declares - import the name from the module owning the meaning '
                  '(tools/dev/once.py)', ['%s:%d %s = %r, as %s' % row for row in again])


def _arity(items):
    return listed("a C function declared to ctypes with another count of arguments than its C takes - Apple's arm64 "
                  'reads the ones past the declared as variadic (tools/dev/arity.py)',
                  ['%s:%d %s declares %d, its C takes %d' % row
                   for row in arity.staged_hits((p, text) for p, _t, text in items)])


def _sown(items):
    return listed("a generator's own uniform, whose bits part on macOS - draw it with machine.sown.uniform(rng, "
                  'low, high, size) (tools/dev/fused.py)',
                  ['%s:%d %s.uniform' % row for row in fused.finds((p, text) for p, _t, text in items)])


def _stepped(items):
    return listed('a clock that steps 15.6 ms on Windows before Python 3.13 where a safety or stability decision rests '
                  'on time - measure the interval with time.perf_counter (tools/dev/stepped.py)',
                  ['%s:%d time.%s' % row for p, _t, text in items for row in stepped.found(p, text)])


def _held(items):
    return listed("a pool whose workers nothing holds, or a solver that asks no cap - share work out by background.pooled, ask "
                  'background.held or background.capped before a mesh, a grid or a field is laid, background.guarded(gb, alone=True) in a drawing tool (tools/dev/memory_static.py)',
                  ['%s:%d %s' % row for row in memory_static.finds((p, text) for p, _t, text in items)])


def _solved(items):
    unchecked = [(p, solver_first.brought(text)) for p, _t, text in items
                 if p.startswith(memory_static.FOLDERS) and p.endswith('.py') and os.path.basename(p) not in solver_first.APART]
    return listed('a solver brought in with no check of its mesh before it - no finite elements on a mesh that has not been validated: solve through '
                  'topo_solve.moved or shells.Frame, or call tools.render.mesh_checked before a matrix is laid (tools/dev/solver_first.py)',
                  ['%s: %s' % row for row in unchecked if row[1]])


def _suites(items):
    bare = ['%s:%d %r' % row for row in suite_names.finds((p, text) for p, _t, text in items)]
    laid = any(p.startswith(suite_names.LAYS) for p, _t, _x in items) and suite_names.stale()
    return listed("a suite's file named bare, or suites_named.py stale - import the name of tools.dev.suites_named, "
                  'laid by tools/dev/suite_names.py --write', bare + ['host/tools/dev/suites_named.py stale'] * laid)


def _schemes(items):
    return listed("a board URL's scheme spelt bare - read EMULATOR_URL, NATIVE_URL of machine.rig.links "
                  '(tools/dev/schemes.py)', ['%s:%d %r' % row for row in schemes.finds((p, x) for p, _t, x in items)])


def _wire(items):
    return told(wire_map.staged_hits([p for p, _t, _x in items]),
                'the wire moved against its kept maps - a MINOR only appends and is numbered, a break moves the '
                'MAJOR (docs/PROTOCOL_VERSIONS.md, tools/dev/wire_map.py)')


def _walked(items):
    return told(machines.staged_hits([(p, text) for p, _t, text in items]),
                'an object that keeps where it stands in flags that can disagree - give it one value for where it stands, or '
                'tell it every word in every state (tests/walked_kit.py) and name that kit in tools/dev/machines_rows.py '
                '(docs/findings/states.md, tools/dev/machines.py)')


def _syntax(items):
    return listed('a staged Python file has a syntax error - fix the syntax before committing (tools/dev/commit_strict.py)',
                  commit_strict.syntax_faults(items))


def _markers(items):
    return listed('merge conflict markers or leftover debugger calls found - remove them before committing '
                  '(tools/dev/commit_strict.py)', commit_strict.marker_faults(items))


def _target_briefs(items):
    return listed('a target firmware file does not open on a one-line brief <= 100 chars - write `/** name - brief */` '
                  '(tools/dev/target_map.py)', commit_strict.target_brief_faults(items))


def _emulation(items):
    return listed('a target firmware file queries a host or emulator macro - keep emulation transparent '
                  '(tools/dev/commit_strict.py)', commit_strict.emulation_faults(items))


def _weak(items):
    return listed('an own C source defines a weak symbol - list one source per function in the build instead '
                  '(tools/dev/commit_strict.py)', commit_strict.weak_faults(items))


def _notebooks(items):
    return listed('a staged notebook carries errors, stderr output, or widgets - re-run clean before committing '
                  '(tools/dev/commit_strict.py)', commit_strict.notebook_faults(items))


#: The rules on how a text is written and how long it is; they and the rest on the staged texts, in the order told.
SAID = (_briefs, _english, budget, _named, _persons, _signed)
TEXTS = (*SAID, _syntax, _markers, _target_briefs, _emulation, _weak, _notebooks, _once, _suites, _schemes, _waits, _hot,
         _leaks, _held, _solved, _sown, _stepped, _arity, _wire, _walked)
#: The rules on what the index adds to its commit, each with what to do where one bites.
TREES = (
    (hot_numpy.staged_hits, 'array work the interpreter runs in a loop - write it in its C core, or have it compiled by '
                            'tools.cores.bodied (tools/dev/hot_numpy.py)'),
    (magic_static.staged_hits, "a value no definition states - a spec's (.toml) or the meta-compiler's where hardware or a "
                               "build says it, else a constant named at the module's top, its unit and reason in a comment; "
                               'a code told apart by a bare number, its name where the codes are laid '
                               '(docs/CONSTANTS.md, tools/dev/magic_static.py)'),
    (measured.staged_hits, 'a function past an aerospace limit, an `if` inside an `if` (FN_NESTED) or a state machine hidden in '
                           'branches (FN_MOVES) - leave early, join the conditions, reckon the value or the next state in '
                           'one place, lay the machine as a switch, a match or a table; split it into functions, never by '
                           'joining lines or shortening comments; or say at its line what that cost, timed '
                           '(docs/MISRA.md, tools/dev/measured.py)'),
    (module_names.staged_hits, 'a name read of a module that no longer holds it - read it where it lives now '
                               '(tools/dev/module_names.py)'),
    (doc_names.staged_hits, "a page telling of a module's name the module no longer holds - name it where it lives "
                            'now, or say what the code does now (tools/dev/doc_names.py)'),
    (enrolled.staged_hits, 'a suite added or the suites\' tables changed, and a tier no longer holds what its suite '
                           'says - name the suite where the tiers are laid (tools/dev/enrolled.py)'))


def texts(items, rules=TEXTS):
    """1 where one of `rules` bites on `items`, (path, tokens, text) each: every rule told."""
    return max([rule(items) for rule in rules])


def asked(pool):
    """TREES' rules begun on `pool`."""
    return [(pool.submit(rule), why) for rule, why in TREES]


def settled(begun):
    """1 where one of `asked`'s rules bites: every rule told."""
    return max([told(future.result(), why) for future, why in begun])
