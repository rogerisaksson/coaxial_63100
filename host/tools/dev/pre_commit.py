#!/usr/bin/env python3
"""The pre-commit hook: a file past the token budget, or setup.ps1 broken on a new machine, stops it.

.githooks/pre-commit runs it; setup.ps1 points git at .githooks.

    python tools/dev/pre_commit.py         # what `git commit` runs; 1 stops it

The staged text is judged, not the working tree's: a file over tools/dev/token_budget.BUDGET,
or one of its HEAVY grown past its cap, is named with the way to split it; a staged Python or C
text that waits with no end - a bare `.acquire()`, a lock-order cycle, a pipe never read, a loop
with no exit (tools/dev/hang_static.py's rules on the staged texts) - stops it too, and so does
one that breaks the hot loop's rules: a branch, a loop or a dict in the law, a thread beside it, a
held interpreter, a vectorised loop lost, a search or a wait in its functions (tools/dev/hot_static.py); so does a
commit that adds numpy the interpreter runs in a loop, where C should (tools/dev/hot_numpy.py), or a number, a file's
name or an address no spec and no named constant states (tools/dev/magic_static.py); and so does one that lets a handle, a process, a folder or a thread go, leaves a queue of long-running code unbounded,
or makes a glue reference over another's pending error, past its file's row (tools/dev/leak_static.py, the forks
with hang_static); and so does a sentence opening on
It or Its, or an it where the thing is named - a string the terminal shows, the loader's prose
(tools/dev/named.py, CLAUDE.md rule 8); so does own C past its MISRA C:2012 row, a source cppcheck
could not read whole or the table's row raised (tools/dev/misra.py, a row lowered staged), and own Python past its
row of pyright strict's errors of a wrong program (tools/dev/typed.py, read beside the rest); setup.ps1 -Check
runs as staged (STAGED checked out apart) on two new machines at once (machines()): its stderr,
a traceback, a failed line, an exit past 1 or no summary is a fault. Only a new machine meets
the paths without host/'s packages: two tracebacks stood there unseen. What the staged tree asks
of a new machine and writes nowhere stops it too (tools/dev/depends.py: a module in no
requirements file, a requirements file setup never reads, a program setup never names), read
while setup runs. README.md is laid out of docs/README.src.md and that tree (tools/dev/readme.py)
and staged where it is behind, so a commit carries the README its tree says; one that names what
the tree does not hold stops it. What GitHub's last host run left red is laid at the head of
suites_failed.FAILED_FIRST and staged too (tools/dev/ci.py): a run here leads with it. A tree no whole relay
ran, or one whose relay is redder than that run, is told - it can break on CI -, never stopped
(tools/dev/verified.py; `run_tests.py --verify` lays the relays). Once the rest passes,
every recording (introspect.RECORDINGS) last written more than two days ago is removed (purged(), KEPT_S); one a
writer holds open is kept and named.
"""
import contextlib
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from machine.process.introspect import RECORDINGS
from tools import REPO
from tools.dev import (blobs, ci, depends, hang_static, hot_numpy, hot_static, leak_static, magic_static, misra, named,
                       readme, stacked, token_budget, typed)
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


def _git(*args):
    return subprocess.run(['git'] + list(args), capture_output=True, text=True,
                          encoding='utf-8', errors='replace').stdout


def staged():
    """(path, tokens, text) of every staged file the budget reads, as staged."""
    for path in _git('diff', '--cached', '--name-only', '--diff-filter=ACMR').splitlines():
        if path.endswith(token_budget.EXTENSIONS) and not any(
                part.lower() in token_budget.SKIP for part in path.split('/')[:-1]):
            text = _git('show', ':' + path)
            if token_budget.GENERATED in text.split('\n', 1)[0]:
                continue
            yield path, len(text) / 4.0, text


def how(path):
    """The way to split `path`."""
    if '/tests/' in '/' + path:
        return SPLIT['tests']
    return SPLIT.get(os.path.splitext(path)[1], SPLIT['.py'])


#: setup.ps1 as the hook runs it, report only; what it and depends read and run, as staged; its time, s.
SETUP = ('powershell', '-NoProfile', '-ExecutionPolicy', 'Bypass', '-File')
STAGED, SETUP_S = ('setup.ps1', 'setup', '.github', 'host', 'env.ps1', 'docs/*.md'), 180

#: A PATH entry holding one of these hands setup a python: gone from both machines, as is every
#: entry under the real LOCALAPPDATA (a new machine has nothing installed per user).
PYTHONS = tuple(n + e for n in ('python', 'python3', 'py')
                for e in os.environ.get('PATHEXT', '.EXE').lower().split(';') + ['.ps1'] if e)


def gate():
    """[(major, minor)] CI runs host/ on - gate.yml's workflow job's PYTHONS -, read as setup.ps1's Get-PythonGate reads
    them."""
    with open(os.path.join(REPO, '.github', 'workflows', ci.WORKFLOW), encoding='utf-8') as f:
        m = re.search(r"PYTHONS:.*?'([\d. ]+)'", f.read())     # the workflow job's one stated default
    return sorted(tuple(map(int, v.split('.'))) for v in re.findall(r'\d+\.\d+', m[1] if m else ''))


def machines(scratch):
    """(name, the line its report must hold, environment) of each new machine setup meets.

    No python on PATH and an empty LOCALAPPDATA; a bare venv alone on PATH - python, none of
    host/'s packages, refused where this python is not one CI runs. A machine set up runs
    setup's other paths whenever setup runs; this one's took 12.8 s, 9.1 of them the host
    suite.
    """
    bare = os.path.join(scratch, 'bare')
    subprocess.run([sys.executable, '-m', 'venv', '--without-pip', bare], check=True)
    empty = os.path.join(scratch, 'localappdata')
    os.mkdir(empty)
    local = os.path.normcase(os.environ.get('LOCALAPPDATA', '?')) + os.sep
    none = [d for d in os.environ['PATH'].split(os.pathsep) if d
            and not os.path.normcase(d).startswith(local)
            and not any(os.path.lexists(os.path.join(d, p)) for p in PYTHONS)]
    ci = gate()
    taken = bool(ci) and ci[0] <= sys.version_info[:2] <= ci[-1]
    return [
        ('no python', '  missing python ',
         dict(os.environ, PATH=os.pathsep.join(none), LOCALAPPDATA=empty)),
        ('a bare python', '  missing requirements ' if taken else '  missing python ',
         dict(os.environ, PATH=os.pathsep.join([os.path.join(bare, 'Scripts')] + none),
              LOCALAPPDATA=empty)),
    ]


def staged_tree(scratch):
    """STAGED checked out as staged under `scratch`: the root setup.ps1 runs from."""
    tree = os.path.join(scratch, 'tree')
    paths = subprocess.run(['git', 'ls-files', '-z', '--'] + list(STAGED), cwd=REPO,
                           capture_output=True, check=True).stdout
    subprocess.run(['git', 'checkout-index', '-z', '--stdin',
                    '--prefix=' + tree.replace(os.sep, '/') + '/'],
                   input=paths, cwd=REPO, capture_output=True, check=True)
    return tree


def _close_setup_pipes(run):
    """Close `run`'s pipes and wait briefly so orphaned children cannot hang setup checks."""
    for pipe in (run.stdout, run.stderr):
        if pipe is not None:
            try:
                pipe.close()
            except OSError:
                pass
    try:
        run.wait(timeout=2.0)
    except (OSError, subprocess.TimeoutExpired):
        pass


def _setup(tree, env):
    """One setup.ps1 -Check from `tree`: past SETUP_S its whole process tree is killed - a
    child still holding the pipes kept `subprocess.run`'s timeout from ever ending."""
    run = subprocess.Popen(SETUP + (os.path.join(tree, 'setup.ps1'), '-Check'), env=env, cwd=tree,
                           stdout=subprocess.PIPE, stderr=subprocess.PIPE, encoding='oem',
                           errors='replace', creationflags=subprocess.CREATE_NO_WINDOW)
    try:
        out, err = run.communicate(timeout=SETUP_S)
    except subprocess.TimeoutExpired:
        subprocess.run(['taskkill', '/F', '/T', '/PID', str(run.pid)], capture_output=True)
        try:
            out, err = run.communicate(timeout=5.0)
        except subprocess.TimeoutExpired:
            _close_setup_pipes(run)
            out, err = '', ''
        err += 'did not finish in %d s' % SETUP_S
    except BaseException:
        subprocess.run(['taskkill', '/F', '/T', '/PID', str(run.pid)], capture_output=True)
        _close_setup_pipes(run)
        raise
    return subprocess.CompletedProcess(run.args, run.returncode, out, err)


def faults(name, must, run):
    """What in one run says setup is broken, not that the machine is unfinished."""
    out = run.stdout.splitlines()
    found = ['stderr: ' + line for line in run.stderr.splitlines() if line.strip()][:12]
    found += [line.strip() for line in out if line.startswith('  failed ')]
    if any('Traceback (most recent call last)' in line for line in out):
        found.append('a traceback in its report')
    if run.returncode not in (0, 1):
        found.append('exit %d' % run.returncode)
    if not any(line.startswith('-- next ') for line in out):
        found.append('stopped before its summary: ' + ' | '.join(out[-3:]))
    if must and not any(line.startswith(must) for line in out):
        found.append('no "%s" line: setup did not meet %s' % (must.strip(), name))
    return ['%s: %s' % (name, f) for f in found]


def staged_texts():
    """[(path, text)] of every python file and notebook as staged, read off git's index in one pass (0.3 s),
    no file laid: a tree just checked out is read at half the pace (9.3 s against 4.5)."""
    listed = blobs.listed(None, ('.py', '.ipynb'), '.')
    held = blobs.texts(listed.values())
    return [(path, held[blob]) for path, blob in listed.items()]


def checked():
    """(setup's faults, their s, the staged tree's needs unwritten, what depends counted): setup.ps1 -Check on
    each of machines() at once - none, 0 s, where no powershell is - while depends reads the staged tree."""
    t = time.perf_counter()
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as scratch:
        tree = staged_tree(scratch)
        runs = machines(scratch) if os.name == 'nt' and shutil.which('powershell') else []
        with ThreadPoolExecutor(len(runs) + 2) as pool:
            going, asking = [pool.submit(_setup, tree, r[2]) for r in runs], pool.submit(ci.asked)
            needs, counted = depends.faults(tree, staged_texts())
            laid, unheld = readme.made(readme.Tree(tree, _git('ls-files').split('\n')))
            done, red = [g.result() for g in going], asking.result()
    return ([f for r, d in zip(runs, done) for f in faults(r[0], r[1], d)],
            time.perf_counter() - t if runs else 0.0, needs, counted, laid, unheld, red)


def held(path, laid):
    """A file of the tree held to what this commit's tree says it is, `laid(what is staged) -> its text`:
    (whether it was laid, why the commit stops). Staged as that: neither. Else the working copy, where it is
    what is staged, is written and staged - the commit carries it; where it has edits of its own they are
    not written over."""
    staged = subprocess.run(['git', 'show', ':' + path], cwd=REPO, capture_output=True).stdout
    text = laid(staged.decode('utf-8', 'replace'))
    if staged.decode('utf-8', 'replace') == text:
        return False, ''
    full = os.path.join(REPO, *path.split('/'))
    with open(full, 'rb') as f:
        have = f.read()
    if have.replace(b'\r\n', b'\n') != staged.replace(b'\r\n', b'\n'):
        return False, '%s is laid by this hook and holds edits of its own here, unstaged: stage them or take them back' % path
    with open(full, 'w', encoding='utf-8', newline='\n') as f:
        f.write(text)
    subprocess.run(['git', 'add', path], cwd=REPO, capture_output=True, check=True)
    return True, ''


#: How long a recording is kept after it was last written, s - two days, the user's word: removed at the commit after
#: one made at the commit before it, a run recorded and looked into the next morning was gone.
KEPT_S = 2 * 24 * 3600.0


def purged(folder=RECORDINGS, now=None, kept_s=KEPT_S):
    """Every recording under `folder` last written over `kept_s` before `now` (this moment) removed, its folders left
    empty removed, `folder` kept: (how many, those a writer holds open - kept, relative to `folder`)."""
    now = time.time() if now is None else now
    gone, kept = 0, []
    for root, dirs, files in os.walk(folder, topdown=False):
        for name in files:
            path = os.path.join(root, name)
            try:
                if now - os.path.getmtime(path) <= kept_s:
                    continue
            except OSError:          # gone since the walk read it
                continue
            try:
                os.remove(path)
                gone += 1
            except OSError:
                kept.append(os.path.relpath(path, folder))
        for name in dirs:
            with contextlib.suppress(OSError):
                os.rmdir(os.path.join(root, name))
    return gone, kept


def long_brief(text):
    """Whether a staged module's docstring opens on a sentence past test_structure's brief (`host_map.brief`):
    held at the commit, not three runners' jobs later."""
    import ast
    try:
        doc = ast.get_docstring(ast.parse(text))
    except SyntaxError:
        return False
    return bool(doc) and brief(doc).endswith('...')


def rows_of(tool):
    """(faults, the table laid anew or None) of the staged changes under a ratchet `tool` - tools/dev/misra.py's
    rows for own C, typed.py's for own Python: read only, so it runs beside the rest."""
    return tool.staged(_git('diff', '--cached', '--name-status', '-M').splitlines(), _git('show', ':' + tool.REL),
                       _git('show', 'HEAD:' + tool.REL))


def rows_held(tool, name, told):
    """1 where the staged files hold more of a `name` rule than their rows (`told`: rows_of), a source not read
    whole, or the table raised a row; a row the code lowered is laid and staged."""
    faults, lowered = told
    if faults:
        print('pre-commit: %s past a row - fix the code, never the table (tools/dev/%s.py --show RULE --path FILE):'
              % (name, tool.__name__.rsplit('.', 1)[-1]))
        for fault in faults[:30]:
            print('  ' + fault)
        return 1
    done, why = held(tool.REL, lambda _staged: lowered) if lowered else (False, '')
    if why or done:
        print('pre-commit: ' + (why or "%s's rows lowered where the code fell, and staged" % name))
    return 1 if why else 0


#: The hits a rule prints at most: a screen's worth, the first of them enough to find the rest by.
TOLD = 30


def told(hits, why):
    """1 where there are `hits`, each printed with its place under `why`."""
    if hits:
        print('pre-commit: %s:' % why)
    for hit in hits[:TOLD]:
        print('  [%s] %s:%d %s' % (hit['rule'], hit['path'], hit['line'], hit['detail']))
    if len(hits) > TOLD:
        print('  ... and %d more' % (len(hits) - TOLD))
    return int(bool(hits))


def stack_held(paths):
    """1 where the staged change touches the firmware (`paths`) and an image's stack bound is past its row or its
    stack (tools/dev/stacked.py, the working tree's sources compiled); a bound that fell is laid and staged."""
    if not any(p.endswith(stacked.FIRMWARE) and not p.startswith('host/') for p in paths):
        return 0
    rows = stacked.measured()
    faults = [] if rows is None else stacked.past(rows, stacked.laid())
    if faults:
        print('pre-commit: the firmware\'s stack past its bound - shorten the chain, never the row '
              '(tools/dev/stacked.py):')
        for fault in faults:
            print('  ' + fault)
        return 1
    done, why = (False, '') if rows is None else held(stacked.REL, lambda _staged: stacked.text(rows))
    if why or done:
        print('pre-commit: ' + (why or "the firmware's stack rows laid as measured, and staged"))
    return 1 if why else 0


def main():
    code = 0
    staged_items = list(staged())
    longs = [p for p, _t, txt in staged_items if p.startswith('host/') and p.endswith('.py') and long_brief(txt)]
    if longs:
        print('pre-commit: a module opens on a brief past one line of 100 - say it shorter (tools/dev/host_map.py):')
        for path in longs:
            print('  ' + path)
        code = 1
    non_en = [f for p, _t, txt in staged_items for f in token_budget.english_text_faults(p, txt)]
    if non_en:
        print('pre-commit: non-English text found (English only in code and docs):')
        for fault in non_en[:30]:
            print('  ' + fault)
        code = 1
    past = [(p, t, token_budget.HEAVY.get(p, token_budget.BUDGET)) for p, t, _txt in staged_items
            if t > token_budget.HEAVY.get(p, token_budget.BUDGET)]
    if past:
        print('pre-commit: %d file%s past what a model reads whole - split before committing:'
              % (len(past), '' if len(past) == 1 else 's'))
        for path, tokens, cap in past:
            print('  %s  %.1f k tokens of %.1f k: %s' % (path, tokens / 1e3, cap / 1e3, how(path)))
        code = 1
    hung = hang_static.staged_hits((p, txt) for p, _t, txt in staged_items)
    code = max(code, told(hung, 'a wait that can last for ever - bound it, or hold it by with or try/finally '
                                '(tools/dev/hang_audit.py static-py, static-c)'))
    hot = (hot_static.staged_hits((p, txt) for p, _t, txt in staged_items)
           + hot_static.simd([p for p, _t, _txt in staged_items]))
    code = max(code, told(hot, "the hot loop's rules broken - no branch, loop or dict in the law, no thread beside it, "
                               'no held interpreter, no SIMD loop lost (tools/dev/hot_static.py)'))
    leaked, apart = leak_static.past(leak_static.staged_hits((p, txt) for p, _t, txt in staged_items))
    code = max(code, told(leaked, 'a handle, process, folder or thread let go, a queue unbounded or a glue reference '
                                  'made over an error - hold it by with or try/finally, bound it '
                                  '(tools/dev/leak_static.py)'))
    if apart and not leaked:
        print("pre-commit: %d leak hits within their files' rows (leak_static.APART), told" % len(apart))
    opens, said = named.finds((p, txt) for p, _t, txt in staged_items)
    if opens or said:
        print('pre-commit: a sentence opens on It or Its, or an it stands where the thing is named - name the '
              'thing (tools/dev/named.py, CLAUDE.md rule 8):')
        for path, line, what in (opens + [(p, n, '"%s"' % w) for p, n, w in said])[:30]:
            print('  %s:%d %s' % (path, line, what))
        code = 1
    with ThreadPoolExecutor(3) as pool:
        typing, arrays = pool.submit(rows_of, typed), pool.submit(hot_numpy.staged_hits)
        magic = pool.submit(magic_static.staged_hits)
        code = max(code, rows_held(misra, 'MISRA C:2012', rows_of(misra)))
        found, seconds, needs, counted, laid, unheld, red = checked()
        code = max(code, rows_held(typed, 'pyright strict', typing.result()))
        code = max(code, told(arrays.result(), 'numpy the interpreter runs in a loop - write it in its C core, or have '
                                               'it compiled by tools.cores.bodied (tools/dev/hot_numpy.py)'))
        code = max(code, told(magic.result(), "a value no definition states - a spec's (.toml) or the meta-compiler's "
                                              'where hardware or a build says it, else a constant named at the '
                                              "module's top, its unit and reason in a comment (docs/CONSTANTS.md, "
                                              'tools/dev/magic_static.py)'))
    code = max(code, stack_held(_git('diff', '--cached', '--name-only').splitlines()))
    if found:
        print('pre-commit: setup.ps1 -Check broke - fix it before committing:')
        for fault in found:
            print('  ' + fault)
        code = 1
    elif seconds:
        print('pre-commit: setup.ps1 -Check clean with no python and a bare one (%.1f s)' % seconds)
    if needs:
        print('pre-commit: a new machine would lack what the tree asks - write it where setup reads it:')
        for need in needs:
            print('  ' + need)
        code = 1
    else:
        print('pre-commit: ' + counted)
    done, why = (False, '') if unheld else held(readme.LAID, lambda _staged: laid)
    if unheld or why:
        print('pre-commit: %s' % (why or 'the README says what the tree does not hold - write %s:' % readme.SOURCE))
        for fault in unheld:
            print('  ' + fault)
        code = 1
    elif done:
        print('pre-commit: %s laid out of %s and the tree, and staged' % (readme.LAID, readme.SOURCE))
    if red and red[1]:
        done, why = held(ci.SUITES, lambda staged: ci.led(staged, red[1]))
        if why:
            print('pre-commit: ' + why)
            code = 1
        elif done:
            print("pre-commit: CI's last host run (%s) left %s red: first of FAILED_FIRST, staged"
                  % (red[0][:8], ', '.join(red[1])))
    # told, never held: a commit whose tree no whole relay ran, or one redder than CI's last run (tools.dev.verified)
    from tools.dev import verified
    for line in verified.noticed(_git('write-tree').strip()):
        print('pre-commit: ' + line)
    gone, kept = purged() if code == 0 else (0, [])
    if gone or kept:
        print('pre-commit: %d recording%s removed, written over two days ago%s'
              % (gone, '' if gone == 1 else 's', ''.join('\n  kept, held open: ' + k for k in kept)))
    return code


if __name__ == '__main__':
    sys.exit(main())
