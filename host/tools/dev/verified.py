"""Whole relays kept by their tree; a commit told where its tree has none, or one redder than CI.

    python tools/dev/run_tests.py --verify           # the relays a commit needs, side by side, each kept
    path = verified.stamped(args, tree_at, suites, sizes, crashed)   # run_tests: a whole run's tally kept
    lines = verified.noticed(tree_id, base)          # pre_commit: what the tree's relays say of CI, a line each

A relay of every offline suite (no --file, no --part) - or of the suites the gate holds on the C's other targets every run (spread.PARITY)
in an arm64 container - keeps each suite's tally by the tree it ran (the index with every tracked change laid on it:
what a commit of them holds) and its kind (`linux`, `sve2`, the host's), beside the repository's git: every
worktree's relays count for every other. The pre-commit tells, and holds nothing back, where the committed tree has
no whole relay in the Linux container (nor in sve2 where it touches C) - it can break on CI -, or where one is
redder than the gate's last run on main: a suite that run had green red here, or a red one failing more of its
checks. A suite the gate did not run (its part stopped at an earlier red), and every suite of the host's own relay
(the gate runs Linux: the desk's own reds are its), is held to the base commit's relay of that kind where one was
kept. 5d515a49 went out on 21 of 157 suites and reddened test_wear on every runner, test_sysid_live and
test_errands, all of which a whole relay here had found in its first minutes.
"""
import json
import os
import pathlib
import platform
import re
import shutil
import subprocess
import sys
import tempfile
import time

from tools.dev import spread
from tools.dev.suites import ROOT

#: A suite's tally in a relay's summary or a gate's tail; a crash counts as this many failed checks.
TALLY = re.compile(r'^(test_\w+\.py)\s+(?:(\d+) passed, (\d+) failed|CRASHED)', re.M)
CRASH = 10 ** 9
#: The files a commit may touch that the parity suites hold on another processor: the robot's C and its flags.
C_FILES = re.compile(r'\.[ch]$|tools/cores/build\.py$')
#: The containers whose run of the parity suites is their kind's whole relay.
ARM = ('sve2', 'sme2', 'arm64')
#: A gate's comments, each from its first line on: the job whose log's tail it holds, and where that ran.
TOLD = re.compile(r'^CI (\w+) \(([\w-]+).*?(?=^CI \w+ \(|\Z)', re.M | re.S)
#: What a notice ends on.
MAY = ' - it can break on CI'
#: The relay, in host/tools/dev; a stamp's name, its tree and its kind; a run's log, its tree and its name.
RUN_TESTS, STAMP, LOG = 'run_tests.py', '%s.%s.json', '%s.%s.log'


def _git(*words, env=None):
    """git's answer at the repository's top, stripped; '' where it fails."""
    got = subprocess.run(('git',) + words, cwd=ROOT.parent, capture_output=True, text=True, env=env)
    return got.stdout.strip() if got.returncode == 0 else ''


def folder():
    """Where the stamps are kept: beside the repository's git, its worktrees' alike."""
    common = _git('rev-parse', '--git-common-dir') or '.git'
    return pathlib.Path(common if os.path.isabs(common) else ROOT.parent / common) / 'coaxial-verified'


def tree():
    """The tree a relay runs: the index with every tracked change laid on it (a copy of the index, the real one left
    alone) - what a commit of them holds; None where git cannot say."""
    index = _git('rev-parse', '--git-path', 'index')
    with tempfile.TemporaryDirectory() as tmp:
        laid = os.path.join(tmp, 'index')
        try:
            shutil.copyfile(index if os.path.isabs(index) else ROOT.parent / index, laid)
        except OSError:
            return None
        env = dict(os.environ, GIT_INDEX_FILE=laid)
        if subprocess.run(('git', 'add', '-u'), cwd=ROOT.parent, env=env, capture_output=True).returncode:
            return None
        return _git('write-tree', env=env) or None


def kind(args):
    """A relay's kind: its container's target, else `host-` and the host's system."""
    return args.container if getattr(args, 'container', None) else 'host-' + platform.system().lower()


def whole(args, suites, sizes, crashed):
    """Whether a relay ran its kind's whole: every offline suite, or the parity suites in an arm64 container - each to
    a tally or a crash."""
    if not getattr(args, 'offline', False) or getattr(args, 'part', None) or getattr(args, 'on', None):
        return False
    files = list(getattr(args, 'file', None) or ())
    if files and (any(':' in f for f in files) or getattr(args, 'container', None) not in ARM
                  or set(files) != set(spread.PARITY)):
        return False
    return all(s in sizes or s in crashed for s in suites)


def stamped(args, tree_at, suites, sizes, crashed):
    """A whole relay's tally kept by `tree_at` (its tree as it began) and its kind, where the tree is still that as it
    ends: the file's path, else None."""
    if tree_at is None or not whole(args, suites, sizes, crashed) or tree() != tree_at:
        return None
    path = folder() / (STAMP % (tree_at, kind(args)))
    path.parent.mkdir(parents=True, exist_ok=True)
    kept = {'tree': tree_at, 'kind': kind(args), 'at': round(time.time()), 'crashed': sorted(crashed),
            'suites': {name: [int(t[0]), int(t[1])] for name, t in sorted(sizes.items())}}
    path.write_text(json.dumps(kept, indent=1, sort_keys=True) + '\n', encoding='utf-8', newline='')
    return path


def stamps(tree_id):
    """{kind: stamp} kept for the tree `tree_id`."""
    out = {}
    for path in sorted(folder().glob('%s.*.json' % tree_id)) if tree_id else ():
        got = json.loads(path.read_text(encoding='utf-8'))
        out[got['kind']] = got
    return out


def tallies(tail):
    """{suite: failed checks, CRASH crashed} of a gate's tails, each suite's worst over the jobs that ran it."""
    out = {}
    for name, passed, failed in TALLY.findall(tail or ''):
        out[name] = max(out.get(name, 0), int(failed) if passed else CRASH)
    return out


def held_to(tail, kind):
    """The tails of the gate's `tail` a relay of `kind` is held to: the reference's jobs in the Linux container, the
    arm64 machines' in an arm64 one - a suite red on macOS alone is no red of theirs; none for the host's own."""
    ours = ('arch', spread.ARM64) if kind in ARM else ('host', None) if kind == 'linux' else None
    return ours and ''.join(m.group(0) for m in TOLD.finditer(tail) if m.group(1) == ours[0] and ours[1] in (None, m.group(2)))


def red_of(stamp):
    """{suite: failed checks, CRASH crashed} of the suites red in `stamp`."""
    got = {name: t[1] for name, t in stamp['suites'].items() if t[1]}
    got.update(dict.fromkeys(stamp['crashed'], CRASH))
    return got


def _said(n):
    return 'green' if not n else 'crashed' if n >= CRASH else '%d failed' % n


def judged(stamp, gate, base):
    """[what] `stamp` is redder in than before: each red suite against the gate's last run on main (`gate`: {suite:
    failed} of every suite it ran, or None where it could not be asked), else the base commit's stamp of its kind
    (`base`, or None)."""
    out = []
    for suite, failed in sorted(red_of(stamp).items()):
        before = None if gate is None else gate.get(suite)
        if before is None and base is not None and (suite in base['suites'] or suite in base['crashed']):
            before = red_of(base).get(suite, 0)
        if before is not None and failed > before:
            out.append('%s %s in %s, %s before' % (suite, _said(failed), stamp['kind'], _said(before)))
    return out


def notices(have, kinds, gates, bases):
    """[notice] of a tree's stamps `have` ({kind: stamp}) where it needs whole relays of `kinds`: each missing, each
    stamp redder than the gate's machines of its kind (`gates`: {kind: {suite: failed}}, none of the host's: held to
    its base alone) or its base's stamp in `bases`."""
    out = ['no whole relay of this tree in %s (run_tests.py --verify)%s' % (k, MAY) for k in kinds if k not in have]
    for k, stamp in sorted(have.items()):
        redder = judged(stamp, gates.get(k), bases.get(k))
        if redder:
            out.append('this tree\'s %s relay is redder than before: %s%s' % (k, '; '.join(redder), MAY))
    return out


def needed(tree_id, base):
    """The kinds a tree past `base` needs a whole relay of: the Linux container's, and sve2's where it touches the
    robot's C."""
    changed = _git('diff', '--name-only', base, tree_id).splitlines() if base else []
    return ['linux'] + (['sve2'] if any(C_FILES.search(f) for f in changed) else [])


def noticed(tree_id, base='HEAD'):
    """[notice] of the tree `tree_id` (a commit's to come) past the commit `base`, against the gate's last run on main
    (`tools.dev.ci`): none where its whole relays are kept and no redder."""
    from tools.dev import ci
    have = stamps(tree_id)
    bases = stamps(_git('rev-parse', '%s^{tree}' % base)) if base else {}
    last = ci.last()
    tails = {} if last is None else {kind: held_to(last[1], kind) for kind in have}
    gates = {kind: tallies(tail) if last and last[1] else dict.fromkeys(have[kind]['suites'], 0)
             for kind, tail in tails.items() if tail is not None}
    return notices(have, needed(tree_id, base), gates, bases)


def _begun(name, cmd, log):
    """(the process, its log open) of the relay `name`, `cmd` begun, its words to `log`."""
    out = open(log, 'w', encoding='utf-8', errors='replace')
    try:
        proc = subprocess.Popen(cmd, cwd=ROOT, stdout=out, stderr=subprocess.STDOUT)
    except BaseException:
        out.close()
        raise
    print('verify: %s relay begun, its log %s' % (name, out.name), flush=True)
    return proc, out


def _awaited(name, proc, out):
    """The relay `name` waited for and its tally told from its log."""
    proc.wait()
    out.close()
    tail = [line for line in pathlib.Path(out.name).read_text(encoding='utf-8', errors='replace').splitlines()
            if line.startswith(('Total:', '  test_', 'verified:'))]
    print('verify: %s exit %d\n%s' % (name, proc.returncode, '\n'.join(tail)), flush=True)


def _ended(proc, out):
    """A relay's process ended with its children where it runs still, its log closed."""
    from tools.dev import focus
    if proc.poll() is None:
        focus.kill_tree(proc.pid)
        try:
            proc.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
    if not out.closed:
        out.close()


def verify(argv=None):
    """The relays a commit of the working copy needs, side by side - the whole here and in the Linux container, the
    parity suites in sve2 where it touches C -, each kept; then what they say of CI."""
    tree_id, base = tree(), _git('merge-base', 'HEAD', 'origin/main') or 'HEAD'
    relay = [sys.executable, '-X', 'utf8', str(ROOT / 'tools' / 'dev' / RUN_TESTS), '--offline', '--measure']
    runs = {'host': relay, 'linux': relay + ['--container']}
    if 'sve2' in needed(tree_id, base):
        runs['sve2'] = relay + ['--container', 'sve2'] + [w for s in spread.PARITY for w in ('--file', s)]
    logs = folder() / 'logs'
    logs.mkdir(parents=True, exist_ok=True)
    started = {}
    try:
        for name, cmd in runs.items():
            started[name] = _begun(name, cmd + list(argv or ()), logs / (LOG % ((tree_id or 'tree')[:12], name)))
        for name, (proc, out) in started.items():
            _awaited(name, proc, out)
    finally:
        for proc, out in started.values():
            _ended(proc, out)
    said = noticed(tree_id, base)
    for line in said:
        print('verify: %s' % line)
    print('verify: %s' % ('a commit of this tree would be told so' if said else 'kept and no redder than CI'))
    return 1 if said else 0
