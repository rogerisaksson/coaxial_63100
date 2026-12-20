"""The suites as jobs on one relay, their tallies read and merged a suite each.

The long ones as shards and the emulator's groups a job each: run, timed out, their trees
killed."""
import collections
import contextlib
import csv
import math
import os
import re
import shutil
import subprocess
import sys
import time

from tools.dev import counts, machine_detector
from tools.dev.focus import LEDGER, TALLY_RE, TOOK_RE, WORKER_GB, Job, last_words, relay
from tools.dev.suites import (ARITHMETIC, EMULATOR, EMULATOR_GROUPS, LIVE, LIVE_GYNOID, OLLAMA, PORT, ROOT, SHARDED,
                              STRUCTURES, alone, asked)
from tools.dev.suites_failed import FAILED_FIRST

#: A run's table, a row a shard; a shard's own, by its job's name.
SUMMARY, SHARD_CSV = 'summary.csv', '%s.csv'

#: Per-run directory of shard CSVs outside the git worktree (`.../coaxial_63100/runs`).
RUNS_DIR = os.path.join(os.path.dirname(LEDGER), 'runs')


# The whole line after FAIL, detail included: a check's detail is the compiler
# warning, the wrong value, the reason - and on a runner the summary (relayed
# as a commit comment) is the only place it surfaces. The line's first marker,
# escapes stripped: a page drawn in-process leaves its last write - a footer, a
# screen clear - where the next PASS or FAIL lands (CI's 3.12 counted a FAIL on
# 332a3fc and named none).
MARK_RE = re.compile(r'(?:^|\s)(PASS|FAIL|SKIP)\s+(\S.*?)\s*$')
ANSI_RE = re.compile(r'\x1b\[[0-9;?]*[A-Za-z]')

# The ollama suites under --tags say what they left out.
GROUPS_RE = re.compile(r'^ran \d+ of \d+ groups: .*$')

# A test's header: a crash's 1500 characters lost which test it was in (test_native_heat, 3.12).
HEADER_RE = re.compile(r'^-- .+ --$')

#: A suite's commit on the relay, GB: the stand-in's own process; the front page's views
#: suite starts a page's processes by the dozen; the built robot's suite and its clothes' draw the whole
#: robot as CAD a check, a process each - 5.5 and 6.1 GB the suite alone at its most, its tree's private
#: bytes read as it ran -, and a shard of either books that whole: booked at SUITE_GB, the ledger owed
#: nothing for a shard past 0.3 GB and let the next in under one with 5 GB still to take.
SUITE_GB = 0.3
HEAVY_GB = {'test_views_front.py': 2.0, 'test_views_built.py': 5.5, 'test_views_clothes.py': 6.1}

#: A job's share of a run is half the run's work over the batons, no less than SLICE_S s: a
#: suite past it goes on as shards side by side, at most MAX_SHARDS - few on the laptop's 8
#: cores, many on 32. One job a suite, the offline gate's three longest - 99 to 137 s - left it
#: on 13 % of the cores for its last minute and a half, the suites kept alone one after another
#: behind them: 544 s. Shards at the whole work over the batons, 246 s, the views whole the
#: last two minutes of it.
SLICE_S = 10.0
MAX_SHARDS = 32


#: A captured run: its argv, its exit code - None out of time -, what it said.
Captured = collections.namedtuple('Captured', 'args returncode stdout stderr')
#: A crash's or a timeout's tail said, characters: a stuck page's stacks, the last header.
CRASH_TAIL = 6000


def run_captured(argv, timeout, cwd=None):
    """`argv` run with its output captured. Past `timeout` its whole tree is killed, not the child
    alone - on POSIX each of its Python processes first says its threads' stacks (faulthandler on
    SIGABRT) - and its returncode is None, its output what it said till then."""
    env = dict(os.environ, PYTHONIOENCODING='utf-8', PYTHONPATH=str(ROOT), PYTHONFAULTHANDLER='1')
    if env.get('TERM', '').lower() in ('dumb', 'unknown'):
        env['TERM'] = 'xterm-256color'
    group = {'start_new_session': True} if os.name != 'nt' else {}
    proc = subprocess.Popen(argv, cwd=cwd, env=env, stdout=subprocess.PIPE,
                            stderr=subprocess.PIPE, text=True,
                            encoding='utf-8', errors='replace', **group)
    try:
        out, err = proc.communicate(timeout=timeout)
    except subprocess.TimeoutExpired:
        return Captured(argv, None, *last_words(proc))
    except BaseException:
        last_words(proc)
        raise
    return Captured(argv, proc.returncode, out, err)


def parse(out, code, elapsed, timeout):
    """(tally, code, failing, elapsed, crash-or-None, groups-line-or-None) out of a suite's
    output; `code` None is out of time, its last header and tail said with it."""
    lines = (out or '').splitlines()
    header = next((l.strip() for l in reversed(lines) if HEADER_RE.match(l.strip())), None)
    if code is None:
        return None, None, [], elapsed, '\n'.join(filter(None, ['TIMEOUT after %ss' % timeout, header,
                                                               ANSI_RE.sub('', out or '').strip()[-CRASH_TAIL:]])), None
    tally = None
    for line in reversed(lines):
        m = TALLY_RE.match(line.strip())
        if m:
            tally = (int(m.group(1)), int(m.group(2)),
                     int(m.group(3) or 0), '~' in line)
            break
    marks = (MARK_RE.search(ANSI_RE.sub('', line)) for line in lines)
    failing = [m.group(2).strip() for m in marks if m and m.group(1) == 'FAIL']
    groups = next((l.strip() for l in reversed(lines)
                   if GROUPS_RE.match(l.strip())), None)
    if tally is None:
        # The suite crashed before printing its own tally - a traceback, an
        # import error - in the test its last header names.
        return (None, code, failing, elapsed,
                '\n'.join(filter(None, [header, (out or '').strip()[-CRASH_TAIL:]])), groups)
    return tally, code, failing, elapsed, None, groups


def _extra_for(name, args, tags, live_sections):
    """The flags one suite takes from the plan: the model, its sections and
    match for the live suite; the picked tests or the tags and coverage
    for the ollama ones.
    """
    extra = ['-m', args.model] if name == LIVE else []
    if name == LIVE and live_sections:
        extra += ['--sections', live_sections]
    if name == LIVE and args.match:
        extra += ['--match', args.match]
    if name not in OLLAMA:
        return extra
    if args.only:
        return extra + ['--only', args.only]
    if tags:
        extra += ['--tags', tags]
    if tags and args.coverage:
        extra += ['--coverage', str(args.coverage)]
    return extra


#: s a suite runs at most: the live models' - a model's turns, the robot's loop's errands -, the rest's.
LIVE_MOST_S, MOST_S = 1200, 300


def _timeout(name):
    """s a suite runs at most: LIVE_MOST_S the live models', MOST_S the rest."""
    return LIVE_MOST_S if name in (LIVE, LIVE_GYNOID) else MOST_S


#: A job's limit over the seconds its suite is expected to take (`limit`).
LIMIT_X = 1.5


def limit(name, pace, took=None):
    """s a job of suite `name` runs at most on a host of `pace`: LIMIT_X times what a run expects of the whole suite
    (`took`, else `machine_detector.expected` of the tree's record and table at `pace`), `_timeout`'s at least - a
    shard's, a word's or an emulator group's the whole suite's: a renderer or a C compiler runs slower relative to
    machine_detector.work() than the host that recorded work.json (test_camera at 307.8 s on a 306.2 s limit,
    test_tick on ARM64), and an emulator's group past its fixed 480 s on a core shared three ways."""
    if took is None:
        known = counts.load()
        took = machine_detector.expected(known.get('seconds') or {}, known.get('paces') or {}, pace, suites=(name,))
    return max(_timeout(name), LIMIT_X * took.get(name, 0.0))


def _emulated_here():
    """Whether the emulator's groups run here: Renode and both images, as the suite asks."""
    from tools.emu.emulator import BOOT_ELF, ELF, find_renode
    return find_renode() is not None and os.path.exists(ELF) and os.path.exists(BOOT_ELF)


def _lock(name, batons):
    """A suite's lock on the relay: the host alone, the board's port, or none."""
    if alone(name, batons):
        return 'alone'
    return 'port' if name in PORT else None


def _jobs(name, args, tags, live_sections, took, share, words=()):
    """The jobs one suite runs as: its words' alone, the emulator's groups where it runs here,
    shards past `share` s, else the suite whole."""
    pool = getattr(args, 'container_pool', None)
    argv = ((['python', '-X', 'utf8', '-u', 'tests/' + name] if pool is not None
             else [sys.executable, str(ROOT / 'tests' / name)])
            + _extra_for(name, args, tags, live_sections))
    gb, lock, timeout = HEAVY_GB.get(name, SUITE_GB), _lock(name, args.jobs), _timeout(name)
    # --measure: no limit on any job, the run measures what a limit would guess
    limited = None if getattr(args, 'measure', False) else limit(name, None, took)
    emulated = False if pool is not None else _emulated_here()
    # What the suite asks the relay for, where Renode is here (suites.asked): the tests a word picks start an
    # emulator of so many machines, and their job is sent a core each beside its own (focus.Job.cores).
    needs = asked(ROOT / 'tests' / name)
    needs = needs if needs and emulated else {}
    if words:
        # A word the suite asked with, its machines; any other may pick a test that starts an emulator: the most.
        most = 1 + max((needs[w] for w in words if w in needs), default=max(needs.values(), default=0))
        if name in SHARDED and len(words) > 1:
            return [Job('%s %s' % (name, w), argv + [w], gb, limited, lock, most) for w in words]
        return [Job(name, argv + list(words), gb, limited, lock, most)]
    if name == EMULATOR and emulated:
        return [Job('%s %s' % (name, group), argv + [group], WORKER_GB, limited, lock, 1 + needs.get(group, 0))
                for group in EMULATOR_GROUPS]
    expected = took.get(name, 0.0)
    cap = share if args.jobs <= 1 else min(share, 0.5 * timeout)
    # no more shards than the suite has tests weighed (`machine_detector.portion`): a job of none starts for nothing
    shards = (min(MAX_SHARDS, math.ceil(expected / cap), machine_detector.portion(name, [])[1] or MAX_SHARDS)
              if name in SHARDED else 1)
    # The tests that start an emulator a job of their own, sent its cores; the suite's rest without them.
    own = [Job('%s %s' % (name, word), argv + [word], gb, limited, lock, 1 + machines)
           for word, machines in needs.items()]
    argv = argv + ['--but=%s' % word for word in needs]
    sliced = (getattr(args, 'slices', None) or {}).get(name)
    if sliced:
        # The suite's slices this part runs (`machine_detector.parts`), each sharded as a suite its share's size: shard
        # j of m of slice i of k is its --shard i/k, then --shard j/m, bins of equal work (`focus.picked`). The tests
        # that start an emulator go with the first slice.
        cut = [(i, k, j, m) for i, k in sliced for share, tests in (machine_detector.portion(name, [(i, k)]),)
               for m in (max(1, min(MAX_SHARDS, math.ceil(expected * share / cap), tests or MAX_SHARDS)),)
               for j in range(1, m + 1)]
        return ([] if all(i > 1 for i, _k in sliced) else own) + [
            Job('%s %d/%d' % (name, i, k) + (' %d/%d' % (j, m) if m > 1 else ''),
                argv + ['--shard', '%d/%d' % (i, k)] + (['--shard', '%d/%d' % (j, m)] if m > 1 else []),
                gb, limited, lock) for i, k, j, m in cut]
    if shards <= 1:
        return own + [Job(name, argv, gb, limited, lock)]
    return own + [Job('%s %d/%d' % (name, k, shards), argv + ['--shard', '%d/%d' % (k, shards)], gb,
                      limited, lock) for k in range(1, shards + 1)]


def _merged(parts):
    """One suite's result out of its jobs': the tallies summed, the failing lines in order, the
    seconds summed - its work, which the next run's shards are planned on. A job with no tally
    is the suite's crash."""
    crash = next((p for p in parts if p[0] is None), None)
    code = next((p[1] for p in parts if p[1]), parts[0][1])
    failing = [line for p in parts for line in p[2]]
    elapsed = sum(p[3] for p in parts)
    groups = next((p[5] for p in parts if p[5]), None)
    if crash is not None:
        return None, crash[1], failing, elapsed, crash[4], groups
    tally = tuple(sum(p[0][k] for p in parts) for k in range(3)) + (any(p[0][3] for p in parts),)
    return tally, code, failing, elapsed, None, groups


def _init_run_dirs():
    """([timestamped run dir, `last` dir]) under `RUNS_DIR`, each initialized with `summary.csv`."""
    stamp = '%s-%d' % (time.strftime('%Y%m%d-%H%M%S'), os.getpid())
    dirs = [os.path.join(RUNS_DIR, stamp), os.path.join(RUNS_DIR, 'last')]
    with contextlib.suppress(OSError):
        shutil.rmtree(dirs[1], ignore_errors=True)
        for d in dirs:
            os.makedirs(d, exist_ok=True)
            with open(os.path.join(d, SUMMARY), 'w', encoding='utf-8', newline='') as f:
                csv.writer(f).writerow(['job', 'code', 'passed', 'failed', 'skipped', 'seconds'])
    return dirs


def _write_shard_csv(dirs, job, out, parsed):
    """Write one `<shard>.csv` per finished job and append its row to `summary.csv` in `dirs`."""
    tally, code, _failing, elapsed, crash, _groups = parsed
    rows, cur = [], ''
    for line in (out or '').splitlines():
        clean = ANSI_RE.sub('', line).strip()
        if HEADER_RE.match(clean):
            cur = clean.strip('- ').strip()
        elif (m := MARK_RE.search(ANSI_RE.sub('', line))) is not None:
            rows.append((cur, m.group(1), m.group(2).strip()))
    if crash:
        rows.append((cur, 'TIMEOUT' if code is None else 'CRASH', crash.splitlines()[-1]))
    slug = re.sub(r'[^\w.-]+', '_', job.name).strip('_')
    p, fail, s = tally[:3] if tally is not None else (0, 1, 0)
    with contextlib.suppress(OSError):
        for d in dirs:
            with open(os.path.join(d, SHARD_CSV % slug), 'w', encoding='utf-8', newline='') as f:
                w = csv.writer(f)
                w.writerow(['job', 'test', 'status', 'seconds', 'detail'])
                for test, status, detail in rows:
                    w.writerow([job.name, test, status, '%.1f' % elapsed, detail])
            with open(os.path.join(d, SUMMARY), 'a', encoding='utf-8', newline='') as f:
                csv.writer(f).writerow([job.name, '' if code is None else code, p, fail, s, '%.1f' % elapsed])


def _priority(job, failed):
    """Sort key so the arithmetic and structural checks run first, previously failed suites next, then longest
    first."""
    suite, first = job.name.split()[0], ARITHMETIC + STRUCTURES
    if suite in first:
        return (0, first.index(suite))
    if suite in failed:
        return (1, -failed[suite])
    if suite in FAILED_FIRST:
        return (2, FAILED_FIRST.index(suite))
    return (3, 0)


def whole(jobs, got):
    """Whether a suite ran whole: each of its `jobs` ran and told its tally. Only then are its seconds its own
    - one cut short by a run that stopped at its first red suite, or a job killed at its limit, has the seconds
    of what ran, and planned by those its next run is one job too few and a limit too short."""
    return all(job.name in got and got[job.name][0] is not None for job in jobs)


def results(suites, args, tags, live_sections):
    """(suite, its result, whether it ran whole, {test: its seconds} of a sharded suite's tests that told theirs -
    `focus.chosen`) in the order the report lists them, stopping at once on the first failing job: one past the
    batons' even share first, structural checks next, previously failed suites, then longest expected first, a
    baton a physical core. A suite's result None where it is no file; the red suite the run stopped at where
    none of its jobs ran - not left out: asked after a red one, three suites of seven went unsaid, the tally's
    skipped counting them by their last run's.
    """
    known = counts.load()
    # a suite's seconds as this host runs them: the tree's own record by the pace it was run at, the table's
    # work where it has none, the heaviest known where neither tells (`machine_detector.expected`) - a number
    # written in the tree was another host's
    took = machine_detector.expected(known.get('seconds') or {}, known.get('paces') or {}, args.host['pace'],
                                     suites=suites)
    jobs_took = known.get('jobs') or {}
    prior_failed = known.get('failed') if isinstance(known.get('failed'), dict) else {}
    words = getattr(args, 'words', None) or {}
    share = max(SLICE_S, sum(took.get(name, SLICE_S) for name in suites)
                / (2.0 * max(1, args.jobs)))
    plan = {name: _jobs(name, args, tags, live_sections, took, share, words.get(name, ()))
            for name in suites if (ROOT / 'tests' / name).exists()}

    weighed = machine_detector.table(machine_detector.RUNNER_PATH)

    def expected(job):
        # a shard's share of its suite by its tests' work (`machine_detector.portion`): taken as alike, the gate's
        # test_views_built 3/5 1/5 - its shoulder, 354 s - stood 692 s and test_views_clothes' hoses, 367 s, 260
        suite, argv = job.name.split()[0], job.argv
        cuts = [tuple(map(int, argv[at + 1].split('/'))) for at in range(len(argv) - 1) if argv[at] == '--shard']
        share = machine_detector.portion(suite, cuts, weighed)[0] if cuts else 1.0 / len(plan[suite])
        return jobs_took.get(job.name, took.get(suite, float('inf')) * share)
    laid = [job for jobs in plan.values() for job in jobs]
    # a job past the batons' even share of the run is its critical path: begun first, the rest laid around it - the
    # gate's test_views_built 1/5, its build's clothes alone 430-470 s, begun behind the structural checks held its
    # part ~100 s past its work over the batons
    even = sum(map(expected, laid)) / max(1, args.jobs)
    queue = sorted(laid, key=lambda j: (*((-1, 0) if expected(j) > even else _priority(j, prior_failed)), -expected(j)))
    got, seconds, dirs, red, tested = {}, {}, _init_run_dirs(), '', {}
    pool = getattr(args, 'container_pool', None)
    if pool is not None:
        pool.expect(len(queue))
    stream = (relay(queue, pool.width, runner=pool) if pool is not None
              else relay(queue, args.jobs, bench=getattr(args, 'bench', False)))
    for job, out, code, took_s in stream:
        parsed = parse(out, code, took_s, job.timeout)
        got[job.name] = parsed
        _write_shard_csv(dirs, job, out, parsed)
        suite = job.name.split()[0]
        if not words.get(suite):
            seconds[job.name] = round(took_s, 1)
        if suite in SHARDED:
            tested.setdefault(suite, {}).update((test, float(s)) for s, test in TOOK_RE.findall(out or ''))
        tally, jcode, _failing, _el, crash, _groups = parsed
        if crash is not None or jcode is None or jcode != 0 or tally is None or tally[1] > 0:
            counts.record('failed', {suite: int(time.time())})
            if not getattr(args, 'measure', False):
                red = suite
                break
    if pool is None:
        counts.record('jobs', seconds)
    for name in suites:
        if name not in plan:
            yield name, None, False, {}
        elif any(job.name in got for job in plan[name]):
            yield (name, _merged([got[job.name] for job in plan[name] if job.name in got]), whole(plan[name], got),
                   tested.get(name, {}))
        else:
            yield name, red, False, {}
