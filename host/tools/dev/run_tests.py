#!/usr/bin/env python3
"""Run this project's suites and print one deterministic tally.

The numbers each suite already counts itself, never a summary an LLM was
asked to write: a model's paraphrase of "did the tests pass" is the failure
mode FINDINGS.md and MODELS.md document, a plausible sentence standing in
for a fact nobody checked. This script parses the exact "  PASS "/"  FAIL "
lines a human reads running these files directly, and repeats only what it
counted.

    python tools/dev/run_tests.py                 # test_ollama, test_mcp, test_simulated
    python tools/dev/run_tests.py --conformance    # + test_conformance.py (needs a real board)
    python tools/dev/run_tests.py --live           # + test_live_model.py (board AND ollama)
    python tools/dev/run_tests.py --file test_mcp.py
    python tools/dev/run_tests.py --file test_native.py:sto,lets --file test_views_demo.py

Exit code is 0 only if every requested suite ran and nothing in it failed.
"""
import argparse
import os
import re
import sys

# The stand-in where no board answers, not an emulator a suite: the emulator's own suite names
# its URLs.
os.environ.setdefault('COAXIAL_FALLBACK', 'simulated')
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.dev import background, counts, linux_pool, machine_detector, verified
from tools.dev.runner import results
from tools.dev.scope import _plan, hold_model, release_model
from tools.dev.suites import (ALL_SUITES, ALONE, ARITHMETIC, BENCHMARKS, CONFORMANCE, DEFAULT_SUITES,
                              FULL_EVERY, LIVE, NEEDS_BOARD, ROOT, SHARDED, STRUCTURES, TIERS)
from tools.dev.suites_views import DRAWN
from tools.target import find_board

#: Suites on the relay (tools.dev.focus), a baton a physical core the pages leave (`background.cores`),
#: the longest first, as the free commit holds: their wall time is mostly the stand-ins' sleep
#: (sensorless 24 s of CPU in 151 s, the DAQ front door 0.9 in 72, the broker 2.2 in 31); one after
#: another was a 400 s gate.
BATONS = background.cores()
#: Where a run's parameters stand for its suites, as JSON or as they were given.
PARAMS = 'COAXIAL_PARAMS'


def board_note():
    """One line saying whether the board answered, printed only when a suite
    that needs it failed.
    """
    try:
        ports = find_board.list_ports()
    except OSError as exc:                                 # the port listing
        return '  (could not check whether the board is attached: %s)' % exc
    if not ports:
        return ('  NOTE: Windows sees no COM ports at all - every failure '
                'above in %s is the cable, not the code.'
                % ', '.join(NEEDS_BOARD))
    return ('  NOTE: %s need a board answering on COM4. Ports present: %s. '
            'Run with --offline to judge a host change without one.'
            % (', '.join(NEEDS_BOARD), ', '.join(ports)))


def _container_options(parser):
    """The Linux runner containers' options: CI's gate as local containers, or a warm relay of them."""
    parser.add_argument('--linux', action='store_true',
                        help="this run on Linux: the offline gate in a container shaped as CI's runner "
                             '(tools/dev/linux.py) - its Ubuntu, its Pythons, two cores of two threads, 16 GB -, '
                             "a container a Python of gate.yml's matrix, side by side")
    parser.add_argument('--container', nargs='?', const='linux', metavar='TARGET',
                        help="run this relay's jobs in warm Linux containers (tools/dev/linux.py) instead of host "
                             'processes; TARGET names linux, amd64, avx, avx2, avx512, arm64, sve2 or sme2')
    parser.add_argument('--bare', action='store_true',
                        help='with --file: run only the named suites, without prepending ARITHMETIC and STRUCTURES')
    parser.add_argument('--python', action='append',
                        help="with --linux or --container: this Python of gate.yml's matrix alone (repeatable)")
    parser.add_argument('--arch', help="with --linux or --container: the image's architecture - arm64 emulated (linux.py)")
    parser.add_argument('--isa', help="with --linux or --container: the robot's cores' target there (COAXIAL_ISA)")
    parser.add_argument('--cpu', help='with --linux or --container on arm64: the emulated processor (QEMU_CPU)')
    parser.add_argument('--parts', type=int,
                        help='with --linux: runner containers a Python side by side (--part k/n each; 0 fits RAM and cores)')


def options(argv):
    """Everything the command line can say. Returns args."""
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('--all', action='store_true',
                        help='every check there is, the board\'s and the live model\'s: --conformance --live')
    parser.add_argument('--conformance', action='store_true',
                        help='also run test_conformance.py - needs a real '
                             'board on COM4, not just simulated')
    parser.add_argument('--model', default='auto',
                        help="the tag test_live_model.py runs against, or "
                             "'auto' for the tag THIS host runs - the "
                             "same capability pick board_chat makes. This "
                             "script loads it once and releases it when "
                             "the run ends.")
    parser.add_argument('--smart', action='store_true',
                        help='run what the changes can have broken, and the '
                             'whole lot every %dth commit. --dry-run says '
                             'what it would do without running it.'
                             % FULL_EVERY)
    parser.add_argument('--dry-run', action='store_true',
                        help='with --smart: print the choice and why')
    parser.add_argument('--part', metavar='K/N',
                        help="the k-th of n parts the suites split in by their work (tests/work.json, "
                             "machine_detector.parts): the gate's runners take one each (gate.yml)")
    parser.add_argument('--ledger', action='store_true',
                        help="the machine's ledger: its cores kept and taken, each relay's jobs, each container of "
                             "the gate (tools.dev.ledger); nothing run")
    parser.add_argument('--sections',
                        help='which live sections: tools|sequence|language')
    parser.add_argument('--live', action='store_true',
                        help='also run test_live_model.py - a real ollama '
                             'model against the real board, minutes not '
                             'seconds')
    parser.add_argument('--file', action='append', default=[],
                        help='run only this test file (repeatable), instead '
                             'of the default set; test_x.py:word,word runs its '
                             'tests with those words in their names')
    parser.add_argument('--coverage', type=int, choices=TIERS,
                        help='run about this percentage of every check there '
                             'is, cheapest-per-check first. Implies --smart.')
    parser.add_argument('--tags', help='subjects inside the ollama suites, '
                                       'instead of asking the model')
    parser.add_argument('--only', help='named tests in the ollama suites, '
                                       'comma-separated: intent,picker')
    parser.add_argument('--structure', action='store_true',
                        help='the structure family (suites.STRUCTURES): imports, cycles, '
                             'duplicate definitions, dead imports, shape, the tree, '
                             'the mirrors, the wire. '
                             'Run it after editing anything under host/.')
    parser.add_argument('--match',
                        help='run only the live rows whose question contains '
                             'this text, and nothing else. One changed rule '
                             'is one row, not fifteen minutes.')
    parser.add_argument('--offline', action='store_true',
                        help='skip the suites whose meaning depends on a real '
                             'board (%s). The default set runs either way - '
                             'it falls back to the simulated board and says '
                             'so.' % ', '.join(NEEDS_BOARD))
    parser.add_argument('--jobs', type=int,
                        help="batons on the relay: jobs at once - unless told, the width this host does most work at as "
                             "the run measures it: a desk's cores less those kept its user (%d here), a CI runner's "
                             'cores or its every thread - as the free commit holds; 1 is one after another; with '
                             '--container, %d warm containers (fewer where the suites or the room ask fewer), each '
                             'joining as the ledger admits its cores. The suites that time the link or hold the '
                             'model (%s) run alone whatever this says.' % (BATONS, linux_pool.BATONS, ', '.join(ALONE)))
    parser.add_argument('--bench', action='store_true',
                        help="a benchmark's run: the benchmarking suites (%s), "
                             'or those --file names, each suite\'s processes '
                             'above normal priority so the host\'s other loads '
                             'do not move what they time.' % ', '.join(BENCHMARKS))
    parser.add_argument('--measure', action='store_true',
                        help="the host's measure: every suite run whole to its end, none cut at a "
                             'limit and none stopping the run - the table of each suite\'s work laid '
                             'from its log (machine_detector.py --keep --tail): a limit from another '
                             "host's work cut a suite the runner renders on its processor.")
    parser.add_argument('--verify', action='store_true',
                        help='the whole relays a push needs, side by side, each kept by its tree (tools/dev/verified.py)')
    parser.add_argument('--float', action='store_true',
                        help='every suite\'s processes where the system schedules them, none held to a core of '
                             'its own (placed.FLOAT): held is the default - moved by the system, a job of 28 '
                             'touched 40 cores in 5 s and did a sixth less work; a job whose suite asks for an '
                             'emulator is sent a core a machine beside its own (suites.asked).')
    parser.add_argument('--params',
                        help='JSON/TOML file, inline JSON, or key=value overrides '
                             'forwarded via COAXIAL_PARAMS to simulation suites.')
    _container_options(parser)
    args = parser.parse_args(argv)
    args.conformance, args.live = args.conformance or args.all, args.live or args.all
    if args.linux and args.container:
        parser.error('pass --container (warm relay) or --linux (gate.yml container run), not both')
    if (args.python or args.arch or args.isa or args.cpu) and not (args.linux or args.container):
        parser.error('--python, --arch, --isa and --cpu go with --linux or --container')
    if args.parts is not None and not args.linux:
        parser.error('--parts goes with --linux (use --jobs with --container)')
    if args.container and (args.conformance or args.live or args.bench):
        parser.error('--conformance, --live and --bench ask for this host; --container runs offline suites')
    if args.float:
        from machine.process.placed import FLOAT
        os.environ[FLOAT] = '1'
    if args.params:
        import json
        import tomllib
        if os.path.isfile(args.params):
            with open(args.params, 'rb') as pf:
                data = tomllib.load(pf) if args.params.endswith('.toml') else json.loads(pf.read().decode('utf-8'))
            os.environ[PARAMS] = json.dumps(data)
        else:
            os.environ[PARAMS] = args.params
    # test_x.py:word,word - the suite, and the words its tests are picked by.
    args.words = {name: tuple(filter(None, words.split(',')))
                  for name, _, words in (f.partition(':') for f in args.file)}
    args.file = list(args.words)
    if args.part:
        m = re.fullmatch(r'(\d+)/(\d+)', args.part)
        if not m or not 1 <= int(m.group(1)) <= int(m.group(2)):
            parser.error('--part k/n, 1 <= k <= n: %s' % args.part)
        args.part = (int(m.group(1)), int(m.group(2)))
    return args


def _suites(args):
    """The ordered suites `args` asks to run, before host or container calibration."""
    suites = list(args.file) if args.file else list(BENCHMARKS if args.bench else DEFAULT_SUITES)
    if args.conformance and not args.file:
        suites.append(CONFORMANCE)
    if (args.live and (not args.file or args.smart)
            and LIVE not in suites and not args.match):
        suites.append(LIVE)
    if args.offline or args.container:
        suites = [name for name in suites if name not in NEEDS_BOARD]
    prepend = not (args.match or args.only or (args.bare and args.file))
    if prepend:
        suites[:0] = [name for name in STRUCTURES if name not in suites]
    if args.part:
        k, n = args.part
        # whole suites where the run measures them; else a heavy suite's slices in parts apart, each its --shard
        units = machine_detector.parts(suites, n, sharded=() if args.measure else SHARDED)[k - 1]
        suites = list(dict.fromkeys(name for name, _i, _k in units))
        args.slices = {name: [(i, m) for s, i, m in units if s == name] for name, _i, m in units if m > 1}
    if prepend:
        # a part's runner its own processor: each part tells its own arithmetic first
        suites[:0] = [name for name in ARITHMETIC if name not in suites]
    return suites


def _drawn():
    """The coaxial build's mechanism (`coaxial.graphics.mecha_coax.meshes`) built once and kept in `.cache` before
    the suites that draw it run (`suites_views.DRAWN`): out of every suite's timeout, as a container's C is warmed."""
    import subprocess
    import time
    started = time.monotonic()
    code = ('from machine.body import mechatronics as m; from coaxial.graphics import mecha_coax; '
            'm.ROBOT == m.BASE or mecha_coax.meshes()')
    run = subprocess.run([sys.executable, '-X', 'utf8', '-c', code], cwd=ROOT, capture_output=True, text=True,
                         env=dict(os.environ, PYTHONPATH=str(ROOT)), encoding='utf-8', errors='replace')
    print('relay: the robot drawn once in %.1f s%s' % (time.monotonic() - started, '' if run.returncode == 0 else
                                                       ', its fault: ' + run.stderr.strip()[-200:]), flush=True)


def _run_once(args, suites, tags, live_sections):
    """Run `suites` on `args.host` (or `args.container_pool` when set) and print one deterministic tally."""
    pool = getattr(args, 'container_pool', None)
    if pool is None:
        args.host = machine_detector.host(args.jobs)
        args.jobs = args.host['width']
    else:
        args.host = pool.host
        args.jobs = pool.width
    print(machine_detector.said(args.host), flush=True)
    print('tree: %s' % (pool.workdir if pool is not None else ROOT.parent), flush=True)
    if args.part:
        k, n = args.part
        print('part %d of %d: %d suites - %s' % (k, n, len(suites), ', '.join(suites)), flush=True)
    if pool is None and set(suites) & set(DRAWN):
        _drawn()

    # The model is held here, released in the finally.
    holding = LIVE in suites and pool is None
    if holding:
        held = hold_model(args.model)

    total_pass = total_fail = total_skip = ran = crashed = 0
    crashed_names = []
    approx = False
    suite_sizes = {}
    seconds = {}
    failing_lines = []
    ok = True
    try:
        slices = getattr(args, 'slices', None) or {}
        for name, result, ran_whole, tested in results(suites, args, tags, live_sections):
            # a suite's slices this part ran, told after its name: a slice's seconds are not the suite's work
            label = name + ''.join(' %d/%d' % s for s in slices.get(name, ()))
            if result is None:
                print('%-20s MISSING %s' % (name, ROOT / 'tests' / name), flush=True)
                ok = False
                continue
            if isinstance(result, str):
                print('%-20s NOT RUN%s' % (name, result and ' - the run stopped at its first red suite, %s '
                                                             '(--measure runs on)' % result), flush=True)
                ok = False
                continue
            tally, code, failing, elapsed, crash, groups = result
            # Some tests by their words time only those: kept as the suite's, they planned the
            # falls suite whole into its 300 s cut. A suite cut short - the run stopped at its first
            # red suite, a job killed at its limit - is timed by what ran: test_wasd's 800.8 s stood
            # as 415.8, its next run was one job of 831.6 s and was killed there.
            if ran_whole and name not in slices and not (getattr(args, 'words', None) or {}).get(name):
                seconds[name] = round(elapsed, 1)
            if tally is None:
                print('\n'.join(filter(None, [
                    '%-20s CRASHED exit=%s %.1fs' % (label, code, elapsed),
                    crash])), flush=True)
                ok = False
                crashed += 1
                crashed_names.append(name)
                continue
            passed, failed, skipped, rough = tally
            total_skip += skipped
            approx = approx or rough
            if groups:
                print('%-20s %s' % ('', groups), flush=True)
            ran += 1
            total_pass += passed
            total_fail += failed
            suite_sizes[name] = (passed, failed, skipped)
            failing_lines.extend('%s: %s' % (name, x) for x in failing)
            if failed or code != 0:
                ok = False
            print('%-20s %s, %d failed%s  %.1fs'
                  % (label, '%d passed' % passed, failed,
                     ', %d skipped' % skipped if skipped else '', elapsed), flush=True)
            # a gate part's sharded suite's tests each its seconds: the runner's measure its slices are cut by
            for test, took in (tested.items() if args.part else ()):
                print('%s::%s %.1fs' % (name, test, took), flush=True)

        sizes = {n: p + f + s for n, (p, f, s) in suite_sizes.items()}
        if pool is None:
            counts.record('suites', sizes)
            counts.record('seconds', seconds)
            counts.record('paces', dict.fromkeys(seconds, round(args.host['pace'], 3)))
        # Suites that did not run at all, in checks, from what they came to
        # last time.
        missed, never = counts.missing(
            'suites', [n for n in ALL_SUITES if n not in suite_sizes])
        total_skip += missed
        mark = '~' if approx or never else ''
        print('Total: %s%d  Passed: %d, Skipped: %s%d, Failed: %d, Crashed: %d, '
              '(%d of %d suites ran)'
              % (mark, total_pass + total_fail + total_skip, total_pass,
                 mark, total_skip, total_fail, crashed, ran, len(ALL_SUITES)), flush=True)
        for line in failing_lines:
            print('  ' + line, flush=True)
        if total_fail and any(line.split(':')[0] in NEEDS_BOARD
                              for line in failing_lines):
            print(board_note(), flush=True)
        kept = verified.stamped(args, getattr(args, 'tree_at', None), suites, suite_sizes, crashed_names)
        if kept is not None:
            print('verified: this whole relay kept for the push, %s' % kept, flush=True)
        return 0 if ok else 1
    finally:
        if holding:
            release_model(held)


def _run(args, tags, live_sections):
    """Run what the plan chose, on this host or in warm containers (`--container`), and report it."""
    suites = _suites(args)
    args.tree_at = verified.tree()
    if not args.container:
        args.container_pool = None
        return _run_once(args, suites, tags, live_sections)
    jobs = args.jobs
    code = 0
    for minor in (args.python or [None]):
        with linux_pool.Pool(args.container, python=minor, batons=jobs, arch=args.arch, isa=args.isa,
                             cpu=args.cpu, suites=suites, float_cpus=args.float) as pool:
            args.container_pool, args.jobs = pool, jobs
            code = _run_once(args, suites, tags, live_sections) or code
    args.container_pool = None
    return code


#: What a run stopped on purpose exits with: the shell's convention, distinct
#: from 1 so a caller can tell a suite that failed from a run cut short.
STOPPED = 130


def main(argv=None):
    # The runner must survive what it reports: unencodable output is replaced.
    for stream in (sys.stdout, sys.stderr):
        reconfigure = getattr(stream, 'reconfigure', None)
        if reconfigure is not None:
            reconfigure(errors='replace')
    args = options(argv)
    from tools.dev import ledger
    for line in ledger.clean():
        print(line, flush=True)
    if args.ledger:
        print('\n'.join(ledger.said()))
        return 0
    if args.verify:
        return verified.verify()
    if args.linux:
        from tools.dev import linux
        return linux.main([arg for arg in (sys.argv[1:] if argv is None else argv) if arg != '--linux'])
    if not args.bench:
        # a benchmark's run is not held below the pages: its job object would hold every suite's process there,
        # whatever priority the relay starts it at
        background.lower()
    try:
        chosen = _plan(args)
        if chosen is None:
            return 0
        return _run(args, *chosen)
    except KeyboardInterrupt as stop:
        # Ctrl+C reaches the child suite too - it is in this process group - so
        # what is left to do here is say so and let the finally release the
        # model. A relay whose console is gone stops the same way and says why (focus.relay).
        print('\nstopped%s - the suites after this point did not run' % (': %s' % stop if stop.args else ''))
        return STOPPED
    finally:
        # Every exit path.
        release_model()


if __name__ == '__main__':
    sys.exit(main())
