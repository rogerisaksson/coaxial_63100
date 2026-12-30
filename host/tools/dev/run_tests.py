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
import os
import sys
import time

# The stand-in where no board answers, not an emulator a suite: the emulator's own suite names
# its URLs.
os.environ.setdefault('COAXIAL_FALLBACK', 'simulated')
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.cores import kept_libs
from tools.dev import background, counts, linux_pool, machine_detector, spread, verified
from tools.dev.run_options import options
from tools.dev.runner import results
from tools.dev.scope import plan, hold_model, release_model
from tools.dev.suites import ALL_SUITES, ARITHMETIC, BENCHMARKS, DEFAULT_SUITES, NEEDS_BOARD, ROOT, SHARDED, STRUCTURES
from tools.dev.suites_named import CONFORMANCE, LIVE_MODEL
from tools.dev.suites_views import CAD, DRAWING, WARM_DRAWN
from tools.target import find_board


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


def _asked(args):
    """The suites `args` names or the default ones, the board's and the live model's where asked and here."""
    suites = list(args.file) if args.file else list(BENCHMARKS if args.bench else DEFAULT_SUITES)
    if args.conformance and not args.file:
        suites.append(CONFORMANCE)
    if (args.live and (not args.file or args.smart)
            and LIVE_MODEL not in suites and not args.match):
        suites.append(LIVE_MODEL)
    return [name for name in suites if name not in NEEDS_BOARD] if args.offline or args.container else suites


def _part_of(args, suites):
    """The suites of the part `args.part` of `suites`, a heavy one's slices told in `args.slices`."""
    k, n = args.part
    # whole suites where the run measures them; else a heavy suite's slices in parts apart, each its --shard
    units = machine_detector.parts(suites, n, spread.weights(args.on or spread.REFERENCE),
                                   () if args.measure else SHARDED)[k - 1]
    args.slices = {name: [(i, m) for s, i, m in units if s == name] for name, _i, m in units if m > 1}
    return list(dict.fromkeys(name for name, _i, _k in units))


def asked_suites(args):
    """The ordered suites `args` asks to run, before host or container calibration."""
    suites = _asked(args)
    prepend = not (args.match or args.only or (args.bare and args.file))
    if prepend:
        suites[:0] = [name for name in STRUCTURES if name not in suites]
    if args.on:
        suites = spread.on(args.on, args.seed, suites)
    if args.part:
        suites = _part_of(args, suites)
    if prepend:
        # a part's runner its own processor: each part tells its own arithmetic first - what its platform holds of
        # it (`spread.NOT_YET`: an arm64 Windows lays no robot's world yet, which test_platform builds on)
        left = spread.NOT_YET.get(args.on or spread.REFERENCE, {})
        suites[:0] = [name for name in ARITHMETIC if name not in suites and name not in left]
    return suites


def _drawn(cad=CAD):
    """The coaxial build's mechanism (`coaxial.graphics.mecha_coax.meshes`) built once, its limbs side by side, and kept in `.cache` before
    the suites that draw it run (`suites_views.DRAWN`): out of every suite's timeout, as a container pool's first baton
    draws it (`linux_pool.Pool`). Said not to be, where this Python has no `cad` to draw it with: on an arm64 Windows
    the drawing was asked for, and its traceback read as a fault of a green job."""
    import importlib.util
    import subprocess
    if importlib.util.find_spec(cad) is None:
        print('relay: the robot not drawn here: this Python has no %s - none is made for an arm64 Windows '
              '(.github/withheld.txt), elsewhere setup lays it (host/requirements.txt)' % cad, flush=True)
        return
    started = time.monotonic()
    run = subprocess.run([sys.executable, '-X', 'utf8', '-c', DRAWING], cwd=ROOT, capture_output=True, text=True,
                         env=dict(os.environ, PYTHONPATH=str(ROOT)), encoding='utf-8', errors='replace')
    print('relay: the robot drawn once in %.1f s%s' % (time.monotonic() - started, '' if run.returncode == 0 else
                                                       ', its fault: ' + run.stderr.strip()[-200:]), flush=True)


class _Tally:
    """What a run's suites came to, each told as it ends."""

    def __init__(self, args):
        self.args, self.slices, self.words = args, getattr(args, 'slices', None) or {}, getattr(args, 'words', None) or {}
        self.passed = self.failed = self.skipped = self.ran = 0
        self.crashed, self.sizes, self.seconds, self.failing, self.unmeasured = [], {}, {}, [], []
        self.approx, self.ok, self.began = False, True, time.time()

    def take(self, name, result, ran_whole, tested):
        """The suite `name`'s `result` told and counted: None where its file is missing, why where it did not run."""
        if result is None or isinstance(result, str):
            print('%-20s MISSING %s' % (name, ROOT / 'tests' / name) if result is None else
                  '%-20s NOT RUN%s' % (name, result and ' - the run stopped at its first red suite, %s '
                                                       '(--measure runs on)' % result), flush=True)
            self.ok = False
            return
        tally, code, _failing, elapsed, crash, _groups = result
        # a suite's slices this part ran, told after its name: a slice's seconds are not the suite's work
        label = name + ''.join(' %d/%d' % s for s in self.slices.get(name, ()))
        # Some tests by their words time only those: kept as the suite's, they planned the
        # falls suite whole into its 300 s cut. A suite cut short - the run stopped at its first
        # red suite, a job killed at its limit - is timed by what ran: test_wasd's 800.8 s stood
        # as 415.8, its next run was one job of 831.6 s and was killed there. A run that skipped
        # or crashed did less than the suite's work, its record forgotten: test_pace's skip on
        # Windows, 0.3 s, laid its limit in a container at the 300 s floor, the table's 6457 s.
        measures = ran_whole and name not in self.slices and not self.words.get(name)
        if measures and tally is not None and not tally[2]:
            self.seconds[name] = round(elapsed, 1)
        elif measures:
            self.unmeasured.append(name)
        if tally is None:
            print('\n'.join(filter(None, ['%-20s CRASHED exit=%s %.1fs' % (label, code, elapsed), crash])), flush=True)
            self.ok = False
            self.crashed.append(name)
            return
        self._count(name, label, result)
        # a gate part's sharded suite's tests each its seconds: the runner's measure its slices are cut by
        for test, took in (tested.items() if self.args.part else ()):
            print('%s::%s %.1fs' % (name, test, took), flush=True)

    def _count(self, name, label, result):
        """The checks of a suite that ran to its end, added to the run's and told under its `label`."""
        (passed, failed, skipped, rough), code, failing, elapsed, _crash, groups = result
        self.approx = self.approx or rough
        if groups:
            print('%-20s %s' % ('', groups), flush=True)
        self.ran, self.passed, self.failed, self.skipped = (
            self.ran + 1, self.passed + passed, self.failed + failed, self.skipped + skipped)
        self.sizes[name] = (passed, failed, skipped)
        self.failing.extend('%s: %s' % (name, x) for x in failing)
        self.ok = self.ok and not failed and code == 0
        print('%-20s %s, %d failed%s  %.1fs'
              % (label, '%d passed' % passed, failed,
                 ', %d skipped' % skipped if skipped else '', elapsed), flush=True)

    def total(self):
        """The run told whole: suites that did not run at all in checks, from what they came to last time."""
        missed, never = counts.missing('suites', [n for n in ALL_SUITES if n not in self.sizes])
        skipped, mark = self.skipped + missed, '~' if self.approx or never else ''
        print('Total: %s%d  Passed: %d, Skipped: %s%d, Failed: %d, Crashed: %d, '
              '(%d of %d suites ran)'
              % (mark, self.passed + self.failed + skipped, self.passed,
                 mark, skipped, self.failed, len(self.crashed), self.ran, len(ALL_SUITES)), flush=True)
        built = kept_libs.compiled(kept_libs.OUT, self.began)
        print('C: %d libraries compiled, %.0f s of it%s' % (len(built), sum(made.seconds for made in built),
                                                          ': ' + ', '.join(made.file for made in built) if built else ''), flush=True)
        for line in self.failing:
            print('  ' + line, flush=True)
        if self.failed and any(line.split(':')[0] in NEEDS_BOARD for line in self.failing):
            print(board_note(), flush=True)


def frames(platform):
    """Why the robot's eyes draw few frames on this run, told to its suites in their environment (`spread.FRAMES`), or
    None: a platform's as its row says it (`spread.Platform.frames`) - one that draws every frame none, the reference's
    whatever the environment held -, a desk's run on no platform what its environment says."""
    if not platform:
        return os.environ.get(spread.FRAMES)
    why = spread.PLATFORMS[platform].frames
    if why:
        os.environ[spread.FRAMES] = why
    else:
        os.environ.pop(spread.FRAMES, None)
    return os.environ.get(spread.FRAMES)


def _hosted(args, suites, pool):
    """Where the run goes - this host, or the containers of `pool` -, measured and told with the tree and the part."""
    if pool is None:
        told = args.jobs
        args.host = machine_detector.host(told)
        args.jobs = args.host['width']
        # untold, as many as the width may be set to as the relay runs (focus.relay); a runner's, the width it does most
        # work at: let in past it by what is busy, an EPYC 7763's two threads more ran each job at half its pace
        args.batons = told or (args.jobs if background.runner() else None)
    else:
        args.host = pool.host
        args.jobs = pool.width
    print(machine_detector.said(args.host), flush=True)
    print('tree: %s' % (pool.workdir if pool is not None else ROOT.parent), flush=True)
    if args.frames:
        print('relay: the eyes draw few frames%s - %s' % (' on %s' % args.on if args.on else '', args.frames), flush=True)
    if args.part:
        k, n = args.part
        told = ' on %s, seed %d' % (args.on, args.seed) if args.on else ''
        print('part %d of %d%s: %d suites - %s' % (k, n, told, len(suites), ', '.join(suites)), flush=True)
    if pool is None and set(suites) & set(WARM_DRAWN):
        _drawn()


def _run_once(args, suites, tags, live_sections):
    """Run `suites` on `args.host` (or `args.container_pool` when set) and print one deterministic tally."""
    pool = getattr(args, 'container_pool', None)
    _hosted(args, suites, pool)
    # The model is held here, released in the finally.
    held = hold_model(args.model) if LIVE_MODEL in suites and pool is None else None
    try:
        run = _Tally(args)
        for name, result, ran_whole, tested in results(suites, args, tags, live_sections):
            run.take(name, result, ran_whole, tested)
        if pool is None:
            counts.record('suites', {n: sum(size) for n, size in run.sizes.items()})
        # each whole suite's seconds and the pace they were run at, a container relay's in a record of its own
        timed = None if pool is None else counts.CONTAINER
        counts.record('seconds', run.seconds, timed)
        counts.record('paces', dict.fromkeys(run.seconds, round(args.host['pace'], 3)), timed)
        for section in ('seconds', 'paces'):
            counts.forget(section, run.unmeasured, timed)
        run.total()
        kept = verified.stamped(args, getattr(args, 'tree_at', None), suites, run.sizes, run.crashed)
        if kept is not None:
            print('verified: this whole relay kept for the push, %s' % kept, flush=True)
        return 0 if run.ok else 1
    finally:
        if LIVE_MODEL in suites and pool is None:
            release_model(held)


def _run(args, tags, live_sections):
    """Run what the plan chose, on this host or in warm containers (`--container`), and report it."""
    suites = asked_suites(args)
    args.tree_at = verified.tree()
    args.frames = frames(args.on)          # before a container is laid: its environment carries it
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
    args = options(argv, (__doc__ or '').splitlines()[0])
    from tools.dev import ledger
    for line in ledger.clean():
        print(line, flush=True)
    if args.ledger:
        return ledger.shown(args.tune)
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
        chosen = plan(args)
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
