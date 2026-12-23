"""The robot's compile before its page (`tools.sim.warmed`), its builds' fallbacks: test_quick's."""
import os
import sys

from tools.dev.job_limit import bounded

#: How long the compile's process and the UI's process are waited for to tell their processors, s by hand - in a
#: relay's job what is left of its limit (`job_limit.bounded`): a cold interpreter's start and its imports.
SPREAD_S, UI_S = 120.0, 30.0
#: How long the builds before the fallback's and the fallback's own are waited for, s by hand (`job_limit.bounded`):
#: the fallback's is queued on the builds' pool behind any real compiler's run.
SETTLED_S, FALLBACK_S = 60.0, 15.0


class _Told:

    """A build's done that tells each wait asked of it and waits none: the beats `warmed.built` waits, its own clock."""

    def __init__(self, asked):
        self.asked, self.landed = asked, False

    def is_set(self):
        return self.landed

    def set(self):
        self.landed = True

    def wait(self, timeout=None):
        self.asked.append(timeout)
        return self.landed


def test_the_robots_compile_says_each_build_as_it_lands(report, c):
    """The robot's compile before its page (`tools.sim.warmed.built`): a line a beat while no build lands, each build
    counted as it lands in any order, on the cores they are built on, the strip's share crept from its low to its
    high. Told only as the list's first landed, the page stood on [STANDING] 57 s and was taken for hung. The beats
    are the waits the compile asks of the builds' events (`_Told`), its own clock."""
    from tools.cores import held
    from tools.sim import warmed
    asked, beat = [], 0.05
    jobs = [{'done': _Told(asked)} for _ in range(3)]
    lines = warmed.built('standing', 0.125, 0.25, jobs, beat=beat)
    said = [next(lines) for _ in range(4)]
    quiet = list(asked)
    for k in (2, 0, 1):
        jobs[k]['done'].set()
        said.append(next(lines))
    said += list(lines)
    told = ['STANDING: %d OF 3 BUILT ON %d CORES' % (n, held.WIDTH[0]) for n in (0, 0, 0, 0, 1, 2, 3)]
    report.check('the robot\'s compile says a line a beat while no build lands (4 on waits of %s s), then each build '
                 'as it lands, in any order, on its cores' % ', '.join('%.2f' % s for s in quiet),
                 [text for _share, text in said] == told and quiet == [beat] * 3, ' | '.join(t for _s, t in said))
    report.check('its strip\'s share crept from its errand\'s low to its high as the builds land',
                 [share for share, _text in said] == [0.125] * 4 + [0.125 + 0.125 * n / 3 for n in (1, 2, 3)],
                 ' '.join('%.4f' % share for share, _text in said))


#: The compile's process as its page starts it, on the page's core till it spreads: its processors before and after,
#: those free off the page's core and SMT siblings.
SPREAD = ('import sys; from machine.process import placed; from tools.sim import warmed; sys.stdin.readline(); '
          'was = placed.now(); warmed.spread(); '
          'print("%x %x %x" % (was, placed.now(), placed.free_processors()), flush=True)')


def test_the_robots_compile_leaves_its_pages_core(report, c):
    """The compile the robot's page starts (`tools.sim.warmed.spread`), started on a core as the page holds one and
    told to float as the page tells it: on one processor per free physical core off the page's core once it spreads -
    neither trapped on the page's core nor contending across SMT siblings."""
    import subprocess
    from machine.process import placed
    base = 64 + (os.getpid() % 256) * 4 if sys.platform == 'win32' else 64
    c1, c2, c3 = (1 << (base + k) for k in range(3))
    synth = ([(0, 1), (0, c1), (0, c2), (0, c3)], [1 | c1 | c2 | c3])
    h_page = placed.take_mask(c3, 'core')
    try:
        free_one = placed.free_processors(synth)
        h_rest = [placed.take_mask(c1, 'core'), placed.take_mask(c2, 'core')]
        try:
            free_all = placed.free_processors(synth)
        finally:
            for h in h_rest:
                placed.free(h)
    finally:
        placed.free(h_page)
    report.check('free_processors excludes processor 0 and claimed cores, falling back to non-loop cores when saturated',
                 h_page is not None and free_one == (c1 | c2) and free_all == (c1 | c2 | c3),
                 'free_one %x, free_all %x' % (free_one, free_all))
    cores = placed.cores()
    mask, holding = placed.claim()
    if not mask or len(cores) < 3:
        placed.free(holding)
        report.skip('the robot\'s compile leaves its page\'s core', 'this host tells none to bind, or none is free')
        return
    env = dict(os.environ, PYTHONPATH=os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
               **{placed.FLOAT: '1'})
    wait_s, said = bounded(SPREAD_S), []
    try:
        with subprocess.Popen([sys.executable, '-X', 'utf8', '-c', SPREAD], stdin=subprocess.PIPE,
                              stdout=subprocess.PIPE, text=True, env=env) as child:
            bound = placed.bind(child.pid, mask)
            try:
                said = child.communicate('\n', timeout=wait_s)[0].split()
            except subprocess.TimeoutExpired:
                child.kill()
    finally:
        placed.free(holding)
    was, now, given = (int(x, 16) for x in said) if len(said) == 3 else (0, 0, -1)
    no_smt = all(((now & core) & ((now & core) - 1)) == 0 for core in cores)
    report.check('the robot\'s compile started on its page\'s core spreads onto 1 thread per free physical core off '
                 'the page\'s core: %d processors of %d, from %d' % (bin(now).count('1'), bin(given).count('1'),
                                                                     bin(was).count('1')),
                 bound and was == mask and now == given and bool(now & ~mask) and no_smt,
                 '%x -> %x of %x (mask %x)' % (was, now, given, mask) if said else 'no word in %.0f s' % wait_s)
    ui_env = dict(os.environ, PYTHONPATH=os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    ui_wait_s = bounded(UI_S)
    with subprocess.Popen(
        [sys.executable, '-X', 'utf8', '-c',
         'from machine.process import placed; ok = placed.placed(ui=True); '
         'cored = placed._CORED[1] if len(placed._CORED) > 1 else 0; '
         'taken = int(placed.taken(cored, "core")) if cored else 1; '
         'print("%x %x %x %x %x" % (ok, placed.now(), placed.free_processors(), cored, taken), flush=True)'],
        stdout=subprocess.PIPE, text=True, env=ui_env) as ui_child:
        try:
            ui_said = (ui_child.communicate(timeout=ui_wait_s)[0] or '').split()
        except subprocess.TimeoutExpired:
            ui_child.kill()
            ui_said = []
    ui_ok, ui_now, ui_free, ui_cored, ui_taken = (int(x, 16) for x in ui_said) if len(ui_said) == 5 else (0,) * 5
    no_smt_ui = all(((ui_now & core) & ((ui_now & core) - 1)) == 0 for core in cores)
    no_smt_free = all(((ui_free & core) & ((ui_free & core) - 1)) == 0 for core in cores)
    report.check('terminal UX placement keeps child/loader mask free of SMT sibling contention and reserves its UI core',
                 bool(ui_ok and ui_now and ui_free and ui_taken and no_smt_ui and no_smt_free),
                 'ui %x, free %x, cored %x, taken %d' % (ui_now, ui_free, ui_cored, ui_taken) if ui_said
                 else 'no word in %.0f s' % ui_wait_s)


def test_the_compiles_strip_keeps_time(report, c):
    """The strip over the robot's compile (`terminal.ui.stage.strip`) shows the time its step has stood: a step's
    text a minute unchanged still ticks, not a page taken for hung. The court's clock is stated (`get_time`): the
    step's time is the clock's, read as the strip is drawn."""
    import io
    from rich.console import Console
    from terminal.ui import stage
    court = Console(file=io.StringIO(), width=100, color_system=None, theme=stage.THEME, get_time=lambda: 65.0)
    bar = stage.strip(court)
    bar.add_task('STANDING: 0 OF 25 BUILT ON 28 CORES', total=100)
    bar.tasks[0].start_time = bar.get_time() - 65.0
    with court.capture() as cap:
        court.print(bar.get_renderable())
    shown = cap.get().strip()
    report.check('the compile\'s strip ticks: a step stood 65 s shows 0:01:05 beside its text',
                 '0:01:05' in shown and '[STANDING: 0 OF 25 BUILT ON 28 CORES]' in shown, shown[-64:])


def _cold_probe(x):
    return x + 1.0


def test_warm_only_and_cache_fallbacks(report, c):
    """`barrier.ahead(..., warm_only=True)` skips cold hulls, `kept.keep_shape` removes its temp file on replace
    failure, and `held.building` falls back to rebuilding when loading a cached library raises `OSError`."""
    import hashlib
    from machine.law import barrier
    from tools.cores import bodied, held, kept
    held.settled(bounded(SETTLED_S))
    cold_left, cold_part = [11, 12], bodied.on_shapes(_cold_probe, 'cold_probe', (0,))
    barrier.ahead(cold_part, cold_left, warm_only=True)
    bad_path, orig_replace = kept.shape_file(cold_part.at), os.replace
    stale = '%s.%d' % (bad_path, os.getpid())
    try:
        os.replace = lambda _a, _b: (_ for _ in ()).throw(PermissionError('busy'))
        kept.keep_shape(cold_part.at, ((3,),))
    finally:
        os.replace = orig_replace
    src, tag = 'void dummy_fallback(void) {}\n', 'dummy_fallback'
    orig_cached, orig_loaded, orig_built = held.cached_path, held.loaded, held.built
    rebuilt = []
    try:
        held.cached_path = lambda s, n, m: 'missing_cached.so' if n == tag else orig_cached(s, n, m)
        held.loaded = lambda p, n, batch=False, solves=False: (
            ((_ for _ in ()).throw(OSError('pruned')) if p == 'missing_cached.so'
             else (rebuilt.append(p) or (None, None))) if n == tag
            else orig_loaded(p, n, batch=batch, solves=solves))
        held.built = lambda s, n, m, h=None: 'rebuilt.so' if n == tag else orig_built(s, n, m, h)
        job = held.building(src, tag, False)
        wait_s = bounded(FALLBACK_S)
        job['done'].wait(wait_s)
    finally:
        held.cached_path, held.loaded, held.built = orig_cached, orig_loaded, orig_built
        held.BUILDING.pop(hashlib.sha1(src.encode()).hexdigest(), None)
    report.check('warm_only leaves cold hulls untraced, keep_shape removes temp on error, held retries on OSError',
                 cold_left == [11, 12] and not cold_part and not os.path.exists(stale)
                 and job['done'].is_set() and 'why' not in job and rebuilt == ['rebuilt.so'],
                 'left=%s stale=%s rebuilt=%s why=%s; its build done %s, waited for %.0f s at the most'
                 % (cold_left, os.path.exists(stale), rebuilt, job.get('why'), job['done'].is_set(), wait_s))
