#!/usr/bin/env python3
"""The gate's suites over its platforms (`tools.dev.spread`). Every one on the reference each run, another run of each
in turn - by the run's seed, never by dice -, the parity suites on the robot's C's other targets every run; the
machines shared so that the longest ends first; the suites that do not run on a platform yet, each with its reason
(`tools.dev.spread_left`); and each machine's part of equal work, every suite once (`tools.dev.machine_detector.parts`),
as gate.yml's workflow job hands them out (`tools.dev.workflow`)."""
import fnmatch
import os
import pathlib
import re
import sys
import types

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from tools.dev import spread as _spread
from tools.dev.focus import chosen
from gynoid_kit import Report
import spread_given_kit
from spread_handed_kit import (test_a_commit_s_set_is_handed_on, test_a_library_is_built_for_both_sets,
                               test_a_red_job_stops_the_run, test_a_stopped_red_gate_is_kept)
from spread_machines_kit import SEEDS, test_a_runner_is_laid_by_runners, test_the_machines_end_together

PYTHONS = ['3.12', '3.14']


def _where(name):
    """The platforms suite `name` meets on its tour (`spread.tour`)."""
    return set().union(*_spread.tour(name))


def _units_once(parts, names):
    """Whether `parts` hold each of `names` whole in one or its slices each once, every part in the names' order."""
    units = sum(parts, [])
    cuts = {name: k for name, _i, k in units}
    return (sorted(units) == sorted((name, i, k) for name, k in cuts.items() for i in range(1, k + 1))
            and sorted(cuts) == sorted(names)
            and all(part == sorted(part, key=lambda u: (names.index(u[0]), u[1])) for part in parts))


def test_the_gate_s_parts_cover_its_suites(report):
    """`machine_detector.parts`: the offline suites in n parts - a suite whole in one, or a heavy shardable one's
    slices each in one, every slice once - in the given order, the parts' work apart by one unit's and the drawing's at
    most, the robot drawn in as few parts as that leaves; a slice's
    its share of its tests' work, the same split asked twice; a slice's shards and the slices together the suite's
    tests each once, bins of its tests' work within one test's of each other (`runner.jobs`, `focus.picked`)."""
    from tools.dev import focus, machine_detector, spread
    offline = list(spread.OFFLINE)
    work = machine_detector.weights()
    held, loads = [], []
    for n in (1, 8, 20):
        parts = machine_detector.parts(offline, n)
        loads = machine_detector.loads(parts, work)
        heaviest = max(machine_detector.held(s, i, k, work) for s, i, k in sum(parts, [])) + work.get(machine_detector.DRAWING, 0.0)
        held.append(len(parts) == n and _units_once(parts, offline) and max(loads) - min(loads) <= heaviest
                    and parts == machine_detector.parts(offline, n))
    report.check('each suite whole in one of n parts or its slices each once, in order, the parts within one unit of '
                 'each other, the split the same asked twice', all(held), '%s; %s' % (held, [round(l) for l in loads]))
    from tools.dev.suites_views import WARM_DRAWN
    drawn = [sum(any(u[0] in WARM_DRAWN for u in part) for part in machine_detector.parts(offline, 11, dict(work, drawn=cost)))
             for cost in (0.0, 1000.0)]
    report.check('the robot drawn in fewer parts where the drawing is dear', drawn[1] < drawn[0], drawn)
    tests = [types.SimpleNamespace(__name__='test_%02d' % t) for t in range(11)]
    weighed = {'%02d' % t: float(t * t) for t in range(1, 11)}    # one unweighed: the mean of the rest
    cut = {(k, m): [[focus.picked(tests, ['--shard', '%d/%d' % (i, k), '--shard', '%d/%d' % (j, m)], weighed)
                     for j in range(1, m + 1)] for i in range(1, k + 1)] for k in (1, 2, 3) for m in (1, 2, 5)}
    covered = all(sorted(t.__name__ for s in bins for b in s for t in b) == [t.__name__ for t in tests]
                  for bins in cut.values())
    sums = [sum(weighed.get(t.__name__[5:], 38.5) for b in s for t in b) for s in cut[(3, 1)]]
    report.check("a slice's shards and the slices together the suite's tests, each once, a suite's slices within its "
                 "heaviest test's work of each other", covered and max(sums) - min(sums) <= 100.0, str(sums))


def test_every_suite_visits_every_platform(report):
    """`spread.visited`, `spread.on`: every suite on the reference at every seed, and somewhere else too; in any TOUR
    seeds on end on every platform it holds on, in twice that on both Pythons there; the parity suites on the C's other
    targets every time; the same seed the same places, a tour later the same again."""
    from tools.dev import spread
    visits = {seed: spread.visited(spread.OFFLINE, seed) for seed in SEEDS}
    runs = list(SEEDS)
    tours = [runs[k:k + spread.TOUR] for k in range(len(runs) - spread.TOUR + 1)]
    missed = [(name, tour[0]) for name in spread.OFFLINE for tour in tours
              if not _where(name) <= set().union(*(visits[seed][name] for seed in tour))]
    report.check('every suite on every platform it holds on in any %d runs on end' % spread.TOUR, not missed, missed[:5])
    twice = runs[:2 * spread.TOUR]
    one = [(name, p) for name in spread.OFFLINE for p in _where(name)
           if len({spread.python_of(p, seed, PYTHONS) for seed in twice if p in visits[seed][name]}) < len(PYTHONS)]
    report.check('... and on both Pythons there in twice that', not one, one[:5])
    alone = [(name, seed) for seed in SEEDS for name in spread.OFFLINE if spread.tour(name) and not visits[seed][name]]
    whole = all(spread.on(spread.REFERENCE, seed) == list(spread.OFFLINE) for seed in SEEDS)
    report.check('every suite on the reference at every seed, its second run somewhere else, on the other Python', whole and not alone
                 and all(spread.python_of(spread.REFERENCE, seed, PYTHONS) != spread.python_of(p, seed, PYTHONS)
                         for seed in SEEDS for p in spread.FIXED + spread.TURNS), alone[:5])
    fixed = [(name, p, seed) for seed in SEEDS for name in spread.PARITY for p in spread.FIXED
             if name not in spread.NOT_YET.get(p, {}) and p not in visits[seed][name]]
    report.check("the robot's C beside its Python on %s every run" % ' and '.join(spread.FIXED), not fixed, fixed[:5])
    report.check('the same seed the same places, a tour later the same again',
                 all(visits[seed] == spread.visited(spread.OFFLINE, seed) for seed in SEEDS)
                 and all(visits[seed] == visits[seed + spread.TOUR] for seed in runs[:-spread.TOUR]))


def test_a_suite_left_off_a_platform_has_its_reason(report):
    """`spread_left.NOT_YET`: each row a suite of the offline gate on a platform beside the reference, why it does not
    hold there and what it would take, in words; it runs there at no seed, and its second run goes on elsewhere."""
    from tools.dev import spread
    rows = [(p, name, *told) for p, left in spread.NOT_YET.items() for name, told in left.items()]
    stray = [row[:2] for row in rows if row[0] not in spread.PLATFORMS or row[0] == spread.REFERENCE or row[1] not in spread.OFFLINE]
    report.check('each row a suite of the gate, on a platform beside the reference', not stray, stray)
    bare = [row[:2] for row in rows if len(row) != 4 or any(len(words.split()) < 4 for words in row[2:])]
    report.check('each with its reason and its way off the list, in words', not bare, bare)
    there = [(p, name) for p, name, *_ in rows for seed in SEEDS if name in spread.on(p, seed)]
    gone = [name for _p, name, *_ in rows if not spread.tour(name)]
    report.check('... on that platform at no seed, its second run elsewhere', not there and not gone, (there[:5], gone))


def test_a_machine_runs_what_the_gate_lays(report):
    """A machine of the gate asked again by its platform, its seed and its part (`run_tests.py --on --seed --part`) runs
    what `spread.parts` lays, this machine's arithmetic first; gate.yml's workflow job (`workflow.plan`) hands out its
    defaults stated once: twenty machines every one taken, each platform's parts each once, the reference whole on one
    Python and the others on the next; fewer machines fewer parts."""
    from tools.dev import run_tests, spread, suites, workflow
    wrong = []
    for seed in SEEDS[:spread.TOUR]:
        for platform, n in spread.machines(18, seed).items():
            for k, part in enumerate(spread.parts(platform, seed, n), 1):
                args = run_tests.options(['--offline', '--on', platform, '--seed', str(seed), '--part', '%d/%d' % (k, n)])
                ran = run_tests.asked_suites(args)
                units = [(name, i, m) for name in ran for i, m in args.slices.get(name, [(1, 1)])]
                laid = [(name, 1, 1) for name in suites.ARITHMETIC
                        if name not in {u[0] for u in part} and name not in spread.NOT_YET.get(platform, {})] + part
                wrong += [] if units == laid else [(seed, platform, k, n)]
    report.check("each machine's command line runs its part, the arithmetic its platform holds first", not wrong, wrong[:5])
    gate = (pathlib.Path(__file__).resolve().parents[2] / '.github' / 'workflows' / 'gate.yml').read_text(encoding='utf-8')
    told = dict(re.findall(r"^\s+(MACHINES|PYTHONS|PRESETS): \$\{\{ inputs\.\w+ \|\| '([^']*)' \}\}", gate, re.M))
    laid = workflow.plan(told.get('MACHINES', 0), told.get('PYTHONS', ''), told.get('PRESETS', ''), SEEDS[0])
    arch = workflow.others(laid)
    of = {p: [(row['part'], row['n']) for row in arch if row['platform'] == p] for p in {r['platform'] for r in arch}}
    of[spread.REFERENCE] = [(row['part'], row['n']) for row in workflow.reference(laid)]
    report.check("gate.yml's defaults stated once, twenty machines every one taken, each platform's parts each once",
                 len(told) == 3 and laid['jobs'] == int(told.get('MACHINES', 0)) == 20
                 and all(rows == [(k, len(rows)) for k in range(1, len(rows) + 1)] for rows in of.values()), (told, of))
    held = [{row['python'] for row in rows} for rows in (workflow.reference(laid), arch)]
    report.check('the reference whole on one Python, the others on the next', held[0] | held[1] == set(told.get('PYTHONS', '').split())
                 and len(held[0]) == len(held[1]) == 1, held)
    wired = ('include: ${{ fromJSON(needs.workflow.outputs.x86) }}', spread_given_kit.ROWS,
             'preset: ${{ fromJSON(needs.workflow.outputs.presets) }}',
             'SEED: ${{ inputs.seed || github.run_number }}',
             'runs-on: ${{ matrix.runner }}',
             '--on ${{ matrix.platform }} --seed ${{ needs.workflow.outputs.seed }} --part ${{ matrix.part }}/${{ matrix.n }}',
             '--on ${{ matrix.platform }} --seed "$SEED" --part ${{ matrix.part }}/${{ matrix.n }}')
    report.check("gate.yml's matrices, seed and command lines off the plan", all(w in gate for w in wired),
                 [w for w in wired if w not in gate])
    named = {line.strip() for line in gate.splitlines() if line.startswith('    name:') and '${{' in line}
    report.check("a matrix's job is named by its row and no more, its matrix saying the rest; no other job's name is "
                 'reckoned: a job its if skips shows the name as written',
                 named == {spread_given_kit.NAMED.strip(), 'name: ${{ matrix.preset }}'}, named)
    asked = set(re.findall(r'needs\.workflow\.outputs\.(\w+)', gate))
    given = set(re.findall(r'^      (\w+): \$\{\{ steps\.laid\.outputs\.\1 \}\}$', gate, re.M))
    report.check("every output of the workflow job a job reads is one it gives, every one it lays", asked <= given
                 and set(laid) - {'jobs'} <= given, (asked - given, set(laid) - given))
    fewer = workflow.plan(10, '3.12', 'Release', 7)
    report.check('fewer machines fewer parts; one Python, both runs on it', fewer['jobs'] == 10
                 and len(workflow.reference(fewer)) < len(workflow.reference(laid))
                 and {row['python'] for row in fewer['x86'] + workflow.others(fewer)} == {'3.12'}, fewer['jobs'])


def test_a_run_carries_what_it_built(report):
    """`carried.union`: the jobs' build folders, each packed with its files' times (`carried.unpacked`), laid as one -
    of each library's kind the newest, none a week old, no half-built one; the key's stem names the machine's system,
    processor and compiler; gate.yml restores it before the suites and keeps a push's after them."""
    import tarfile
    import tempfile
    import time
    from unittest import mock
    from tools.dev import carried, workflow
    now = time.time()
    with tempfile.TemporaryDirectory() as top:
        tars = []
        for k, files in enumerate(({'wbc_aaaaaaaaaaaa.so': 3600, 'wbc_aaaaaaaaaaaa.so.warnings': 3600,
                                    'isa_cccccccccccc.so': 9 * 86400, 'native_1.flags': 60},
                                   {'wbc_bbbbbbbbbbbb.so': 60, 'wbc_bbbbbbbbbbbb.so.warnings': 60,
                                    'regressor_14b074ea8b67_865d70b9b63c.so': 60, 'wbc_dddddddddddd.so.building': 1,
                                    'quick_cp312_aaaaaaaaaaaa.so': 3600, 'quick_cp314_bbbbbbbbbbbb.so': 60,
                                    'libm_eeeeeeeeeeee.dll': 120, 'libm_10116_5236.dll': 1,
                                    'libm_10116_5236.dll-libm.gcda': 1, 'servo_111111111111.so': 7200,
                                    'servo.so': 5, 'compiled.log': 5, 'part_222222222222.so': 6 * 86400,
                                    'part_333333333333.so': 60, 'part_444444444444.so': 86400,
                                    'read_646520489954_498101501236.so': 3600})):     # its digests by chance no letter
            folder = os.path.join(top, 'job%d' % k, 'hosttest')
            os.makedirs(folder)
            for name, age in files.items():
                with open(os.path.join(folder, name), 'w', encoding='utf-8') as f:
                    f.write(name)
                os.utime(os.path.join(folder, name), (now - age, now - age))
            tars.append(os.path.join(top, 'job%d.tar' % k))
            with tarfile.open(tars[-1], 'w') as tar:
                tar.add(folder, 'hosttest')
        laid = carried.union(os.path.join(top, 'out'), carried.unpacked(tars, os.path.join(top, 'in')))
        tight, turned = [], []
        for into, backwards in ((tight, False), (turned, True)):        # a file system lists a folder in an order of its own
            with mock.patch('os.listdir', lambda folder, real=os.listdir, turn=backwards: sorted(real(folder), reverse=turn)):
                into += carried.union(os.path.join(top, 'tight%d' % backwards),
                                      carried.unpacked(tars, os.path.join(top, 'in')), most_b=60)
        folders = [os.path.join(top, 'kinds', str(k)) for k in range(4)]
        for k, (folder, kind) in enumerate(zip(folders, ('avx2', 'avx512', 'avx2', 'own'))):
            os.makedirs(folder)
            for name, said in (('carried.key', kind), ('wbc_%012x.so' % k, kind)):
                with open(os.path.join(folder, name), 'w', encoding='utf-8') as f:
                    f.write(said)
        kinds = [os.path.basename(f) for f in carried.alike(folders)]
        other = carried.union(os.path.join(top, 'other'), folders)
    report.check("of each library's kind those in use with what their builds warned - one name's two sets of flags both, one "
                 "left days ago for other code not -, none too old, nothing half-built, no process's own nor one with no digest, each "
                 "Python's own extension, the rest kept", laid == [
                     'isa_cccccccccccc.so', 'libm_eeeeeeeeeeee.dll', 'native_1.flags', 'part_333333333333.so', 'part_444444444444.so',
                     'quick_cp312_aaaaaaaaaaaa.so', 'quick_cp314_bbbbbbbbbbbb.so', 'read_646520489954_498101501236.so',
                     'regressor_14b074ea8b67_865d70b9b63c.so',
                     'servo_111111111111.so', 'wbc_aaaaaaaaaaaa.so', 'wbc_aaaaaaaaaaaa.so.warnings', 'wbc_bbbbbbbbbbbb.so',
                     'wbc_bbbbbbbbbbbb.so.warnings'], laid)
    report.check('past its room a set keeps the libraries last used, and every other file, in whatever order they are listed',
                 len(tight) < len(laid) and 'native_1.flags' in tight and 'isa_cccccccccccc.so' not in tight
                 and 'quick_cp314_bbbbbbbbbbbb.so' in tight and turned == tight, (tight, turned))
    report.check("one kind of machine's builds alone make an entry: those of the key most jobs hold", kinds == ['0', '2']
                 and other == ['carried.key', 'wbc_%012x.so' % 0, 'wbc_%012x.so' % 2], (kinds, other))
    stem = carried.key().split('-')
    gate = (pathlib.Path(__file__).resolve().parents[2] / '.github' / 'workflows' / 'gate.yml').read_text(encoding='utf-8')
    wired = ('restore-keys: ${{ steps.carried.outputs.key }}-', 'key: ${{ steps.laid.outputs.key }}-${{ github.run_id }}',
             'include: ${{ fromJSON(needs.workflow.outputs.kinds) }}', "CARRY: ${{ (github.event_name == 'push' || inputs.carry)")
    kept = ('python3 host/tools/dev/carried.py union build/hosttest carried.tar',
            'key: ${{ steps.carried.outputs.key }}-${{ github.run_id }}')
    laid_first, suites = 'run: python tools/dev/environment.py cores', 'run: python tools/dev/run_tests.py --offline --on'
    before = [job.rfind('path: build/hosttest') < job.rfind(laid_first) for job in gate.split(suites)[:-1]]
    report.check('gate.yml lays the cores side by side in each job with suites, what was carried taken and no suite begun',
                 before == [True, True] and gate.count(laid_first) == len(before), (before, gate.count(laid_first)))
    named, taken = 'name: carried-${{ matrix.carries }}\n', 'pattern: carried-${{ matrix.platform }}-part-*'
    mixed = [(a, b) for a in _spread.PLATFORMS for b in _spread.PLATFORMS if a != b
             and fnmatch.fnmatch('carried-' + workflow.carries(b, 1), 'carried-%s-part-*' % a)]
    report.check("a platform's builds are taken by a name no other platform's fits, but the reference's second row's by the "
                 "reference's: one save under their one key", gate.count(named) == 2 and taken in gate
                 and mixed == [(_spread.REFERENCE, _spread.ALSO)]
                 and all(_spread.ALSO not in {k['platform'] for k in workflow.plan(20, '3.12 3.14', 'Debug', seed, 'true')['kinds']}
                         for seed in range(6)), (gate.count(named), mixed))
    report.check("the key's stem: c, the system, the processor, the compiler's digest; gate.yml restores and keeps it, a "
                 "row run in a run of its own by the same union of its own build",
                 len(stem) == 4 and stem[0] == 'c' and len(stem[3]) == 12 and gate.count(wired[0]) == 2
                 and all(w in gate for w in wired + kept), (stem, [w for w in wired + kept if w not in gate]))
    with tempfile.TemporaryDirectory() as top:
        src_a, src_b, out_m = (os.path.join(top, d) for d in ('a', 'b', 'out'))
        for folder, age, tag in ((src_a, 3600, '1111111111111111'), (src_b, 60, '2222222222222222')):
            for name in ('compiled/mecha_coax_%s.npz' % tag, 'compiled/mecha_coax_coax_sources.json', 'compiled/mecha_coax_%s_trunk.npz' % tag,
                         'compiled/gynoid_body_%s.pkl' % tag, 'compiled/face_term_%s.npz' % tag, 'solids/heliquad_part_3-%s.npz' % tag,
                         'solids/heliquad_part_3-%s.npz.part' % tag):
                fp = os.path.join(folder, *name.split('/'))
                os.makedirs(os.path.dirname(fp), exist_ok=True)
                with open(fp, 'wb') as f:
                    f.write(b'ok')
                os.utime(fp, (now - age, now - age))
        tar_a, tar_b = os.path.join(top, 'a.tar'), os.path.join(top, 'b.tar')
        c_a, c_b = carried.pack_meshes(src_a, tar_a), carried.pack_meshes(src_b, tar_b)
        kept_m = carried.union_meshes(out_m, carried.unpacked([tar_a, tar_b], os.path.join(top, 'u')), now)
        laid_in = [d for d in sorted(os.listdir(out_m)) for _name in os.listdir(os.path.join(out_m, d))]
    mesh_wired = ('restore-keys: meshes-', 'key: meshes-${{ github.run_id }}', 'pack-meshes .cache ', 'union-meshes .cache ',
                  '[ -f "$f" ] && tars+=("$f")')
    report.check("the robot's CAD meshes and the crafts' solids pack without .pkl or limbs, union newest per kind, and wire in gate.yml",
                 c_a == 4 and c_b == 4
                 and kept_m == ['face_term_2222222222222222.npz', 'heliquad_part_3-2222222222222222.npz', 'mecha_coax_2222222222222222.npz',
                                'mecha_coax_coax_sources.json'] and laid_in == ['compiled'] * 3 + ['solids']
                 and all(w in gate for w in mesh_wired) and gate.count('            .cache/solids\n') == 3, (c_a, c_b, kept_m, laid_in))


def test_a_scarce_platform_is_asked_for_first(report):
    """`tools.dev.given`, `spread.BESIDE`: a run asks GitHub for a Mac in a run of its own as it begins, and the Mac that
    takes it, whenever it comes, runs macOS's turn there; arm64 Linux runs the same turn, so none of it is lost where none
    comes and nothing waits for one. Given up at 20 s, 3 gates of 38 had a Mac. Nothing waits on a laid job, mops up after
    one or restarts a run; a job is named by its row alone, and no row names an instruction set."""
    from tools.dev import spread
    spread_given_kit.asked_first_and_waited_for_by_none(report, SEEDS[:spread.TOUR])


class _Skips:
    """A report's skips counted, each one's reason kept."""

    def __init__(self):
        self.whys = []

    def skip(self, _name, why):
        self.whys.append(why)


def test_a_slow_software_opengl_alone_draws_few_frames(report):
    """`spread.Platform.frames`, `run_tests.frames`: the platforms whose OpenGL draws the robot's eyes in software alone
    and slowly say why - macOS alone -, and the relay tells their suites so (`spread.FRAMES`), which skip the checks
    that draw many by that reason (`sight_opengl_kit.few_frames`); the reference and every other platform none,
    whatever the relay's environment held."""
    from tools.dev import run_tests, spread
    import sight_opengl_kit
    few, was, seen = {p for p, row in spread.PLATFORMS.items() if row.frames}, os.environ.get(spread.FRAMES), {}
    try:
        for platform, row in spread.PLATFORMS.items():
            os.environ[spread.FRAMES] = 'held before'
            why, skips = run_tests.frames(platform), _Skips()
            seen[platform] = (why == row.frames, sight_opengl_kit.few_frames(skips, 'one', 'another'), skips.whys)
    finally:
        os.environ.pop(spread.FRAMES, None)
        if was is not None:
            os.environ[spread.FRAMES] = was
    report.check("macOS alone says why its eyes draw few frames; the relay tells its suites so, which skip what draws "
                 "many by that reason, the reference and the rest none whatever the environment held",
                 few == {spread.MACOS} and all(seen[p] == ((True, True, [spread.PLATFORMS[p].frames] * 2) if p in few
                                                           else (True, False, [])) for p in seen), (sorted(few), seen))


ROSTER = (test_the_gate_s_parts_cover_its_suites, test_a_run_carries_what_it_built, test_a_commit_s_set_is_handed_on, test_a_library_is_built_for_both_sets, test_a_red_job_stops_the_run,
          test_a_stopped_red_gate_is_kept, test_every_suite_visits_every_platform, test_the_machines_end_together,
          test_a_runner_is_laid_by_runners, test_a_suite_left_off_a_platform_has_its_reason, test_a_machine_runs_what_the_gate_lays,
          test_a_scarce_platform_is_asked_for_first, test_a_slow_software_opengl_alone_draws_few_frames)


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
