#!/usr/bin/env python3
"""The gate's suites over its platforms (`tools.dev.spread`). Every one on the reference each run, another run of each
in turn - by the run's seed, never by dice -, the parity suites on the robot's C's other targets every run; the
machines shared so that the longest ends first; the suites that do not run on a platform yet, each with its reason
(`tools.dev.spread_left`); and each machine's part of equal work, every suite once (`tools.dev.machine_detector.parts`),
as gate.yml's workflow job hands them out (`tools.dev.workflow`)."""
import os
import pathlib
import re
import sys
import types

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from tools.dev import spread, workflow
from tools.dev.focus import chosen
from gynoid_kit import Report

#: The seeds the checks lay: past twice a tour, from a run's number like any other.
SEEDS = range(1087, 1087 + 11)
PYTHONS = ['3.12', '3.14']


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
    from tools.dev.suites_views import DRAWN
    drawn = [sum(any(u[0] in DRAWN for u in part) for part in machine_detector.parts(offline, 11, dict(work, drawn=cost)))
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
              if not set(spread.tour(name)) <= set().union(*(visits[seed][name] for seed in tour))]
    report.check('every suite on every platform it holds on in any %d runs on end' % spread.TOUR, not missed, missed[:5])
    twice = runs[:2 * spread.TOUR]
    one = [(name, p) for name in spread.OFFLINE for p in set(spread.tour(name))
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


def test_the_machines_end_together(report):
    """`spread.machines`, `spread.longest`: as many machines as told, one a platform at least, none past its most -
    macOS's queue is short: it takes its two at once -; none of the others' moved makes the run's longest shorter; and macOS's end before the others',
    the run's length never its."""
    from tools.dev import spread
    rows = {seed: spread.machines(18, seed) for seed in SEEDS}
    report.check('eighteen machines at every seed, no platform past its most', all(
        sum(n.values()) == 18 and all(1 <= k <= (spread.PLATFORMS[p].most or 18) for p, k in n.items())
        for n in rows.values()), rows)
    worse = []
    for seed, n in rows.items():
        took = {p: spread.longest(p, seed, k) for p, k in n.items()}
        worst = max(took, key=lambda p: took[p])
        if n[worst] < (spread.PLATFORMS[worst].most or 18):
            worse += [(seed, worst, p) for p, k in n.items() if p != worst and k > 1 and not spread.PLATFORMS[p].most
                      and spread.longest(p, seed, k - 1) < took[worst]]
    report.check("no machine of a platform of many would end the run sooner on the longest's", not worse, worse)
    late = {seed: (round(spread.longest(spread.MACOS, seed, n[spread.MACOS])),
                   round(max(spread.longest(p, seed, k) for p, k in n.items() if p != spread.MACOS)))
            for seed, n in rows.items() if spread.MACOS in n}
    report.check("macOS's machines end before the run's others: never the run's length", all(mac <= rest for mac, rest in late.values()), late)
    few = spread.machines(1, SEEDS[0])
    report.check('fewer machines than platforms: one each', set(few.values()) == {1} and spread.REFERENCE in few, few)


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
                laid = [(name, 1, 1) for name in suites.ARITHMETIC if name not in {u[0] for u in part}] + part
                wrong += [] if units == laid else [(seed, platform, k, n)]
    report.check("each machine's command line runs its part, the arithmetic first", not wrong, wrong[:5])
    gate = (pathlib.Path(__file__).resolve().parents[2] / '.github' / 'workflows' / 'gate.yml').read_text(encoding='utf-8')
    told = dict(re.findall(r"^\s+(MACHINES|PYTHONS|PRESETS): \$\{\{ inputs\.\w+ \|\| '([^']*)' \}\}", gate, re.M))
    laid = workflow.plan(told.get('MACHINES', 0), told.get('PYTHONS', ''), told.get('PRESETS', ''), SEEDS[0])
    of = {p: [(row['part'], row['n']) for row in laid['arch'] if row['platform'] == p] for p in {r['platform'] for r in laid['arch']}}
    of[spread.REFERENCE] = [(row['part'], row['n']) for row in laid['host']]
    report.check("gate.yml's defaults stated once, twenty machines every one taken, each platform's parts each once",
                 len(told) == 3 and laid['jobs'] == int(told.get('MACHINES', 0)) == 20
                 and all(rows == [(k, len(rows)) for k in range(1, len(rows) + 1)] for rows in of.values()), (told, of))
    held = [{row['python'] for row in laid[job]} for job in ('host', 'arch')]
    report.check('the reference whole on one Python, the others on the next', held[0] | held[1] == set(told.get('PYTHONS', '').split())
                 and len(held[0]) == len(held[1]) == 1, held)
    wired = ('include: ${{ fromJSON(needs.workflow.outputs.host) }}', 'include: ${{ fromJSON(needs.workflow.outputs.arch) }}',
             'preset: ${{ fromJSON(needs.workflow.outputs.presets) }}', 'job: ${{ fromJSON(needs.workflow.outputs.probe) }}',
             'SEED: ${{ inputs.seed || github.run_number }}',
             'runs-on: ${{ matrix.runner }}',
             '--on x86-64 --seed ${{ needs.workflow.outputs.seed }} --part ${{ matrix.part }}/${{ matrix.n }}',
             '--on ${{ matrix.platform }} --seed ${{ needs.workflow.outputs.seed }} --part ${{ matrix.part }}/${{ matrix.n }}')
    report.check("gate.yml's matrices, seed and command lines off the plan", all(w in gate for w in wired),
                 [w for w in wired if w not in gate])
    named = [line.strip() for line in gate.splitlines() if line.startswith('    name:') and '${{' in line]
    report.check("no job named of its matrix: a job its if skips shows the name as written", not named, named)
    asked = set(re.findall(r'needs\.workflow\.outputs\.(\w+)', gate))
    given = set(re.findall(r'^      (\w+): \$\{\{ steps\.laid\.outputs\.\1 \}\}$', gate, re.M))
    report.check("every output of the workflow job a job reads is one it gives, every one it lays", asked <= given
                 and set(laid) - {'jobs'} <= given, (asked - given, set(laid) - given))
    fewer = workflow.plan(10, '3.12', 'Release', 7)
    report.check('fewer machines fewer parts; one Python, both runs on it', fewer['jobs'] == 10 and len(fewer['host']) < len(laid['host'])
                 and {row['python'] for row in fewer['host'] + fewer['arch']} == {'3.12'}, fewer['jobs'])


def test_a_run_carries_what_it_built(report):
    """`carried.union`: the jobs' build folders, each packed with its files' times (`carried.unpacked`), laid as one -
    of each library's kind the newest, none a week old, no half-built one; the key's stem names the machine's system,
    processor and compiler; gate.yml restores it before the suites and keeps a push's after them."""
    import tarfile
    import tempfile
    import time
    from tools.dev import carried
    now = time.time()
    with tempfile.TemporaryDirectory() as top:
        tars = []
        for k, files in enumerate(({'wbc_aaaaaaaaaaaa.so': 3600, 'wbc_aaaaaaaaaaaa.so.warnings': 3600,
                                    'isa_cccccccccccc.so': 9 * 86400, 'native_1.flags': 60},
                                   {'wbc_bbbbbbbbbbbb.so': 60, 'wbc_bbbbbbbbbbbb.so.warnings': 60,
                                    'regressor_14b074ea8b67_865d70b9b63c.so': 60, 'wbc_dddddddddddd.so.building': 1})):
            folder = os.path.join(top, 'job%d' % k, 'hosttest')
            os.makedirs(folder)
            for name, age in files.items():
                with open(os.path.join(folder, name), 'w', encoding='utf-8') as f:
                    f.write(name)
                os.utime(os.path.join(folder, name), (now - age, now - age))
            tars.append(os.path.join(top, 'job%d.tar' % k))
            with tarfile.open(tars[-1], 'w') as tar:
                tar.add(folder, 'hosttest')
        laid = carried.union(os.path.join(top, 'out'), carried.unpacked(tars, os.path.join(top, 'in')), now)
    report.check("of each library's kind the newest with what its build warned, none a week old, nothing half-built, "
                 "the rest kept", laid == ['native_1.flags', 'regressor_14b074ea8b67_865d70b9b63c.so', 'wbc_bbbbbbbbbbbb.so',
                                           'wbc_bbbbbbbbbbbb.so.warnings'], laid)
    stem = carried.key().split('-')
    gate = (pathlib.Path(__file__).resolve().parents[2] / '.github' / 'workflows' / 'gate.yml').read_text(encoding='utf-8')
    wired = ('restore-keys: ${{ steps.carried.outputs.key }}-', 'key: ${{ steps.laid.outputs.key }}-${{ github.run_id }}',
             'include: ${{ fromJSON(needs.workflow.outputs.kinds) }}', "CARRY: ${{ (github.event_name == 'push' || inputs.carry)")
    report.check("the key's stem: c, the system, the processor, the compiler's digest; gate.yml restores and keeps it",
                 len(stem) == 4 and stem[0] == 'c' and len(stem[3]) == 12 and gate.count(wired[0]) == 2
                 and all(w in gate for w in wired), (stem, [w for w in wired if w not in gate]))
    with tempfile.TemporaryDirectory() as top:
        src_a, src_b, out_m = (os.path.join(top, d) for d in ('a', 'b', 'out'))
        os.makedirs(src_a)
        os.makedirs(src_b)
        for folder, age, tag in ((src_a, 3600, '1111111111111111'), (src_b, 60, '2222222222222222')):
            for name in ('mecha_coax_%s.npz' % tag, 'mecha_coax_coax_sources.json', 'mecha_coax_%s_trunk.npz' % tag,
                         'gynoid_body_%s.pkl' % tag, 'face_term_%s.npz' % tag):
                fp = os.path.join(folder, name)
                with open(fp, 'wb') as f:
                    f.write(b'ok')
                os.utime(fp, (now - age, now - age))
        tar_a, tar_b = os.path.join(top, 'a.tar'), os.path.join(top, 'b.tar')
        c_a, c_b = carried.pack_meshes(src_a, tar_a), carried.pack_meshes(src_b, tar_b)
        kept_m = carried.union_meshes(out_m, carried.unpacked([tar_a, tar_b], os.path.join(top, 'u')), now)
    mesh_wired = ('restore-keys: meshes-', 'key: meshes-${{ github.run_id }}', 'pack-meshes', 'union-meshes',
                  '[ -f "$f" ] && tars+=("$f")')
    report.check('portable CAD meshes pack without .pkl or limbs, union newest per kind, and wire in gate.yml',
                 c_a == 3 and c_b == 3
                 and kept_m == ['face_term_2222222222222222.npz', 'mecha_coax_2222222222222222.npz',
                                'mecha_coax_coax_sources.json']
                 and all(w in gate for w in mesh_wired), (c_a, c_b, kept_m))


def test_the_runner_guard_waits_an_hour_and_restarts_nothing(report):
    """`tools.dev.runner_guard`: a run's guard job waits while anything runs or anything but macOS is queued and gives
    unstarted macOS jobs STALL_S in the queue; then the gate's heat runs macOS's parts on the reference's runner and the run is
    released, setup's run cancelled. No workflow of its own, no run restarted, no pool switched."""
    import datetime
    import time
    from tools.dev import runner_guard as rg
    now = time.time()

    def at(ago):
        return datetime.datetime.fromtimestamp(now - ago, datetime.timezone.utc).strftime('%Y-%m-%dT%H:%M:%SZ')

    mac = {'name': 'arch (macos, macos-latest, 3.12, 1, 2)', 'labels': ['macos-latest'], 'status': 'queued',
           'created_at': at(rg.STALL_S + 60.0), 'steps': []}
    done = {'name': 'host (3.14, 1, 9)', 'labels': ['ubuntu-latest'], 'status': 'completed', 'conclusion': 'success'}
    red = {**done, 'conclusion': 'failure'}
    guard = {'name': 'guard', 'labels': ['ubuntu-latest'], 'status': 'in_progress'}
    got = [rg.watch_decision(jobs, now)[0] for jobs in (
        [done, guard], [done, mac, guard], [red, mac, guard], [done, {**mac, 'created_at': at(rg.STALL_S - 60.0)}, guard],
        [{**done, 'status': 'in_progress'}, mac, guard], [done, mac, {**mac, 'status': 'in_progress'}, guard],
        [done, mac, {**done, 'status': 'queued', 'created_at': at(2.0 * rg.STALL_S)}, guard],
        [done, {**mac, 'status': 'completed', 'conclusion': 'cancelled'}, guard],
        [{**done, 'status': 'in_progress'}, {**mac, 'status': 'completed', 'conclusion': 'cancelled'}, guard])]
    report.check('the guard ends with the run, tells a stall where macOS alone has queued its hour - a red job beside it '
                 'or none - or was dropped unstarted, and waits on a younger queue, a running job or another queued',
                 got == ['done', 'stalled', 'stalled', 'wait', 'wait', 'wait', 'wait', 'stalled', 'wait']
                 and rg.STALL_S >= 3600.0, got)
    young = {**mac, 'created_at': at(rg.HEAT_S + 60.0)}
    after = [rg.release_decision(jobs, now)[0] for jobs in (
        [done, mac], [done, young], [done, {**mac, 'status': 'in_progress', 'steps': [{'name': 'run'}]}], [done],
        [done, young, {**mac, 'status': 'completed', 'conclusion': 'cancelled'}])]
    lost, ran = {**mac, 'status': 'completed', 'conclusion': 'cancelled'}, [{'name': 'run'}]
    stood = {'name': 'heat (macos, ubuntu-latest, 3.12, 1, 2)', 'labels': ['ubuntu-latest'], 'status': 'completed',
             'conclusion': 'success', 'steps': ran}
    said = [rg.verdict_decision(jobs)[0] for jobs in (
        [done, {**lost, 'conclusion': 'success', 'steps': ran}], [done, lost, stood], [done, lost],
        [done, lost, {**stood, 'conclusion': 'failure'}], [done, {**lost, 'conclusion': 'failure', 'steps': ran}, stood],
        [red, lost, stood])]
    heats = [rg.watch_decision([done, young, guard], now, 'guard', stall)[0] for stall in (rg.HEAT_S, rg.STALL_S)]
    asked, was = [], rg._api
    rg._api = lambda method, path, _token: asked.append((method, path)) or {'jobs': [done, mac]}
    try:
        rg.released('o/r', 't', 7)
    finally:
        rg._api = was
    laid = workflow.plan(20, '3.12 3.14', 'Debug Release', SEEDS[0])
    mac_rows = [row for row in laid['arch'] if row['platform'] == spread.MACOS]
    report.check("the heat told at ten minutes, not the run's end; after it macOS given its hour, the run cancelled where "
                 "macOS never started and left where it runs, is done or still has its hour; the verdict green where "
                 "macOS ran green or a green heat stood in, red where it ran red or nothing stood in; the heat macOS's "
                 "parts on the reference's runner",
                 heats == ['stalled', 'wait'] and after == ['cancel', 'wait', 'done', 'done', 'wait']
                 and said == ['green', 'green', 'red', 'red', 'red', 'green']
                 and [m for m, _p in asked] == ['GET', 'POST'] and asked[1][1].endswith('/runs/7/cancel')
                 and mac_rows and laid['heat'] == [dict(row, runner=spread.PLATFORMS[spread.REFERENCE].runner) for row in mac_rows],
                 (heats, after, said, asked, laid['heat']))
    wf_dir = pathlib.Path(__file__).resolve().parents[2] / '.github' / 'workflows'
    told = {name: (wf_dir / name).read_text(encoding='utf-8') for name in ('gate.yml', 'setup.yml')}
    source = pathlib.Path(rg.__file__).read_text(encoding='utf-8')
    gate_yml = told['gate.yml']
    report.check('gate and setup watch in the run itself, the gate with its heat and release: no guard workflow, no rerun, '
                 'no dispatch, no other pool',
                 all('runner_guard.py watch' in text and 'run_attempt' not in text and "'macos-15'" not in text
                     for text in told.values())
                 and '--self-job guard --heat' in gate_yml and '--heat' not in told['setup.yml']
                 and 'include: ${{ fromJSON(needs.workflow.outputs.heat) }}' in gate_yml
                 and "if: ${{ needs.guard.outputs.stalled == 'true' }}" in gate_yml
                 and 'runner_guard.py release' in gate_yml and 'runner_guard.py verdict' in gate_yml
                 and "continue-on-error: ${{ matrix.platform == 'macos' }}" in gate_yml
                 and 'needs: [arch, heat, released]' in gate_yml
                 and not (wf_dir / 'runner_guard.yml').exists()
                 and not any(word in source for word in ('rerun', 'dispatches', 'DELETE')),
                 sorted(p.name for p in wf_dir.iterdir()))


ROSTER = (test_the_gate_s_parts_cover_its_suites, test_a_run_carries_what_it_built, test_every_suite_visits_every_platform, test_the_machines_end_together,
          test_a_suite_left_off_a_platform_has_its_reason, test_a_machine_runs_what_the_gate_lays,
          test_the_runner_guard_waits_an_hour_and_restarts_nothing)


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
