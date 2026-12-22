"""The runner guard held to its decisions: wait, heat, release, verdict, away (test_spread)."""
import pathlib

from tools.dev import spread, workflow


def guard_waits_and_stands_in(report, seed):
    """`tools.dev.runner_guard`'s decisions on drawn jobs, the plan's heat and stand-in rows at `seed`, and the gate's
    and setup's wiring of them."""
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
    report.check('the guard ends with the run, tells a stall where macOS alone has queued its half hour - a red job beside it '
                 'or none - or was dropped unstarted, and waits on a younger queue, a running job or another queued',
                 got == ['done', 'stalled', 'stalled', 'wait', 'wait', 'wait', 'wait', 'stalled', 'wait']
                 and rg.HEAT_S < rg.STALL_S == 1800.0, got)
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
    laid = workflow.plan(20, '3.12 3.14', 'Debug Release', seed)
    mac_rows = [row for row in laid['arch'] if row['platform'] == spread.MACOS]
    away_laid, ref = workflow.plan(20, '3.12 3.14', 'Debug Release', seed, '', 'macos'), spread.PLATFORMS[spread.REFERENCE]
    lost = {**mac, 'status': 'completed', 'conclusion': 'cancelled', 'completed_at': at(600.0)}
    stand_in = {**done, 'name': 'arch (macos, ubuntu-latest, 3.12, 1, 2)'}
    gone = [rg.away_decision(jobs, now) for jobs in (
        [lost], [lost, {**lost, 'conclusion': 'success', 'steps': [{'name': 'run'}], 'completed_at': at(60.0)}],
        [{**mac, 'created_at': at(rg.HEAT_S + 5.0)}], [{**lost, 'completed_at': at(rg.AWAY_S + 5.0)}], [stand_in], [])]
    report.check("the heat told at ten minutes, not the run's end; after it macOS given its half hour, the run cancelled where "
                 "macOS never started and left where it runs, is done or still has its half hour; the verdict green where "
                 "macOS ran green or a green heat stood in, red where it ran red or nothing stood in; the heat macOS's "
                 "parts on the reference's runner",
                 heats == ['stalled', 'wait'] and after == ['cancel', 'wait', 'done', 'done', 'wait']
                 and said == ['green', 'green', 'red', 'red', 'red', 'green']
                 and [m for m, _p in asked] == ['GET', 'POST'] and asked[1][1].endswith('/runs/7/cancel')
                 and mac_rows and laid['heat'] == [dict(row, runner=spread.PLATFORMS[spread.REFERENCE].runner) for row in mac_rows]
                 and set(rg.STOOD_IN) == set(spread.FALLBACK) and spread.FALLBACK[spread.MACOS][-1] == spread.REFERENCE
                 and gone == [['macos'], [], ['macos'], [], [], []] and not away_laid['heat']
                 and [(r['runner'], r['isa'], r.get('stand')) for r in away_laid['arch'] if r['platform'] == spread.MACOS]
                 == [(ref.runner, ref.isa, True)] * len(mac_rows)
                 and [r for r in away_laid['arch'] if r['platform'] != spread.MACOS]
                 == [r for r in laid['arch'] if r['platform'] != spread.MACOS]
                 and all(spread.PLATFORMS[p].most is None for ps in spread.FALLBACK.values() for p in ps),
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
                 and "if: ${{ needs.guard.outputs.stalled == 'true' && needs.workflow.outputs.heat != '[]' }}" in gate_yml
                 and 'runner_guard.py release' in gate_yml and 'runner_guard.py verdict' in gate_yml
                 and 'needs: [arch, heat, released]' in gate_yml
                 and 'runner_guard.py away' in gate_yml and '"$CARRY" "$AWAY"' in gate_yml
                 and "continue-on-error: ${{ matrix.platform == 'macos' && !matrix.stand }}" in gate_yml
                 and not (wf_dir / 'runner_guard.yml').exists()
                 and not any(word in source for word in ('rerun', 'dispatches', 'DELETE')),
                 sorted(p.name for p in wf_dir.iterdir()))
